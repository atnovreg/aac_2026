"""Register deskewed FAST-LIO scans to a prior map and publish stamped base odometry."""
from pathlib import Path

from geometry_msgs.msg import PoseWithCovarianceStamped
import message_filters
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .streaming import MapSurfaces, MapTracker, imu_from_lidar, initial_pose, rviz_seed, stamp_is_fresh


MAP_FRAME = 'indoor_map'


def cloud_xyz(cloud):
    """Read XYZ by field offset; the MID-360 also packs integer tags and a double timestamp."""
    names = ('x', 'y', 'z')
    fields = [field for field in cloud.fields if field.name in names]
    if (len(fields) != 3 or {field.name for field in fields} != set(names)
            or any(field.count != 1 or field.datatype not in (PointField.FLOAT32, PointField.FLOAT64)
                   for field in fields)):
        raise ValueError('Expected three scalar floating-point XYZ coordinates')
    if cloud.row_step < cloud.width * cloud.point_step or len(cloud.data) < cloud.height * cloud.row_step:
        raise ValueError('Invalid point cloud row size or truncated buffer')
    dtype = point_cloud2.dtype_from_fields(fields, point_step=cloud.point_step)
    records = np.ndarray((cloud.height, cloud.width), dtype=dtype.newbyteorder('>' if cloud.is_bigendian else '<'),
                         buffer=cloud.data, strides=(cloud.row_step, cloud.point_step))
    xyz = np.stack([records[name] for name in names], axis=-1).reshape(-1, 3)
    return xyz[np.isfinite(xyz).all(axis=1)]


def transform_matrix(position, orientation):
    translation = [position.x, position.y, position.z]
    quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
    if not np.isfinite(translation + quaternion).all() or abs(np.linalg.norm(quaternion)-1) > 1e-3:
        raise ValueError("Invalid pose or transform quaternion")
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    transform[:3, 3] = translation
    return transform


def odometry_message(stamp, pose, linear, angular):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = MAP_FRAME
    msg.child_frame_id = 'base_link'
    dest = msg.pose.pose
    dest.position.x, dest.position.y, dest.position.z = map(float, pose[:3, 3])
    quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
    dest.orientation.x, dest.orientation.y, dest.orientation.z, dest.orientation.w = map(float, quat)
    twist = msg.twist.twist
    twist.linear.x, twist.linear.y, twist.linear.z = map(float, linear)
    twist.angular.x, twist.angular.y, twist.angular.z = map(float, angular)
    return msg


class IndoorLocalizer(Node):
    def __init__(self):
        super().__init__('indoor_localizer')
        map_dir = self.declare_parameter('map_dir', '').value
        from_rviz = self.declare_parameter('initialize_from_rviz', False).value
        self.seed = self.rviz_pose = None
        if not from_rviz:
            self.declare_parameter('initial_base_pose', Parameter.Type.DOUBLE_ARRAY)
            self.seed = initial_pose(self.get_parameter('initial_base_pose').value)
        config = Path(__file__).resolve().parents[1] / 'fastlio/config/mid360_bag.yaml'
        config = self.declare_parameter('fastlio_config', str(config)).value
        self.imu_from_sensor = imu_from_lidar(config)
        self.max_age = self.declare_parameter('max_age_s', .5).value
        if not np.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('max_age_s must be positive')
        if not map_dir:
            raise ValueError('map_dir is required')
        self.surfaces = MapSurfaces(map_dir)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tracker = None
        self.last_clock_ns = None
        self.replay = self.get_parameter('use_sim_time').value
        self.pending = None
        if self.replay:
            # A clock sample taken after ICP is needed to reject stale results.
            # Keep only the newest tick while the single executor processes a scan.
            clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock, '/clock', self.on_clock, clock_qos)
        self.output = self.create_publisher(Odometry, '/localization/odom', 5)
        self.gicp = self.declare_parameter('gicp', False).value
        self.raw_output = self.create_publisher(Odometry, '/localization/fastlio_odom', 5) if self.gicp else None
        self.raw_alignment = None
        self.odom = message_filters.Subscriber(
            self, Odometry, '/Odometry', qos_profile=qos_profile_sensor_data)
        self.clouds = message_filters.Subscriber(
            self, PointCloud2, '/cloud_registered_body', qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.TimeSynchronizer([self.odom, self.clouds], 8)
        self.sync.registerCallback(self.on_pair)
        if from_rviz:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_cloud = self.create_publisher(PointCloud2, '/localization/map', map_qos)
            self.map_cloud.publish(point_cloud2.create_cloud_xyz32(
                Header(frame_id=MAP_FRAME), self.surfaces.centres.tolist()))
            self.get_logger().info('Waiting for RViz 2D Pose Estimate in indoor_map')
        self.get_logger().info("Prior loaded; waiting for matching FAST-LIO scans and odometry")

    def warn(self, text):
        self.get_logger().warning(text, throttle_duration_sec=2.0)

    def on_initial_pose(self, msg):
        if msg.header.frame_id != MAP_FRAME:
            self.warn('Set RViz Fixed Frame to indoor_map before sending an initial pose')
            return
        if self.tracker is not None and self.tracker.localized and not self.tracker.requires_restart:
            self.warn('An initial pose is only used before localization or after tracking resets')
            return
        pose = msg.pose.pose
        try:
            transform = transform_matrix(pose.position, pose.orientation)
        except ValueError as exc:
            self.warn(str(exc))
            return
        yaw = np.arctan2(transform[1, 0], transform[0, 0])
        self.rviz_pose = pose.position.x, pose.position.y, yaw
        self.tracker = self.pending = None
        self.raw_alignment = None
        self.get_logger().info('RViz pose received; waiting for 3D map registration')

    def observe_clock(self, now_ns):
        if self.last_clock_ns is not None and now_ns < self.last_clock_ns:
            self.pending = None
            self.rviz_pose = None
            if self.tracker is not None:
                self.tracker.requires_restart = True
                self.warn('Clock rewound; restart with a new seed')
        self.last_clock_ns = now_ns

    def on_clock(self, msg):
        now_ns = Time.from_msg(msg.clock).nanoseconds
        self.observe_clock(now_ns)
        if self.pending is not None:
            self.publish_pending(now_ns)

    def publish_pending(self, now_ns):
        stamp_ns, msg, raw = self.pending
        self.pending = None
        age = (now_ns - stamp_ns) * 1e-9
        if self.tracker.requires_restart or not stamp_is_fresh(stamp_ns, now_ns, self.max_age):
            self.warn(f'ICP output age {age:.3f} s outside freshness window')
            return
        if msg is not None:
            self.output.publish(msg)
        if raw is not None:
            self.raw_output.publish(raw)

    def on_pair(self, odom, cloud):
        if not self.replay:
            self.observe_clock(self.get_clock().now().nanoseconds)
        if self.tracker is None and self.seed is None and self.rviz_pose is None:
            return
        if (odom.header.frame_id != 'camera_init' or odom.child_frame_id != 'body'
                or cloud.header.frame_id != odom.child_frame_id):
            self.warn('Unexpected FAST-LIO frame IDs')
            return
        stamp = Time.from_msg(odom.header.stamp)
        now_ns = self.last_clock_ns or 0
        input_age = (now_ns - stamp.nanoseconds) * 1e-9
        if not stamp_is_fresh(stamp.nanoseconds, now_ns, self.max_age):
            self.warn(f'FAST-LIO input age {input_age:.3f} s outside freshness window')
            return
        try:
            pose = odom.pose.pose
            odom_from_imu = transform_matrix(pose.position, pose.orientation)
            points = cloud_xyz(cloud)
            if self.tracker is None:
                mount = self.buffer.lookup_transform('base_link', 'livox_frame', stamp).transform
                base_from_sensor = transform_matrix(mount.translation, mount.rotation)
                base_from_imu = base_from_sensor @ np.linalg.inv(self.imu_from_sensor)
                seed = self.seed
                if seed is None:
                    odom_from_base = odom_from_imu @ np.linalg.inv(base_from_imu)
                    seed = rviz_seed(*self.rviz_pose, self.surfaces.floor, odom_from_base)
                self.tracker = MapTracker(self.surfaces, seed, base_from_imu, gicp=self.gicp)
            localized = self.tracker.localized
            state, reason = self.tracker.update(stamp.nanoseconds, odom_from_imu, points)
            if not localized and self.tracker.localized:
                self.get_logger().info('Initial pose confirmed by 3D ' + ('GICP' if self.gicp else 'ICP'))
            if self.tracker.requires_restart:
                self.pending = None
                self.raw_alignment = None
                return
        except (TransformException, ValueError, np.linalg.LinAlgError) as exc:
            self.warn(str(exc))
            return
        if state is None:
            self.warn(reason)
        raw = None
        if self.raw_output is not None:
            if self.raw_alignment is None and state is not None:
                self.raw_alignment = self.tracker.map_from_odom.copy()
            if self.raw_alignment is not None and self.tracker.last_twist is not None:
                raw_pose = self.raw_alignment @ odom_from_imu @ self.tracker.imu_from_base
                raw = odometry_message(odom.header.stamp, raw_pose, *self.tracker.last_twist)
        if state is None and raw is None:
            return
        msg = odometry_message(odom.header.stamp, *state) if state is not None else None
        self.pending = stamp.nanoseconds, msg, raw
        if not self.replay:
            self.observe_clock(self.get_clock().now().nanoseconds)
            if self.pending is not None:
                self.publish_pending(self.last_clock_ns)


def main():
    rclpy.init()
    node = IndoorLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
