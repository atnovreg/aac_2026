"""Publish comparable odometry paths and predict control state between map matches."""
from collections import deque
from math import atan2, isfinite

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, TimeReference
from tf2_ros import Buffer, TransformException, TransformListener
from vesc_msgs.msg import VescStateStamped

from .odom_fusion import MAX_MAP_AGE_NS, OdometryFusion
from .ros_localizer import MAP_FRAME, odometry_message, transform_matrix
from .streaming import initial_pose, stamp_is_fresh


GYRO_MAX_AGE_NS = 50_000_000


class PathTrace:
    def __init__(self, node, topic):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(Path, topic, qos)
        self.poses = deque(maxlen=4000)
        self.changed = False

    def append(self, odom):
        pose = PoseStamped(header=odom.header, pose=odom.pose.pose)
        if self.poses:
            previous, current = self.poses[-1].pose.position, pose.pose.position
            if (previous.x - current.x)**2 + (previous.y - current.y)**2 < .025**2:
                return
        self.poses.append(pose)
        self.changed = True

    def clear(self):
        self.poses.clear()
        self.changed = True

    def publish(self, stamp):
        if self.changed:
            msg = Path(poses=list(self.poses))
            msg.header.frame_id = MAP_FRAME
            msg.header.stamp = stamp
            self.publisher.publish(msg)
            self.changed = False


class FusionNode(Node):
    def __init__(self):
        super().__init__('vehicle_odometry_fusion')
        self.gain = self.declare_parameter('wheel_erpm_per_mps', -3793.).value
        self.controller = self.declare_parameter('controller_id', 117).value
        self.wheelbase = self.declare_parameter('wheelbase', .335).value
        if not (isfinite(self.gain) and self.gain < 0. and isfinite(self.wheelbase)
                and self.wheelbase > 0.):
            raise ValueError('Expected a negative wheel conversion and a positive wheelbase')
        self.raw_path = PathTrace(self, '/localization/path_fastlio')
        self.vehicle_path = PathTrace(self, '/localization/path_vehicle')
        self.fused_path = PathTrace(self, '/localization/path_fused')
        self.vehicle = self.create_publisher(Odometry, '/localization/vehicle_odom', 5)
        self.fused = self.create_publisher(Odometry, '/localization/fused_odom', 5)
        self.anchor = self.create_publisher(TimeReference, '/localization/fused_map_stamp', 5)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.imu_frame = self.imu_up = self.gyro = None
        self.create_subscription(Odometry, '/localization/fastlio_odom', self.on_raw, qos_profile_sensor_data)
        self.map_input = self.create_subscription(
            Odometry, '/localization/odom', self.on_map, qos_profile_sensor_data)
        self.create_subscription(AckermannDriveStamped, '/drive/applied', self.on_drive, 10)
        self.create_subscription(VescStateStamped, '/vesc/sensors/core', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, '/livox/imu', self.on_imu, qos_profile_sensor_data)
        self.wheel = self.drive = self.pending = self.filter = None
        self.used_wheel = self.last_map = self.last_raw = self.last_tick = 0
        self.z = self.vehicle_z = 0.
        if self.declare_parameter('reset_on_initial_pose', False).value:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
        self.create_timer(.02, self.on_tick)
        self.create_timer(.2, self.publish_paths)

    def read_stamp(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        return stamp if stamp_is_fresh(stamp, self.get_clock().now().nanoseconds, .35) else 0

    def on_raw(self, msg):
        stamp = self.read_stamp(msg)
        if stamp > self.last_raw and msg.header.frame_id == MAP_FRAME:
            self.last_raw = stamp
            self.raw_path.append(msg)

    def on_initial_pose(self, msg):
        stamp = self.read_stamp(msg)
        if msg.header.frame_id == MAP_FRAME and stamp > self.last_map:
            pose = msg.pose.pose
            try:
                transform_matrix(pose.position, pose.orientation)
            except ValueError:
                return
            self.last_map = stamp
            self.pending = self.filter = None
            self.fused_path.clear()
            self.vehicle_path.clear()

    def on_map(self, msg):
        stamp = self.read_stamp(msg)
        if stamp <= self.last_map or msg.header.frame_id != MAP_FRAME or msg.child_frame_id != 'base_link':
            return
        pose = msg.pose.pose
        try:
            transform = transform_matrix(pose.position, pose.orientation)
        except ValueError:
            return
        yaw = atan2(transform[1, 0], transform[0, 0])
        self.last_map = stamp
        self.pending = stamp, [pose.position.x, pose.position.y, yaw], pose.position.z

    def on_drive(self, msg):
        stamp = self.read_stamp(msg)
        speed, steering = msg.drive.speed, msg.drive.steering_angle
        if (stamp and (self.drive is None or stamp > self.drive[0])
                and msg.header.frame_id == 'base_link'
                and isfinite(speed) and abs(speed) <= 4.0 and abs(steering) <= .6):
            self.drive = stamp, speed, steering

    def on_wheel(self, msg):
        stamp = self.read_stamp(msg)
        state = msg.state
        if not stamp or state.controller_id != self.controller:
            return
        if state.fault_code or not isfinite(state.speed) or abs(state.speed / self.gain) > 5.:
            self.wheel = None
        elif self.wheel is None or stamp > self.wheel[0]:
            self.wheel = stamp, state.speed / self.gain

    def on_imu(self, msg):
        stamp = self.read_stamp(msg)
        frame = msg.header.frame_id
        if not stamp or not frame or (self.gyro is not None and stamp <= self.gyro[0]):
            return
        if frame != self.imu_frame:
            try:
                mount = self.tf_buffer.lookup_transform('base_link', frame, Time()).transform
                self.imu_up = transform_matrix(mount.translation, mount.rotation)[2, :3]
            except (TransformException, ValueError):
                return
            self.imu_frame = frame
        rate = msg.angular_velocity
        yaw_rate = float(self.imu_up @ [rate.x, rate.y, rate.z])
        if isfinite(yaw_rate) and abs(yaw_rate) <= 15.:
            self.gyro = stamp, yaw_rate

    def publish_paths(self):
        stamp = self.get_clock().now().to_msg()
        for path in (self.raw_path, self.vehicle_path, self.fused_path):
            path.publish(stamp)

    def motion_inputs(self, stamp):
        if any(sample is None or not 0 <= stamp - sample[0] <= 150_000_000
               for sample in (self.wheel, self.drive)):
            return None
        return self.drive[1:]

    def interval_gyro(self, start, end):
        # Do not spread the latest gyro measurement across a long initialization gap.
        if (self.gyro is not None and end - start <= GYRO_MAX_AGE_NS
                and 0 <= end - self.gyro[0] <= GYRO_MAX_AGE_NS):
            return self.gyro[1]
        return None

    def on_tick(self):
        now = self.get_clock().now()
        stamp = now.nanoseconds
        if stamp < self.last_tick:
            self.wheel = self.drive = self.pending = self.filter = None
            self.imu_frame = self.imu_up = self.gyro = None
            self.used_wheel = self.last_map = self.last_raw = 0
            for path in (self.raw_path, self.vehicle_path, self.fused_path):
                path.clear()
        self.last_tick = stamp
        motion = self.motion_inputs(stamp)
        if motion is None:
            if self.filter is not None:
                self.vehicle_path.clear()
                self.fused_path.clear()
            self.filter = None
            return
        wheel_stamp, speed = self.wheel
        target, steering = motion
        if self.filter is not None and stamp - self.filter.stamp > 150_000_000:
            self.filter = None
            self.vehicle_path.clear()
            self.fused_path.clear()
        if self.filter is None:
            if self.pending is None or not 0 <= stamp - self.pending[0] <= MAX_MAP_AGE_NS:
                return
            map_stamp, pose, self.z = self.pending
            self.filter = OdometryFusion(map_stamp, pose, speed, self.wheelbase)
            self.vehicle_z = self.z
            self.pending = None
            start = Time(nanoseconds=map_stamp).to_msg()
            origin = self.make_odom(start, pose, self.z, (0., 0., 0.), (0., 0., 0.))
            self.vehicle_path.append(origin)
            self.fused_path.append(origin)
        if stamp <= self.filter.stamp:
            return
        measured = speed if wheel_stamp > self.used_wheel else None
        self.used_wheel = wheel_stamp
        gyro_rate = self.interval_gyro(self.filter.stamp, stamp)
        self.filter.advance(stamp, steering, target, measured, gyro_yaw_rate=gyro_rate)
        if self.pending is not None and self.pending[0] <= stamp:
            map_stamp, pose, z = self.pending
            self.pending = None
            if self.filter.correct(map_stamp, pose):
                self.z = z
        vx = self.filter.speed
        yaw_rate = self.filter.yaw_rate
        linear, angular = (vx, yaw_rate * self.wheelbase / 2, 0.), (0., 0., yaw_rate)
        header = now.to_msg()
        vehicle = self.make_odom(header, self.filter.vehicle_pose, self.vehicle_z, linear, angular)
        self.vehicle.publish(vehicle)
        self.vehicle_path.append(vehicle)
        if not self.filter.map_is_fresh:
            return
        fused = self.make_odom(header, self.filter.pose, self.z, linear, angular)
        covariance = np.zeros((6, 6))
        planar = np.ix_([0, 1, 5], [0, 1, 5])
        covariance[planar] = self.filter.covariance
        covariance[2, 2] = covariance[3, 3] = covariance[4, 4] = 1.
        fused.pose.covariance = covariance.ravel().tolist()
        reference = TimeReference(header=fused.header, source=self.map_input.topic_name)
        reference.time_ref = Time(nanoseconds=self.filter.map_stamp).to_msg()
        self.anchor.publish(reference)
        self.fused.publish(fused)
        self.fused_path.append(fused)

    @staticmethod
    def make_odom(stamp, pose, z, linear, angular):
        x, y, yaw = pose
        return odometry_message(stamp, initial_pose([x, y, z, 0., 0., yaw]), linear, angular)


def main():
    rclpy.init()
    node = FusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
