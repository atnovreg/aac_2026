"""Convert TUM scan-matcher base poses into the fixed course frame."""
from geometry_msgs.msg import PoseStamped
import message_filters
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2

from .ros_localizer import odometry_message, transform_matrix
from .streaming import initial_pose, stamp_is_fresh


def course_odometry(cloud, result, course_from_ndt):
    if (result.header.frame_id != 'map' or result.header.stamp != cloud.header.stamp
            or not cloud.height or not cloud.width):
        return None
    pose = result.pose
    try:
        course_from_base = course_from_ndt @ transform_matrix(pose.position, pose.orientation)
    except ValueError:
        return None
    # The matcher publishes the scan header time. The last point is a latency
    # reference, not a deskewed end-of-scan pose in the TUM configuration.
    return odometry_message(result.header.stamp, course_from_base, (0., 0., 0.), (0., 0., 0.))


class NdtMapPose(Node):
    def __init__(self):
        super().__init__('ndt_map_pose')
        self.declare_parameter('course_from_ndt_map', Parameter.Type.DOUBLE_ARRAY)
        self.course_from_ndt = initial_pose(self.get_parameter('course_from_ndt_map').value)
        self.output = self.create_publisher(Odometry, '/ndt/map_odom', 5)
        self.cloud = message_filters.Subscriber(
            self, PointCloud2, '/livox/lidar', qos_profile=qos_profile_sensor_data)
        self.result = message_filters.Subscriber(
            self, PoseStamped, '/current_pose', qos_profile=qos_profile_sensor_data)
        # TUM also publishes startup/initialization poses on /current_pose.
        # Only forward a result that corresponds to a real incoming scan.
        self.pairs = message_filters.TimeSynchronizer([self.cloud, self.result], queue_size=5)
        self.pairs.registerCallback(self.on_pair)

    def on_pair(self, cloud, result):
        stamp = Time.from_msg(result.header.stamp).nanoseconds
        if stamp_is_fresh(stamp, self.get_clock().now().nanoseconds, .35):
            odom = course_odometry(cloud, result, self.course_from_ndt)
            if odom is not None:
                self.output.publish(odom)


def main():
    rclpy.init()
    node = NdtMapPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
