from importlib.util import find_spec
import unittest

import numpy as np


@unittest.skipUnless(find_spec('rclpy'), 'requires ROS 2')
class NdtMapPoseTest(unittest.TestCase):
    def test_course_transform_and_scan_stamp(self):
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import PointCloud2
        from navigation.localization3d.ros_ndt_map_pose import course_odometry
        from navigation.localization3d.streaming import initial_pose

        cloud = PointCloud2(width=1, height=1)
        cloud.header.stamp.sec = 25
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp.sec = 25
        pose.pose.position.x = 2.
        pose.pose.orientation.w = 1.
        transform = initial_pose([3., 4., 0., 0., 0., np.pi/2])
        result = course_odometry(cloud, pose, transform)
        self.assertEqual(result.header.frame_id, 'indoor_map')
        self.assertEqual(result.child_frame_id, 'base_link')
        self.assertEqual(result.header.stamp, cloud.header.stamp)
        self.assertAlmostEqual(result.pose.pose.position.x, 3.)
        self.assertAlmostEqual(result.pose.pose.position.y, 6.)
        self.assertAlmostEqual(result.pose.pose.orientation.z, np.sin(np.pi/4))
        pose.header.stamp.nanosec = 1
        self.assertIsNone(course_odometry(cloud, pose, transform))
        pose.header.stamp.nanosec = 0
        pose.header.frame_id = 'livox_frame'
        self.assertIsNone(course_odometry(cloud, pose, transform))
