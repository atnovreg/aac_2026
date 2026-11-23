import unittest

import numpy as np

from navigation.localization3d import odom_fusion


SECOND = 1_000_000_000


class OdometryFusionTest(unittest.TestCase):
    def test_late_map_correction_replays_motion_without_shifting_vehicle_only_path(self):
        fusion = odom_fusion.OdometryFusion(SECOND, [0., 0., 0.], 1., .335)
        for step in range(1, 11):
            fusion.advance(SECOND + step * 100_000_000, 0., 1., 1.)
        self.assertTrue(fusion.correct(SECOND + 550_000_000, [.65, 0., 0.]))
        np.testing.assert_allclose(fusion.vehicle_pose, [1., 0., 0.], atol=1e-10)
        self.assertGreater(fusion.pose[0], 1.02)
        self.assertLess(fusion.pose[0], 1.10)
        self.assertFalse(fusion.correct(SECOND + 500_000_000, [.7, 0., 0.]))

    def test_reverse_and_steer_at_axle_midpoint(self):
        fusion = odom_fusion.OdometryFusion(SECOND, [0., 0., 0.], -1., .335)
        fusion.advance(SECOND + 100_000_000, .3, -1., -1.)
        self.assertLess(fusion.vehicle_pose[0], 0.)
        self.assertLess(fusion.vehicle_pose[1], 0.)
        self.assertAlmostEqual(fusion.pose[2], -.1 * np.tan(.3) / .335)

    def test_measured_yaw_rate_advances_pose_between_delayed_map_corrections(self):
        fusion = odom_fusion.OdometryFusion(SECOND, [0., 0., 0.], 1., .335)
        fusion.advance(SECOND + 100_000_000, 0., 1., 1., gyro_yaw_rate=.8)
        self.assertAlmostEqual(fusion.pose[2], .08)
        self.assertAlmostEqual(fusion.yaw_rate, .8)
        self.assertTrue(fusion.correct(SECOND + 50_000_000, [.05, 0., .04]))
        corrected_yaw = fusion.pose[2]
        self.assertEqual(fusion.map_stamp, SECOND + 50_000_000)
        fusion.advance(SECOND + 200_000_000, 0., 1., 1., gyro_yaw_rate=.8)
        self.assertAlmostEqual(fusion.pose[2] - corrected_yaw, .08)
        self.assertEqual(fusion.stamp, SECOND + 200_000_000)
        self.assertEqual(fusion.map_stamp, SECOND + 50_000_000)

    def test_navigation_output_expires_with_its_last_map_correction(self):
        fusion = odom_fusion.OdometryFusion(SECOND, [0., 0., 0.], 0., .335)
        for step in range(1, 5):
            fusion.advance(SECOND + step * 100_000_000, 0., 0., 0.)
        self.assertFalse(fusion.map_is_fresh)
        self.assertTrue(fusion.correct(SECOND + 300_000_000, [0., 0., 0.]))
        self.assertTrue(fusion.map_is_fresh)
