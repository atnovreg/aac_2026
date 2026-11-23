import unittest

import numpy as np
from scipy.spatial import cKDTree

from navigation.localization3d import estimator
from navigation.localization3d.streaming import MapSurfaces, initial_pose


class GicpTest(unittest.TestCase):
    def test_matches_a_scan_to_three_map_planes(self):
        rng = np.random.default_rng(2026)
        patches, normals = [], []
        for axis in range(3):
            patch = rng.uniform(.2, 3., size=(420, 3))
            patch[:, axis] = 0.
            patches.append(patch)
            normals.append(np.tile(np.eye(3)[axis], (len(patch), 1)))
        world = MapSurfaces.__new__(MapSurfaces)
        world.centres = np.concatenate(patches)
        world.normals = np.concatenate(normals)
        world.tree = cKDTree(world.centres)
        expected = initial_pose([.09, -.07, .04, .025, -.02, .033])
        scan = (world.centres - expected[:3, 3]) @ expected[:3, :3]
        self.assertTrue(hasattr(estimator, 'register_gicp'), 'GICP registration has not been added')
        result = estimator.register_gicp(world, scan, np.eye(4))
        self.assertTrue(result.accepted, result.reason)
        np.testing.assert_allclose(result.pose, expected, atol=.01)
