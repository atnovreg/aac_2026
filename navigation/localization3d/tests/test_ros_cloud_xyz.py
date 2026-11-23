from importlib.util import find_spec
import struct
import unittest

import numpy as np


@unittest.skipUnless(find_spec('sensor_msgs_py'), 'requires the ROS 2 sensor message packages')
class CloudXYZTest(unittest.TestCase):
    def cloud(self, points, *, bigendian=False, row_padding=0):
        from sensor_msgs.msg import PointCloud2, PointField

        layout = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7),
                  ('tag', 16, 2), ('line', 17, 2), ('timestamp', 18, 8)]
        fields = [PointField(name=name, offset=offset, datatype=dtype, count=1)
                  for name, offset, dtype in layout]
        record = struct.Struct(('>' if bigendian else '<') + 'ffffBBd')
        data = b''.join(record.pack(*xyz, float('nan'), 1, 2, float('nan'))
                        + bytes(row_padding) for xyz in points)
        return PointCloud2(fields=fields, width=1, height=len(points), point_step=record.size,
                           row_step=record.size + row_padding, data=data, is_dense=True,
                           is_bigendian=bigendian)

    def test_livox_mixed_fields_keep_only_finite_xyz(self):
        from navigation.localization3d.ros_localizer import cloud_xyz

        cloud = self.cloud([(1., 2., 3.), (float('nan'), 1., 2.), (1., float('inf'), 2.)])
        np.testing.assert_array_equal(cloud_xyz(cloud), [[1., 2., 3.]])

    def test_big_endian_padded_rows_are_read_without_mutating_cloud(self):
        from navigation.localization3d.ros_localizer import cloud_xyz

        cloud = self.cloud([(1., 2., 3.), (4., 5., 6.)], bigendian=True, row_padding=6)
        raw = bytes(cloud.data)
        np.testing.assert_array_equal(cloud_xyz(cloud), [[1., 2., 3.], [4., 5., 6.]])
        self.assertEqual(bytes(cloud.data), raw)

    def test_missing_coordinate_is_rejected_as_bad_input(self):
        from navigation.localization3d.ros_localizer import cloud_xyz

        cloud = self.cloud([(1., 2., 3.)])
        cloud.fields = [field for field in cloud.fields if field.name != 'z']
        with self.assertRaises(ValueError):
            cloud_xyz(cloud)
