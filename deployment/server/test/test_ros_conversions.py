"""检查深度单位、无效采样值、地图坐标轴和 PointCloud2 消息的字节格式。

运行命令（Bash）：
    cd /nvme/cch/3DGS_SLAM
    source deployment/server/env/activate.sh
    python deployment/server/test/test_ros_conversions.py
"""

from pathlib import Path
import struct
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "MonoGS"))
from utils.ros_utils import OPTICAL_TO_ROS, depth_to_metres, pack_xyz_rgb


class RosConversionsTest(unittest.TestCase):
    def test_depth_units_and_invalid_samples(self):
        source = np.array([[1000, 2000, 0]], dtype=np.uint16)
        np.testing.assert_allclose(depth_to_metres(source, 0.001), [[1, 2, 0]])
        np.testing.assert_array_equal(source, [[1000, 2000, 0]])
        np.testing.assert_array_equal(depth_to_metres(np.array([np.nan, np.inf, -1]), 1), [0, 0, 0])
        for scale in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                depth_to_metres(source, scale)

    def test_optical_axes_and_handedness(self):
        rotation = OPTICAL_TO_ROS[:3, :3]
        np.testing.assert_array_equal(rotation @ [0, 0, 1], [1, 0, 0])
        np.testing.assert_array_equal(rotation @ [1, 0, 0], [0, -1, 0])
        np.testing.assert_array_equal(rotation @ [0, 1, 0], [0, 0, -1])
        self.assertAlmostEqual(np.linalg.det(rotation), 1)

    def test_xyz_rgb_wire_format(self):
        payload = pack_xyz_rgb(np.array([[1., 2., 3.], [-1., 0., 4.]]), np.array([[1., 0., 0.], [0., 1., 1.]]))
        self.assertEqual(len(payload), 32)
        self.assertEqual(struct.unpack_from("<fffI", payload), (1., 2., 3., 0xFF0000))
        self.assertEqual(struct.unpack_from("<fffI", payload, 16), (-1., 0., 4., 0x00FFFF))


if __name__ == "__main__":
    unittest.main()
