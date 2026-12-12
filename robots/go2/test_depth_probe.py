from array import array
import struct
import unittest

import numpy as np

from depth_probe import decode, exact_pairs
from scenario import keep_sensor, stream_timing


class DepthAuditTest(unittest.TestCase):
    def test_sensor_is_exact_and_opt_in(self):
        self.assertTrue(keep_sensor("imu", "imu_sensor", False))
        self.assertFalse(keep_sensor("rgbd_camera", "d455_rgbd_camera", False))
        self.assertTrue(keep_sensor("rgbd_camera", "d455_rgbd_camera", True))
        self.assertFalse(keep_sensor("gpu_lidar", "lidar_l1", True))
        self.assertFalse(keep_sensor("rgbd_camera", "other", True))

    def test_joint_timing_diagnoses_without_repair(self):
        repeated_and_gapped = stream_timing([4_000_000, 0, 312_000_000, -4_000_000])
        self.assertFalse(repeated_and_gapped["passes_existing_timing_gate"])
        self.assertEqual(repeated_and_gapped["duplicate_stamps"], 1)
        self.assertEqual(repeated_and_gapped["backwards_stamps"], 1)
        self.assertEqual(repeated_and_gapped["gaps_over_250ms"], 1)
        self.assertTrue(stream_timing([4_000_000, 8_000_000])["passes_existing_timing_gate"])

    def test_native_endianness_and_padding(self):
        data = b"".join(struct.pack(">5H", *([1234 + i] * 5)) + b"XX" for i in range(5))
        out = decode(data, "16UC1", True, 5, 5, 12)
        self.assertEqual(out.shape, (2, 2))
        np.testing.assert_allclose(out, [[1.234, 1.234], [1.238, 1.238]])
        out = decode(array("B", struct.pack("<f", 3.25)), "32FC1", False, 1, 1, 4)
        self.assertEqual(float(out[0, 0]), 3.25)

    def test_reject_non_depth_or_incorrect_stride(self):
        for args in [("rgb8", False, 1, 1, 4), ("32FC1", False, 2, 1, 4)]:
            with self.assertRaises(ValueError):
                decode(bytes(4), *args)

    def test_exact_pair_only_and_correct_frame(self):
        k = (10., 0., 2., 0., 10., 3., 0., 0., 1.)
        data = (np.ones((2, 2)), (5, 5, "d455", "32FC1"))
        images = {10: data, 20: data, 35: data}
        infos = {10: (5, 5, "d455", k), 21: (5, 5, "d455", k)}
        stamps, pairs = exact_pairs(images, infos, 0, 35)
        self.assertEqual(stamps, [10, 20])
        self.assertEqual([row[0] for row in pairs], [10])
        infos[20] = (5, 5, "wrong", k)
        with self.assertRaises(ValueError):
            exact_pairs(images, infos, 0, 35)
