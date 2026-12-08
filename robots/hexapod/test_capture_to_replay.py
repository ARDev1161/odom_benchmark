import unittest

from capture_to_replay import normalize_imu, normalize_truth


def row(t, frame, **fields):
    return {"stamp_ns": t, "message": {
        "header": {"frame_id": frame, "stamp": {"sec": t // 10**9, "nanosec": t % 10**9}},
        **fields,
    }}


class SensorFormat(unittest.TestCase):
    def test_imu_ignores_orientation_and_launch_transient(self):
        rows = [row(t, "base_link", angular_velocity=dict(x=0,y=0,z=0),
                    linear_acceleration=dict(x=0,y=0,z=9.8), orientation="not used")
                for t in (1, 1_500_000_000, 1_500_000_001, 1_510_000_001)]
        got = normalize_imu(rows)
        self.assertEqual(got[0], {"stamp_ns": 1_500_000_001, "accel": [0, 0, 9.8], "gyro": [0, 0, 0]})
        self.assertEqual(len(got), 2)
        with self.assertRaises(ValueError):
            normalize_imu(rows + [rows[-1]])

    def test_truth_only_declared_height_offset(self):
        m = row(1, "odom_ground_truth", child_frame_id="base_footprint",
                pose={"pose":{"position":dict(x=1,y=2,z=.143),"orientation":dict(x=0,y=0,z=0,w=1)}})
        self.assertEqual(normalize_truth([m])[0], {"stamp_ns": 1, "xyz": [1, 2, .24], "quat_xyzw": [0, 0, 0, 1]})
