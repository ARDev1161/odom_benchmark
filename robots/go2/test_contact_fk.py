import unittest
import numpy as np
from contact_fk import estimate, point_velocity, support_at


class ForwardKinematicsAudit(unittest.TestCase):
    def test_foot_center_transport_includes_gyro_and_backward_fk(self):
        # 1mm backward foot motion in 4ms and +1 rad/s yaw at x=0.2.
        np.testing.assert_allclose(
            point_velocity([.2, -.001, -.3], [.2, 0, -.3], [0, 0, 1], 4_000_000),
            [-.001, .05, 0], atol=1e-12)

    def test_latest_positive_is_causal_and_bounded_with_no_swing_label(self):
        rows = [(1_000_000, True), (2_000_000, False), (4_000_000, True)]
        self.assertEqual(support_at(rows, 1_500_000, 500_000), 500_000)
        self.assertIsNone(support_at(rows, 1_500_000, 499_999))
        self.assertIsNone(support_at(rows, 3_999_999, 4_000_000))
        self.assertIsNone(support_at([], 10_000_000, 4_000_000))

    def test_estimator_abstains_instead_of_bridging_joint_gap_or_contact_silence(self):
        joints = [{"stamp_ns": t, "frame": "base_link", "position": {}} for t in
                  (1_000_000, 5_000_000, 20_000_000, 24_000_000)]
        imu = [{"stamp_ns": 4_000_000, "frame": "imu_link", "gyro": [0, 0, 0]},
               {"stamp_ns": 24_000_000, "frame": "imu_link", "gyro": [0, 0, 0]}]
        events = [{"stamp_ns": 5_000_000, "leg": "lf", "floor_pairs": 1},
                  {"stamp_ns": 20_000_000, "leg": "rf", "floor_pairs": 1}]
        rows = list(estimate(joints, imu, events, lambda leg, q: np.zeros(3)))
        self.assertEqual([r["status"] for r in rows], ["ok", "joint_gap", "ok"])
        self.assertEqual(rows[0]["foot_age_ns"], {"lf": 0, "rf": None, "lh": None, "rh": None})
        self.assertEqual(rows[2]["foot_age_ns"]["rf"], 4_000_000)
        self.assertIsNone(rows[2]["candidates"]["exact"])
        self.assertIsNone(rows[2]["candidates"]["fresh_two"])
