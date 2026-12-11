"""Checks for evaluator-only Waffle artifact score semantics."""
import unittest
from audit_waffle_flow_source import audit, pose_at, velocity


def flow(t0, t1, vx=1, reason="ok"):
    return dict(start_ns=t0, stamp_ns=t1, vx=vx, vy=0, wz=0,
                reason=reason, inliers=17, residual_px=.04)


def truth(t):
    return dict(stamp_ns=t, xyz=[t * 1e-9, 0, 0], quat_xyzw=[0, 0, 0, 1])


class SourceAuditTest(unittest.TestCase):
    def test_signed_recovered_error_and_common_preservation(self):
        common = flow(0, 50_000_000)
        lost = flow(50_000_000, 100_000_000, reason="texture")
        fixed = flow(50_000_000, 100_000_000, vx=1.1)
        rows = [truth(t) for t in range(0, 100_000_001, 25_000_000)]
        report = audit([common, lost], [common, fixed], rows)
        self.assertEqual(report["groups"]["recovered/reason=texture"]["count"], 1)
        self.assertAlmostEqual(report["groups"]["common"]["rmse_xy_yaw"][0], 0)
        self.assertAlmostEqual(report["groups"]["recovered"]["bias_xy_yaw"][0], .1)
        self.assertAlmostEqual(report["groups"]["recovered"]["sum_signed_forward_increment_m"], .005)
        with self.assertRaisesRegex(ValueError, "previously accepted"):
            audit([common, lost], [dict(common, vx=.9), fixed], rows)

    def test_clock_validation_and_unknown_reference(self):
        row = flow(0, 50_000_000)
        with self.assertRaisesRegex(ValueError, "must match exactly"):
            audit([row], [flow(1, 50_000_000)], [truth(0), truth(50_000_000)])
        self.assertIsNone(pose_at([(0, 0, 0), (1, 0, 0)], [0, 101_000_000], 50_000_000))
        report = audit([row], [row], [truth(0), truth(101_000_000)])
        self.assertEqual(report["coverage"]["common_unmatched"], 1)

    def test_camera_lever_arm_during_pure_yaw(self):
        from math import pi, sqrt
        vx, vy, wz = velocity((0, 0, 0), (0, 0, pi / 2), 1.0)
        self.assertAlmostEqual(vx, 0)
        self.assertAlmostEqual(vy, .17 * sqrt(2))
        self.assertAlmostEqual(wz, pi / 2)


if __name__ == "__main__":
    unittest.main()
