import math
import unittest

import contact_trajectory as ct


def pred(t, v=(1., 0., 0.), gyro=0.):
    return {"stamp_ns": t * ct.STEP, "frame": "base_link",
            "velocity_m_s": v, "gyro_z_rad_s": gyro}


def truth(t, x, y, yaw=0.):
    return {"stamp_ns": t * ct.STEP, "message": {
        "header": {"frame_id": "odom_ground_truth"}, "child_frame_id": "base_footprint",
        "pose": {"pose": {"position": {"x": x, "y": y}, "orientation": {
            "x": 0., "y": 0., "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}}}}}


class TrajectoryTest(unittest.TestCase):
    def test_trapezoid_and_gyro_rotate_both_endpoints(self):
        rows = [pred(1, (1., 0., 0.), 25 * math.pi),
                pred(2, (2., 0., 0.), 25 * math.pi)]
        for got, expect in zip(ct.integrate(rows)[-1], (.01, .02, math.pi / 2)):
            self.assertAlmostEqual(got, expect)

    def test_fk_unavailable_and_absent_grid_ticks_never_bridge(self):
        rows = [pred(1), pred(2), pred(3, None), pred(4), pred(5), pred(7), pred(8)]
        actual = [truth(t, t * .02, 0.) for t in range(1, 9)]
        d = ct.evaluate(rows, actual, [ct.STEP, 9 * ct.STEP])
        self.assertEqual(d["possible_intervals"], 7)
        self.assertEqual(d["baseline_available_intervals"], 5)
        self.assertEqual(d["paired_intervals"], 3)
        self.assertEqual([s["start_ns"] // ct.STEP for s in d["segments"]], [1, 4, 7])
        self.assertAlmostEqual(d["contact_fk_ate_m"], 0.)
        self.assertAlmostEqual(d["zero_ate_m"], .02)

    def test_truth_only_changes_errors_not_integrated_trajectory_and_is_local_gauge(self):
        p = [pred(1), pred(2)]
        a = [truth(1, 9., 8., math.pi / 2), truth(2, 9., 8.02, math.pi / 2)]
        b = [truth(1, 4., 5.), truth(2, 4.04, 5.)]
        first = ct.evaluate(p, a, [ct.STEP, 3 * ct.STEP])
        second = ct.evaluate(p, b, [ct.STEP, 3 * ct.STEP])
        self.assertAlmostEqual(first["contact_fk_ate_m"], 0.)
        self.assertAlmostEqual(second["contact_fk_ate_m"], .02)
        self.assertEqual(first["segments"][0]["contact_fk_end_xy_m"],
                         second["segments"][0]["contact_fk_end_xy_m"])

    def test_unpaired_truth_is_not_double_counted(self):
        d = ct.evaluate([pred(t) for t in range(1, 4)], [truth(1, 0., 0.), truth(3, .04, 0.)],
                        [ct.STEP, 4 * ct.STEP])
        self.assertEqual(d["fk_available_intervals"], 2)
        self.assertEqual(d["baseline_available_intervals"], 2)
        self.assertEqual(d["paired_intervals"], 0)
        self.assertIsNone(d["contact_fk_ate_m"])

    def test_reject_invalid_stamps_and_nonfinite_input(self):
        with self.assertRaises(ValueError):
            ct.evaluate([pred(2), pred(1)], [], [ct.STEP, 9 * ct.STEP])
        with self.assertRaises(ValueError):
            ct.evaluate([pred(1, gyro=math.nan)], [], [ct.STEP, 9 * ct.STEP])
