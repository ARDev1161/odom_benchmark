import json
import unittest

from wheel_support import WHEEL_NAMES, score


def sensor(stamp, dq=(2.0, 3.0)):
    return dict(stamp_ns=stamp, dq=list(dq))


def evaluator(stamp, left=None, right=None, tilt=0.0):
    return dict(stamp_ns=stamp, left=left, right=right, base_tilt_rad=tilt)


def support(slip=.01, tilt=.05):
    return dict(normal_load_n=10.0, max_slip_m_s=slip, axle_tilt_rad=tilt)


class WheelSupportCase(unittest.TestCase):
    def setUp(self):
        self.summary = dict(
            joint_names=list(reversed(WHEEL_NAMES)),
            wheel_geometry=[dict(joint=n, axis=[0, 1, 0], radius_m=.127)
                            for n in WHEEL_NAMES],
        )

    def test_absence_tilt_and_slip_remain_distinct(self):
        result = score(self.summary,
                       [sensor(2_000_000*i) for i in range(4)],
                       [evaluator(0, support(), support()),
                        evaluator(2_000_000, support()),
                        evaluator(4_000_000, support(.3), support(), tilt=.9),
                        evaluator(6_000_000, support(), support())])
        phase = result["phases"]["0_3s"]
        self.assertEqual(phase["support_counts"], {"neither": 0, "left_only": 1,
                                                 "right_only": 0, "both": 3})
        self.assertEqual(phase["dual_support_max_contact_slip_m_s"], .3)
        self.assertEqual(phase["max_base_tilt_rad"], .9)
        self.assertAlmostEqual(phase["spin_abs_peak_m_s"]["left"], .381)
        self.assertAlmostEqual(phase["spin_abs_peak_m_s"]["right"], .254)
        self.assertFalse(result["estimator_input"])

    def test_exact_timestamp_pairing_and_unique_times(self):
        for stamps in [(0, 3), (0, 0)]:
            with self.assertRaises(ValueError):
                score(self.summary, [sensor(0), sensor(2)], [evaluator(s) for s in stamps])
        with self.assertRaises(ValueError):
            score(self.summary, [sensor(0)], [])

    def test_reject_missing_or_invalid_geometry(self):
        self.summary["wheel_geometry"][1]["axis"] = [0, -1, 0]
        with self.assertRaises(ValueError):
            score(self.summary, [sensor(0)], [evaluator(0)])

    def test_nonfinite_contact_is_not_absence(self):
        with self.assertRaises(ValueError):
            score(self.summary, [sensor(0)], [evaluator(0, support(float("nan")))])
