import copy
import unittest

from audit_jackal_handoff import check_handoff, TICK_NS


class Handoff(unittest.TestCase):
    def setUp(self):
        self.end = 20 * TICK_NS
        self.bounded = [
            dict(stamp_ns=i*TICK_NS, valid=True, vy_observed=i >= 25,
                 model_vy=i < 25, trajectory_gap=False, xyz=[i*.004, 0, 0])
            for i in range(180)
        ]
        self.strict = [dict(r, model_vy=False, valid=r["vy_observed"]) for r in self.bounded]
        self.nominal = [dict(r, vy_observed=True, model_vy=False) for r in self.bounded]

    def check(self):
        return check_handoff(self.end, self.strict, self.bounded, self.nominal)

    def test_recovery_uses_only_exact_common_post_return_ticks(self):
        recover, windows, _, _ = self.check()
        self.assertEqual(recover, self.end + 5*TICK_NS)
        self.assertEqual([len(v) for v in windows], [50, 150])
        self.assertEqual(windows[0][0][0]["stamp_ns"], recover)
        self.assertEqual(windows[1][-1][0]["stamp_ns"], recover+149*TICK_NS)

    def test_rejects_overlap_missing_clock_and_fallback_reentry(self):
        for change in (dict(model_vy=True), dict(stamp_ns=32*TICK_NS),
                       dict(model_vy=True, vy_observed=False), dict(trajectory_gap=True)):
            with self.subTest(change=change):
                original = copy.copy(self.bounded[31])
                self.bounded[31].update(change)
                with self.assertRaises(ValueError):
                    self.check()
                self.bounded[31] = original

    def test_rejects_delayed_or_discontinuous_handoff(self):
        self.bounded[24]["valid"] = False
        with self.assertRaises(ValueError):
            self.check()
        self.bounded[24]["valid"] = True
        self.bounded[25]["xyz"] = [10, 0, 0]
        with self.assertRaises(ValueError):
            self.check()
