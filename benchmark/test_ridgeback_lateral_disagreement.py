import math
import unittest

from ridgeback_lateral_disagreement import Pair, Wheel, integrate, replay, score, twist_delta, LIDARS

MS = 1_000_000
BASE = 1_000 * MS


class LateralDisagreement(unittest.TestCase):
    def test_integrates_turn_in_pair_start_frame(self):
        self.assertAlmostEqual(twist_delta(1, .2, 1, math.pi / 2)[1], 1.2)
        w = [Wheel(BASE, 1, .2, 1)]
        got = integrate(w, BASE, BASE + 100 * MS)
        self.assertAlmostEqual(got, twist_delta(1, .2, 1, .1)[1])

    def test_no_future_wheel_or_stale_holes(self):
        t = BASE + 100 * MS
        self.assertAlmostEqual(integrate([Wheel(BASE, 0, 1, 0),
                                         Wheel(t, 0, 9, 0)], BASE, t), .1)
        self.assertIsNone(integrate([Wheel(BASE + MS, 0, 1, 0)], BASE, t))
        self.assertIsNone(integrate([Wheel(BASE, 0, 1, 0),
                                     Wheel(t + 200 * MS, 0, 1, 0)], BASE, t + 200 * MS))
        self.assertIsNone(integrate([Wheel(BASE, 0, 1, 0),
                                     Wheel(t + 100 * MS, 0, 1, 0)], BASE, t + 100 * MS))

    def test_publication_is_causal_and_stale_is_unavailable(self):
        p = Pair(BASE, BASE + 100*MS, 0, .2, 0)
        pairs = {LIDARS[0]: [p], LIDARS[1]: []}
        ticks = [BASE + i*MS for i in (80, 105, 106, 405)]
        trace, health = replay([Wheel(BASE, 0, 0, 0)], pairs, ticks)
        self.assertEqual(len(trace[LIDARS[0]]), 1)
        now, start, end, residual = trace[LIDARS[0]][0]
        self.assertEqual((now, start, end), (BASE+105*MS, BASE, p.end))
        self.assertAlmostEqual(residual, -.2)
        self.assertEqual(health[LIDARS[0]]["available"], 2)
        self.assertEqual(health[LIDARS[0]]["stale_pair"], 1)
        self.assertEqual(health[LIDARS[1]]["no_pair"], 4)
        self.assertEqual(health[LIDARS[1]]["available"], 0)

    def test_gaps_reset_detection_and_latency_uses_publication(self):
        data = [(BASE+i*MS, BASE+(i-110)*MS, BASE+(i-10)*MS, .25)
                for i in (110, 210, 600, 710, 820, 930)]
        summary = score(data, .1, [(BASE+500*MS, BASE+950*MS, .2)], BASE)
        self.assertEqual(summary["false_alarm_episodes"], 0)
        self.assertEqual(summary["faults"][0]["first_alarm_latency_s"], .32)
        self.assertEqual(summary["faults"][0]["usable_pairs"], 4)
