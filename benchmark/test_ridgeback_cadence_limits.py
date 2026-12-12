import unittest

from ridgeback_cadence_limits import cadence, episodes_from, summarize
from ridgeback_frozen_contact import STEP


class CadenceTests(unittest.TestCase):
    def test_interval_and_online_hits_are_separate(self):
        ms = 1_000_000
        trace = [(20*ms, 10*ms, 18*ms, .03), (30*ms, 18*ms, 28*ms, .03),
                 (40*ms, 28*ms, 38*ms, .03)]
        summary = summarize(trace, [(27*ms, 35*ms)], 0)
        self.assertEqual(summary["episodes"][0]["alarm_supports_overlapping"], 1)
        self.assertEqual(summary["episodes"][0]["alarms_emitted_during"], 0)
        self.assertEqual(summary["episodes"][0]["usable_emissions_during"], 1)

    def test_run_length_is_unchanged(self):
        ms = 1_000_000
        trace = [(20*ms, 10*ms, 20*ms, .03), (30*ms, 20*ms, 30*ms, -.03),
                 (40*ms, 30*ms, 40*ms, .03), (50*ms, 40*ms, 50*ms, .02)]
        self.assertEqual(summarize(trace, [], 0)["alarm_emissions"], 0)

    def test_unknown_contact_breaks_contiguous_episode(self):
        s = STEP
        self.assertEqual(episodes_from([s, 2*s, 3*s, 4*s], [True, None, True, True], 0, 9*s),
                         [(s, 2*s), (3*s, 5*s)])

    def test_native_contiguous_and_published_disjoint_lattices(self):
        ms = 1_000_000
        times = list(range(0, 301*ms, 25*ms))
        self.assertEqual(cadence(times, 100*ms, 2),
                         [(0, 100*ms), (200*ms, 300*ms)])
        self.assertEqual(cadence(times, 100*ms, 1),
                         [(0, 100*ms), (100*ms, 200*ms), (200*ms, 300*ms)])
