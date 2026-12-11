from dataclasses import replace
import unittest

from imu_impact import Event
from imu_impact_command import Brake, context


class ContextTest(unittest.TestCase):
    def setUp(self):
        self.event = Event(1., 1.015, "probable_impact", (-.3, 0., 0.), -.1, "onset")

    def test_availability_at_trigger_not_at_decision(self):
        self.assertEqual(context(self.event, [Brake(.998, 1.001, .8, 0.)]), "unknown")
        self.assertEqual(context(self.event, [Brake(.998, 1., .8, 0.)]), "recent_brake")

    def test_old_weak_and_missing_command(self):
        self.assertEqual(context(self.event, [Brake(.96, .96, .8, 0.), Brake(.999, .999, 0., 0.)]), "no_observed_recent_brake")
        self.assertEqual(context(self.event, [Brake(.999, .999, .8, .7)]), "no_observed_recent_brake")
        self.assertEqual(context(self.event, []), "unknown")

    def test_flags_regardless_of_axis_and_leaves_label_unchanged(self):
        e = replace(self.event, delta_v=(0., .3, 0.))
        self.assertEqual(context(e, [Brake(.99, .995, .8, 0.)]), "recent_brake")
        self.assertEqual(e.label, "probable_impact")

    def test_impossible_timestamp_not_valid(self):
        with self.assertRaises(ValueError):
            Brake(1.01, 1., .8, 0.)
