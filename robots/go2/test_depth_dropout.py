import unittest
import xml.etree.ElementTree as ET

import numpy as np

from depth_dropout import pair_plan, report_plan
from scenario import add_holdout_geometry


class DepthDropoutTests(unittest.TestCase):
    def test_missing_frames_reanchor_no_bridge_and_preserve_adjacent_pair(self):
        t = np.array([0, 80, 160, 240, 320, 400, 480, 560]) * 1_000_000
        keep = np.array([1, 1, 0, 0, 0, 1, 1, 1], bool)
        self.assertEqual(pair_plan(t, keep, None), [(0, 1), (1, 5), (5, 6), (6, 7)])
        self.assertEqual(pair_plan(t, keep, 150_000_000), [(0, 1), (5, 6), (6, 7)])

    def test_outage_capture_geometry_differs_without_collision_changes(self):
        first, new = ET.Element("world"), ET.Element("world")
        add_holdout_geometry(first)
        add_holdout_geometry(new, "outage")
        self.assertEqual(len(new.findall("model")), 4)
        self.assertTrue(all(a.findtext("pose") != b.findtext("pose")
                            for a, b in zip(first, new)))
        self.assertEqual(new.findall(".//collision"), [])
        with self.assertRaisesRegex(ValueError, "unknown"):
            add_holdout_geometry(new, "unknown")

    def test_stamp_failure_and_exact_limit(self):
        with self.assertRaises(ValueError):
            pair_plan(np.array([0, 0, 1]), [1, 1, 1], 150)
        with self.assertRaises(ValueError):
            pair_plan(np.array([0, 1, 0]), [1, 1, 1], 150)
        self.assertEqual(pair_plan(np.array([0, 150, 301, 451]), [1, 1, 1, 1], 150), [(0, 1), (2, 3)])

    def test_recovery_not_claimed_before_two_available_frames(self):
        ns = 1_000_000
        t = np.array([0, 80, 160, 240, 320, 400, 480, 560, 640]) * ns
        rows = [(0, 1, True), (5, 6, False), (6, 7, True), (7, 8, True)]
        data = report_plan(t, rows, ((120 * ns, 360 * ns),))
        self.assertEqual(data['max_interval_between_planar_stamps_ns'], 480 * ns)
        self.assertEqual(data['outages'][0]['recovery_since_requested_end_ns'], 200 * ns)
        self.assertEqual(data['outages'][0]['first_planar_anchor_ns'], 480 * ns)
        self.assertIsNone(report_plan(t, [(0, 1, True)], ((120 * ns, 360 * ns),))['outages'][0]['recovery_since_requested_end_ns'])
