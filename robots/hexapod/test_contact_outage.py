import unittest

from contact_outage import suppress, paired_errors


class OutageTest(unittest.TestCase):
    def test_only_contact_is_removed_end_exclusive(self):
        rows = [(t, source) for t in (10, 20, 30, 40)
                for source in ("imu", "contact", "clock")]
        remaining = suppress(rows, 20, 40)
        self.assertEqual([t for t, s in remaining if s == "contact"], [10, 40])
        self.assertEqual([r for r in remaining if r[1] != "contact"],
                         [r for r in rows if r[1] != "contact"])

    def test_gap_does_not_enter_local_paired_error(self):
        def row(x, valid=True):
            return {"valid": valid, "trajectory_gap": False,
                    "xyz": [x, 0., 0.], "quat_xyzw": [0., 0., 0., 1.]}
        full = dict(enumerate([row(x) for x in range(5)]))
        cut = dict(enumerate([row(0), row(1), row(2, False), row(700), row(702)]))
        truth = {i: (float(i), 0., 0.) for i in range(5)}
        result = paired_errors(list(full), full, cut, truth)
        self.assertEqual(result["paired_intervals"], 2)
        self.assertAlmostEqual(result["masked_xy_rmse_m"], 2. ** -.5)
        self.assertEqual(result["baseline_xy_rmse_m"], 0.)
        self.assertEqual([s["start_ns"] for s in result["paired_spans"]], [0, 3])
