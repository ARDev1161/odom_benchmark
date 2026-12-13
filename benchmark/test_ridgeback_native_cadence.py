import unittest

from export_clearpath_scans import Decimator
from ridgeback_native_cadence import expected_pairs, residual_rows
from ridgeback_lateral_disagreement import Wheel


class NativeCadenceTest(unittest.TestCase):
    def test_explicit_native_keeps_24_ms_and_rejects_duplicate(self):
        d = Decimator(0)
        t = 1_000_000_000
        self.assertTrue(d.add(t))
        self.assertTrue(d.add(t + 24_000_000))
        self.assertFalse(d.add(t + 24_000_000))
        for invalid in (-1, 24_000_000):
            with self.assertRaises(ValueError):
                Decimator(invalid)

    def test_disjoint_pair_phases_and_rejections_break_run(self):
        t = 1_000_000_000
        st = [t + n * 24_000_000 for n in range(7)]
        self.assertEqual(expected_pairs(st, 0), [(st[0], st[1]), (st[2], st[3]), (st[4], st[5])])
        self.assertEqual(expected_pairs(st, 1), [(st[1], st[2]), (st[3], st[4]), (st[5], st[6])])
        with self.assertRaises(ValueError):
            expected_pairs(st, -1)
        a, b = st[:2]
        data = [(a, b, "rejected", None), (st[2], st[3], "ok", (0., .001, 0.))]
        rows = list(residual_rows(data, [Wheel(t, 0., .2, 0.)], [st[0], st[2], st[4]]))
        self.assertEqual(rows[0], (st[2], a, b, None))
        self.assertEqual(rows[1][:3], (st[4], st[2], st[3]))
        self.assertAlmostEqual(rows[1][3], .2 - .001/.024)
