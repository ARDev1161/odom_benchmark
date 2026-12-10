import unittest
from unittest.mock import patch

from compare_flow_fused_retry import compare


class PairedReplayTest(unittest.TestCase):
    def test_intersection_preserves_initial_gauge_and_reports_new_support(self):
        q = [0., 0., 0., 1.]
        a = [dict(stamp_ns=t, valid=v, xyz=[0., 0., 0.], quat_xyzw=q)
             for t, v in zip((10, 20, 40, 80), (False, False, True, True))]
        b = [dict(row, valid=(i != 3)) for i, row in enumerate(a)]
        truth = [dict(row) for row in b]
        with patch("compare_flow_fused_retry.trajectory", side_effect=lambda truth, rows: [r["valid"] for r in rows]):
            r = compare(a, b, truth, [10, 20, 40, 80])
        self.assertEqual(r["valid_both"], 1)
        self.assertEqual(r["valid_only_baseline"], 1)
        self.assertEqual(r["valid_only_candidate"], 2)
        self.assertEqual(r["baseline"]["longest_invalid_ns"], 30)
        self.assertEqual(r["baseline"]["common_valid"], [False, False, True, False])
        self.assertEqual(r["candidate"]["common_valid"], r["baseline"]["common_valid"])
        with self.assertRaisesRegex(ValueError, "acquisition clock"):
            compare(a, b, truth, [10, 20, 40, 81])


if __name__ == "__main__":
    unittest.main()
