import unittest

from ridgeback_lateral_disagreement import LIDARS, NS, Pair
from ridgeback_disagreement_holdout import change_lidar, common_rows, gap_counts


class Holdout(unittest.TestCase):
    def test_lidar_injection_preserves_other_stream_and_mixed_boundaries(self):
        lidar = LIDARS[0]
        pairs = {k: [Pair(9, 11, .1, .2, .3), Pair(12, 14, .1, .2, .3)] for k in LIDARS}
        biased = change_lidar(pairs, lidar, 10, 15, .25)
        self.assertEqual(biased[lidar], [pairs[lidar][0], Pair(12, 14, .1, .45, .3)])
        self.assertIs(biased[LIDARS[1]], pairs[LIDARS[1]])
        dropped = change_lidar(pairs, lidar, 10, 15)
        self.assertEqual(dropped[lidar], [])
        self.assertEqual(len(pairs[lidar]), 2)

    def test_common_rows_require_identical_publish_and_interval(self):
        n = [(10, 1, 9, 0.), (20, 11, 19, None), (30, 21, 29, .04)]
        f = [(10, 1, 9, .25), (20, 11, 19, 0.), (31, 21, 29, .04)]
        self.assertEqual(common_rows(n, f), ([n[0]], [f[0]]))

    def test_stale_health_is_unavailable_not_zero_and_recovers(self):
        rows = [(NS, NS-100_000_000, NS, 0.), (3*NS, 3*NS-100_000_000, 3*NS, 0.)]
        got = gap_counts(rows, [NS, NS+300_000_000, NS+300_000_001, 2*NS, 3*NS],
                         NS, 2*NS)
        self.assertEqual(got["available_ticks"], 2)
        self.assertEqual(got["unavailable_ticks"], 1)
        self.assertEqual(got["first_unavailable_s"], .300000001)
        self.assertEqual(got["first_usable_pair_after_gap_s"], 1.)


if __name__ == "__main__":
    unittest.main()
