
import unittest
import numpy as np
from x500_depth_keyframes import select_indices, latest_only

class KeyframeTests(unittest.TestCase):
    def select(self, values, interval_ms=100, gap_ms=100):
        depths = np.stack([np.full((480, 640), v, 'f') if np.isscalar(v) else v
                           for v in values])
        return select_indices(np.arange(len(values)) * interval_ms * 1_000_000, depths,
                              transport_max_ns=gap_ms * 1_000_000)

    def test_stationary_and_subthreshold(self):
        self.assertEqual(self.select([3] * 9), [(0, "anchor"), (7, "deadline")])
        self.assertEqual(self.select([3 + i * .001 for i in range(9)]),
                         [(0, "anchor"), (7, "deadline")])

    def test_min_interval_and_prefix(self):
        self.assertEqual(self.select([3, 4, 4]), [(0, "anchor"), (2, "change")])
        self.assertEqual(self.select([3, 4, 4, 3, 3])[:2], self.select([3, 4, 4]))
        self.assertEqual(self.select([3, 3, 3, 3.04]), [(0, "anchor"), (3, "change")])

    def test_joint_validity_breaks_gauge(self):
        a = np.full((480, 640), 3., 'f')
        b = a.copy()
        a[:, :185] = np.nan
        b[:, 455:] = np.nan
        # Each image has 80% valid ROI, but their joint support is only 60%.
        self.assertEqual(self.select([a, a, b, a]), [(0, "anchor"), (2, "low_support"), (3, "anchor")])

    def test_labeled_and_unannounced_gaps(self):
        self.assertEqual(self.select([3, np.nan, 3, 3.1, 3.1]),
                         [(0, "anchor"), (1, "missing"), (2, "anchor"), (4, "change")])
        d = np.full((4, 480, 640), 3., 'f')
        self.assertEqual(select_indices([0, 33_000_000, 180_000_000, 210_000_000], d,
                                       transport_max_ns=100_000_000),
                         [(0, "anchor"), (2, "gap_before")])

    def test_queue_overwrites_one_pending_and_flushes_boundary(self):
        out, dropped = latest_only([(0, "anchor"), (1, "change"), (2, "change"), (3, "change"),
                                    (4, "change"), (5, "missing"), (6, "anchor"), (7, "deadline")],
                                   [0, 20, 25, 30, 110, 120, 130, 300], 70)
        self.assertEqual([(x[0], x[2], x[3]) for x in out],
                         [(0, 0, 0), (1, 20, 90), (3, 90, 160),
                          (5, 120, 120), (6, 130, 130), (7, 300, 370)])
        self.assertEqual(dropped, [2, 4])
