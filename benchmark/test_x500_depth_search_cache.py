"""Compare output of the benchmark-only depth search against its pinned ancestor."""
import os
import unittest
from pathlib import Path

import numpy as np

from x500_depth_search_cache import register_depth


from x500_depth_runtime_audit import benchmark, frozen_temporal_functions


class DepthSearchEquivalence(unittest.TestCase):
    def test_flat_wall_rejection_and_uneven_invalid_destinations(self):
        reference, estimate = frozen_temporal_functions()
        k = np.array([[432.496, 0., 319.5], [0., 432.496, 239.5], [0., 0., 1.]])
        wall = np.full((480, 640), 3., dtype=np.float32)
        damaged = wall.copy()
        damaged[::4] = np.nan
        damaged[:, ::7] = np.inf
        # Near depths push otherwise valid source samples outside destination borders.
        near = np.full_like(wall, 1.03)
        non_contiguous = damaged[:, ::-1]
        self.assertFalse(register_depth(wall, wall, k)["lateral_confident"])
        for a, b in ((wall, wall), (near, non_contiguous)):
            for refine in (False, True):
                self.assertEqual(reference(a, b, k, refine=refine), register_depth(a, b, k, refine=refine))
        rows = estimate([1, 2, 3], np.stack([wall] * 3), k, refine=True, register=register_depth)
        self.assertEqual([r["status"] for r in rows], ["anchor", "rejected_registration", "anchor"])

    @unittest.skipUnless(os.environ.get("X500_TEMPORAL_ARTIFACT"), "requires exact CI observation ZIP")
    def test_current_artifact(self):
        evidence = benchmark(Path(os.environ["X500_TEMPORAL_ARTIFACT"]), repeats=1)
        self.assertEqual(evidence["nominal"]["refined"]["statuses"], ["anchor"] + ["accepted"] * 6)
        self.assertEqual(evidence["gap"]["refined"]["statuses"],
                         ["anchor", "accepted", "accepted", "missing_depth", "anchor", "accepted", "accepted"])
