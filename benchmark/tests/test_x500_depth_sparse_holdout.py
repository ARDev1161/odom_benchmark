import unittest

import numpy as np
from x500_depth_sparse_ab import run_paired


class SparseHoldoutTest(unittest.TestCase):
    def test_pair_sampler_rejects_inconsistent_cadence(self):
        from x500_depth_sparse_holdout import selected_inputs

        stamps = np.array([1, 100_000_001, 370_000_001, 410_000_001, 620_000_001])
        got, _, _ = selected_inputs(stamps, np.arange(5), None)
        self.assertEqual(got.tolist(), [1, 370_000_001, 620_000_001])
        with self.assertRaises(ValueError):
            selected_inputs(stamps[::-1], np.arange(5), None)

    def test_exact_pair_interfaces_have_only_requested_arms(self):
        stamps = np.array([1, 225_000_001])
        missing = np.full((2, 480, 640), np.nan, dtype="float32")
        pairs, arms, timings = run_paired(stamps, missing, None, lambda *a, **k: [], 1,
                                          strides=(4, 8))
        self.assertEqual(pairs, [])
        self.assertEqual(set(arms), {4, 8})
        self.assertEqual(set(timings), {4, 8})
