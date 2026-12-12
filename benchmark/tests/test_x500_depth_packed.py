import unittest

import numpy as np

from x500_depth_search_cache import _kernel, _packed_supported, register_depth


class PackedProjectionTests(unittest.TestCase):
    @unittest.skipUnless(_packed_supported(), "needs Linux x86 with SSE4.1")
    def test_kernel_rounds_each_lane_ties_to_even_and_checks_bounds(self):
        x = np.array([.5, 1.5, 2.5, 1.5, -.51, 3.5])
        y = np.array([1.5, .5, 2.5, 1.5, .5, .5])
        z = np.ones(len(x), dtype=np.float32)
        b = 1 + np.arange(16, dtype=np.float32) / 64
        b[10] = np.nan
        expected = [8/64, 2/64, .30, .30, .30, .30]
        for packed in (False, True):
            residual = np.empty(len(x), dtype=np.float64)
            _kernel(packed)(len(x), x, y, z, b, 4, 4, 1, 0, 1, 1, 0, 0, 0, residual)
            np.testing.assert_array_equal(residual, expected)


    @unittest.skipUnless(_packed_supported(), "needs Linux x86 with SSE4.1")
    def test_exact_dense_result_for_ties_and_invalid_destination(self):
        yy, xx = np.mgrid[:480, :640]
        a = np.where(xx < 320, 3., 4.).astype(np.float32)
        b = np.roll(a, 4, axis=1)
        b[(xx + yy) % 31 == 0] = np.nan
        b[(xx + yy) % 43 == 0] = np.inf
        k = np.array([[350., 0., 319.5], [0., 350., 239.5], [0., 0., 1.]])
        for refine in (False, True):
            self.assertEqual(register_depth(a, b, k, refine=refine),
                             register_depth(a, b, k, refine=refine, packed_projection=True))

    @unittest.skipUnless(_packed_supported(), "needs Linux x86 with SSE4.1")
    def test_flat_wall_stays_ambiguous(self):
        a = np.full((480, 640), 3., dtype=np.float32)
        k = np.array([[432.496, 0., 319.5], [0., 432.496, 239.5], [0., 0., 1.]])
        dense = register_depth(a, a, k)
        self.assertFalse(dense["lateral_confident"])
        self.assertEqual(dense, register_depth(a, a, k, packed_projection=True))
