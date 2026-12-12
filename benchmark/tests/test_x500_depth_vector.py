import unittest
from unittest.mock import patch

import numpy as np

from x500_depth_search_cache import _kernel, _vector_supported, register_depth



class VectorSelectionTests(unittest.TestCase):
    def test_explicit_request_cannot_enable_both_kernels(self):
        with self.assertRaisesRegex(ValueError, "select one"):
            register_depth(None, None, None, packed_projection=True, vector_pixels=True)

    def test_unsupported_cpu_refuses_request(self):
        _kernel.cache_clear()
        with patch("x500_depth_search_cache._vector_supported", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "needs Linux x86-64 with AVX2"):
                _kernel(vector_pixels=True)

@unittest.skipUnless(_vector_supported(), "needs Linux x86-64 AVX2")
class VectorPixelTests(unittest.TestCase):
    def test_residuals_match_with_remainders_ties_crop_and_nonfinite_depth(self):
        rng = np.random.default_rng(503)
        depth = rng.uniform(.8, 1.2, 13*9).astype(np.float32)
        depth[[1, 3, 6, 15]] = [np.nan, np.inf, -np.inf, 1]
        x = np.r_[[-.51, .5, 1.5, 2.5, 3.49, 12.5, 12.51], rng.normal(4, 4, 97)]
        y = np.r_[[.5, 1.5, 2.5, -.51, 4.5, 8.5, 8.51], rng.normal(3, 4, 97)]
        z = np.r_[np.ones(7), rng.uniform(.8, 1.25, 97)].astype(np.float32)
        for n in (0, 1, 2, 3, 4, 5, 101, 102, 103, 104):
            for c, s in ((1., 0.), (.9975640502598242, .0697564737441253),
                         (.9975640502598242, -.0697564737441253)):
                for legacy in (0, 1):
                    a = np.full(n+1, -1., dtype=np.float64)
                    b = a.copy()
                    params = (n,x,y,z,depth,13,9,c,s,1.,1.,0.,0.,legacy)
                    _kernel()(*params,a)
                    _kernel(vector_pixels=True)(*params,b)
                    np.testing.assert_array_equal(a.view(np.uint64), b.view(np.uint64))
                    self.assertEqual(b[-1], -1.)

    def test_registration_preserves_all_fields(self):
        v,u = np.mgrid[:480,:640]
        a = (2.7 + .25*(u<280) + .03*((v//7+u//13)%5)).astype(np.float32)
        a[(u+v)%137==0] = np.nan
        b = np.roll(a, 3, axis=1)
        b[(u-v)%117==0] = np.inf
        k = np.array([[350.,0.,319.5],[0.,350.,239.5],[0.,0.,1.]])
        self.assertEqual(register_depth(a,b,k),register_depth(a,b,k,vector_pixels=True))
