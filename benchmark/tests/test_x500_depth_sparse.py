import unittest

import numpy as np

from x500_depth_search_cache import register_depth


class SparseDepthTests(unittest.TestCase):
    def setUp(self):
        self.k = np.array([[432.496, 0., 319.5], [0., 432.496, 239.5], [0., 0., 1.]])
        self.wall = np.full((480, 640), 3., dtype=np.float32)

    def test_default_dense_unchanged_with_explicit_stride(self):
        self.assertEqual(register_depth(self.wall,self.wall,self.k,refine=False),
                         register_depth(self.wall,self.wall,self.k,refine=False,sample_stride=4))

    def test_sparse_does_not_accept_flat_wall_lateral(self):
        for stride in (8, 16):
            r = register_depth(self.wall,self.wall,self.k,refine=True,sample_stride=stride)
            self.assertFalse(r["lateral_confident"])
            self.assertLess(r["source_depth_samples"], 4000)

    def test_spatial_alias_that_removes_sparse_support_falls_back(self):
        source = self.wall.copy()
        source[40:440:8,95:545:8] = np.nan
        dense = register_depth(source,self.wall,self.k,refine=False)
        self.assertEqual(register_depth(source,self.wall,self.k,refine=False,sample_stride=8),
                         dense)

    def test_invalid_stride_explicitly_rejected(self):
        for stride in (0,3,6,8.0,64):
            with self.assertRaises(ValueError):
                register_depth(self.wall,self.wall,self.k,refine=False,sample_stride=stride)
