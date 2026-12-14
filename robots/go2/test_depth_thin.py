import numpy as np
import unittest
from depth_thin import sparse, indices

class ThinTest(unittest.TestCase):
    def test_partition_preserves_point_normal_pairs(self):
        p=np.arange(21).reshape(7,3)
        n=-p
        for phase in (0,1):
            a,b=sparse((p,n),phase)
            np.testing.assert_array_equal(a,p[phase::2])
            np.testing.assert_array_equal(b,-a)
        with self.assertRaises(ValueError): sparse((p,n),2)
    def test_mask_comparison_does_not_count_equal_loss_gain_as_neutral(self):
        self.assertEqual(indices([1,0,1,0],[0,1,1,0]),{'shared':[2],'lost':[0],'gained':[1]})
