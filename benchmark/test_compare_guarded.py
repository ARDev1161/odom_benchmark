import unittest
from compare_guarded import paired_metrics

def row(i,x,valid=True):
    return dict(stamp_ns=1000000000+i*100000000,xyz=[x,0.,0.],
                quat_xyzw=[0.,0.,0.,1.],valid=valid)

class GuardedPairTest(unittest.TestCase):
    def test_fault_mask_not_all_mode_intersection(self):
        truth=[row(i,float(i)) for i in range(21)]
        a=[row(i,float(i)+1) for i in range(21)]
        b=[row(i,float(i)+2,i!=5) for i in range(21)]
        r=paired_metrics(truth,a,b,1400000000,1700000000)
        self.assertEqual(r["fault"]["eligible"],3)
        self.assertEqual(r["fault"]["common_ticks"],2)
        self.assertAlmostEqual(r["fault"]["candidate"]["ate_rmse_m"],1.)
        self.assertAlmostEqual(r["fault"]["baseline"]["ate_rmse_m"],2.)

    def test_empty_common_is_not_zero_error(self):
        truth=[row(i,float(i)) for i in range(21)]
        a=[row(i,float(i),False) for i in range(21)]
        b=[row(i,float(i)) for i in range(21)]
        r=paired_metrics(truth,a,b,1400000000,1700000000)
        self.assertEqual(r["fault"]["common_ticks"],0)
        self.assertIsNone(r["fault"]["candidate"]["ate_rmse_m"])
        self.assertIsNone(r["fault"]["baseline"]["ate_rmse_m"])

if __name__=="__main__":
    unittest.main()
