import unittest
from clearpath_raw_inventory import wheel_sample,WheelAudit,timing
class InventoryTests(unittest.TestCase):
    def test_identity_and_order(self):
        names=["rear_right_wheel","front_left_wheel","rear_left_wheel","front_right_wheel","mast"]
        a,z=wheel_sample(names,[0,1,2,3,4],[1,2,3,4,5])
        self.assertEqual(z["front_left_wheel"],(1,2))
        self.assertEqual(a,tuple(sorted(names[:-1])))
        with self.assertRaises(ValueError):wheel_sample(names,[0]*5,[0]*4)
        with self.assertRaises(ValueError):wheel_sample(names[:3],[0]*3,[0]*3)
    def test_wheel_audit(self):
        n=["wheel_a","wheel_b","wheel_c","wheel_d"]
        a=WheelAudit();a.add(10_000_000,n,[0]*4,[2]*4)
        a.add(20_000_000,list(reversed(n)),[.02]*4,[2]*4)
        for v in a.report()["wheels"].values():self.assertAlmostEqual(v["rate_residual_rmse_rad_s"],0)
        a.add(100_000_000,n,[.18]*4,[2]*4)
        self.assertEqual(a.report()["gaps_over_60ms"],1)
    def test_timing(self):
        r=timing([1,11,21,31,71],1,2,{"imu"})
        self.assertEqual(r["median_period_ns"],10)
        self.assertEqual(r["gaps_over_3x_median"],1)
        with self.assertRaises(ValueError):timing([1,11,21,31,41],0,0,{"a","b"})
if __name__=="__main__":unittest.main()
