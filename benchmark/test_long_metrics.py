import math
import unittest
from long_metrics import long_metrics
def row(t,x,y=0,h=0,valid=True):
    return dict(stamp_ns=t,xyz=[x,y,0.],quat_xyzw=[0.,0.,math.sin(h/2),math.cos(h/2)],valid=valid)
class LongMetricsTests(unittest.TestCase):
    def test_fixed_initial_alignment(self):
        tr=[row(i*100_000_000,10,20+i*.1,math.pi/2) for i in range(21)]
        est=[row(i*100_000_000,i*.1) for i in range(21)]
        r=long_metrics(tr,est);self.assertAlmostEqual(r["ate_rmse_m"],0);self.assertAlmostEqual(r["rpe_by_horizon_s"]["1"]["translation_rmse_m"],0)
    def test_invalid_interval(self):
        tr=[row(i*100_000_000,i*.1) for i in range(21)]
        est=[dict(r,valid=i!=10) for i,r in enumerate(tr)]
        r=long_metrics(tr,est)
        self.assertEqual(r["rpe_by_horizon_s"]["1"]["matched_valid"],0)
    def test_endpoint_common_time(self):
        tr=[row(i*100_000_000,i*.1) for i in range(21)]
        est=tr+[row(2_020_000_000,2.02)]
        r=long_metrics(tr,est);self.assertAlmostEqual(r["endpoint_error_m"],0);self.assertEqual(r["endpoint_tail_gap_ns"],20_000_000)
        est[-2]=dict(est[-2],valid=False)
        self.assertIsNone(long_metrics(tr,est)["endpoint_error_m"])
    def test_no_estimates_valid(self):
        tr=[row(i*100_000_000,i*.1) for i in range(21)]
        r=long_metrics(tr,[dict(r,valid=False) for r in tr])
        self.assertIsNone(r["ate_rmse_m"]);self.assertIsNone(r["endpoint_error_m"])
if __name__=="__main__":unittest.main()
