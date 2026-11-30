import unittest
from rf2o_metrics import evaluate_pairs,delta
def pose(t,x,y=0,q=None):return {"stamp_ns":t,"xyz":[x,y,0],"quat_xyzw":q or [0,0,0,1]}
class PairTests(unittest.TestCase):
    def test_reject_and_coverage(self):
        truth=[pose(10,0),pose(20,1),pose(30,1),pose(40,2)]
        rows=[dict(start_ns=10,end_ns=20,status="ok",dx=1,dy=0,dyaw=0),dict(start_ns=30,end_ns=40,status="rejected")]
        m=evaluate_pairs(truth,rows);self.assertEqual(m["accepted_fraction"],.5);self.assertEqual(m["pair_rmse_xy_m_yaw_rad"],[0,0,0]);self.assertFalse(m["fusion_admitted"])
    def test_overlap(self):
        row=dict(start_ns=10,end_ns=20,status="rejected")
        with self.assertRaises(ValueError):evaluate_pairs([pose(10,0),pose(20,1)],[row,row])
    def test_lever_arm(self):
        import math
        d=delta(pose(10,0),pose(20,0,q=[0,0,2**-.5,2**-.5]))
        self.assertAlmostEqual(d[0],.064);self.assertAlmostEqual(d[1],-.064);self.assertAlmostEqual(d[2],math.pi/2)
if __name__=="__main__":unittest.main()
