import math
import unittest
from clearpath_replay_events import average_twist
from run_clearpath_replay_matrix import masks,aligned_truth,score

class ReplayTests(unittest.TestCase):
    def test_twist_log(self):
        for h in (0.,1e-9,.1,-.1):
            a=math.sin(h)/h if h else 1.
            b=2*math.sin(h/2)**2/h if h else 0.
            vx,vy,dt=.3,-.2,.104
            d=(dt*(a*vx-b*vy),dt*(b*vx+a*vy),h)
            for v,ref in zip(average_twist(*d,dt),(vx,vy,h/dt)):self.assertAlmostEqual(v,ref)
        with self.assertRaises(ValueError):average_twist(0,0,0,.3)
    def test_all_subsets(self):
        for n in (3,4):
            ids=["wheel","imu","lidar0","lidar1"][:n]
            m=masks(ids)
            self.assertEqual(len(m),2**n)
            self.assertEqual(len(set(m)),2**n)
            self.assertIn((),m)
            self.assertIn(tuple(sorted(ids)),m)
    def test_initial_gauge(self):
        q=[0,0,math.sqrt(.5),math.sqrt(.5)]
        truth=[dict(stamp_ns=10,xyz=[1,2,0],quat_xyzw=q),
               dict(stamp_ns=20,xyz=[1,3,0],quat_xyzw=q)]
        r=aligned_truth(truth,10)
        self.assertEqual(r[0]["xyz"],[0,0,0])
        for a,b in zip(r[1]["xyz"],[1,0,0]):self.assertAlmostEqual(a,b)
        self.assertEqual(aligned_truth(truth,0),truth)
    def test_initial_truth_unavailable(self):
        truth=[dict(stamp_ns=t,xyz=[0,0,0],quat_xyzw=[0,0,0,1]) for t in (100,200,300)]
        est=[dict(stamp_ns=t,valid=True,xyz=[0,0,0],quat_xyzw=[0,0,0,1]) for t in (50,100,200,300)]
        r=score(truth,est,50)
        self.assertIsNone(r["ate_rmse_m"])
        self.assertEqual(r["valid_fraction"],1.)
        self.assertEqual(r["absolute_gauge_status"],"initial_truth_unavailable")
if __name__=="__main__":unittest.main()
