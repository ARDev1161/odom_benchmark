import math
import unittest
from camera_joint_covariance import reference, moments, regularize, calibration, holdout, residuals, WORLDS

def pose(t=0,x=0,y=0,h=0):
    return dict(stamp_ns=t,xyz=[x,y,0],quat_xyzw=[0,0,math.sin(h/2),math.cos(h/2)])

class CameraCovarianceTest(unittest.TestCase):
    def test_turn_at_camera_origin(self):
        r=reference(pose(),pose(h=.2),[.17,0,.09],.1)
        self.assertAlmostEqual(r[0],0)
        self.assertAlmostEqual(r[1],2*.17*math.sin(.1)/.1)
        self.assertAlmostEqual(r[2],2)
    def test_wrap_and_body_frame(self):
        r=reference(pose(h=math.pi-.1),pose(x=-.1,h=-math.pi+.1),[0,0,0],.1)
        self.assertAlmostEqual(r[0],1)
        self.assertAlmostEqual(r[1],0)
        self.assertAlmostEqual(r[2],2)
    def test_covariance_and_bias(self):
        v=[[x,2*x+.1,-x] for x in (-2,-1,0,1,2)]
        m=moments(v)
        self.assertAlmostEqual(m["correlation"][0][1],1)
        self.assertAlmostEqual(m["correlation"][0][2],-1)
        self.assertAlmostEqual(m["bias"][1],.1)
        self.assertLess(calibration(v,regularize(m["covariance"],True))["mean_gaussian_nll"],
                        calibration(v,regularize(m["covariance"],False))["mean_gaussian_nll"])
    def test_holdout_and_degenerate_covariance(self):
        routes={k:[[float(i),0,0] for i in range(30)] for k in WORLDS}
        r=holdout(routes)
        self.assertEqual(set(r),WORLDS)
        self.assertTrue(all(x["train_count"]==90 and x["test_count"]==30 for x in r.values()))
        routes.pop(next(iter(routes)))
        with self.assertRaises(ValueError):holdout(routes)
    def test_reject_overlapping_pairs(self):
        raw=[dict(start_ns=1,stamp_ns=100,reason="texture"),dict(start_ns=99,stamp_ns=200,reason="texture")]
        with self.assertRaisesRegex(ValueError,"overlapping"):
            residuals([],raw,[pose(1),pose(200)],[0,0,0],1)

if __name__=="__main__":unittest.main()
