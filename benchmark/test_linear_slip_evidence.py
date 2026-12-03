import math
import unittest
from linear_slip_evidence import series,bracket,integrate,camera_base,vote,build_evidence,corrected_imu

class LinearSlipTest(unittest.TestCase):
    def test_bracket_and_future_availability(self):
        d=series([(100,(0.,)),(200,(1.,)),(300,(2.,))])
        x=bracket(d,150,250,100)
        self.assertEqual(x,([(150,(.5,)),(200,(1.,)),(250,(1.5,))],300))
        self.assertIsNone(bracket(d,150,250,99))
    def test_epoch_boundary_rejected_before_interpolation(self):
        d=series([(100,(0.,0.,0.,1)),(200,(0.,0.,0.,2)),(300,(0.,0.,0.,2))])
        self.assertIsNone(bracket(d,150,250,100,same_epoch=True))
        self.assertIsNotNone(bracket(d,200,250,100,same_epoch=True))
    def test_turn_lever_arm(self):
        p=dict(start_ns=1,stamp_ns=100000001,vx=.2,vy=2*math.sin(.05)*.17/.1,wz=1.)
        self.assertAlmostEqual(camera_base(p,.17,0)[1],0)
    def test_delta_not_absolute(self):
        self.assertEqual(vote((.2,0),(.01,0),(0.,0)),"wheel_change_disagrees")
        self.assertEqual(vote((.2,0),(0,0),(.1,0)),"ambiguous_or_agree")
        dv,h=integrate([(1,(1.,0.,0.,0)),(100000001,(1.,0.,0.,0))])
        self.assertAlmostEqual(dv[0],.1)
    def test_gravity(self):
        row=dict(valid="1",qw=1,qx=0,qy=0,qz=0,fx=0,fy=0,fz=9.80665,wz=0)
        self.assertEqual(corrected_imu(row,"ahrs"),(0.,0.,0.))
    def test_rejected_camera_pair_not_bridged(self):
        p=[dict(start_ns=100,stamp_ns=200,reason="ok"),dict(start_ns=300,stamp_ns=400,reason="texture")]
        r=build_evidence(None,{},p,(.17,0))
        self.assertEqual(r[0]["status"],"unsupported")

if __name__=="__main__":unittest.main()
