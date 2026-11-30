import unittest
try:
    import cv2
    import numpy as np
except ImportError:
    cv2=None
if cv2 is not None:
    from optical_flow_candidate import estimate

@unittest.skipIf(cv2 is None,"OpenCV optional in pure-Python bootstrap; required in optical-flow CI")
class FlowTests(unittest.TestCase):
    def setUp(self):
        self.a=np.zeros((240,320),np.uint8)
        rng=np.random.default_rng(42)
        for x,y in rng.integers([20,20],[300,220],size=(150,2)):
            cv2.rectangle(self.a,(int(x),int(y)),(int(x+4),int(y+4)),200,-1)
    def test_sign_and_scale(self):
        b=cv2.warpAffine(self.a,np.float32([[1,0,-3],[0,1,6]]),(320,240))
        r,why=estimate(self.a,b,.05,.1,200)
        self.assertIsNotNone(r,why)
        self.assertAlmostEqual(r["vx"],.06,delta=.003)
        self.assertAlmostEqual(r["vy"],-.03,delta=.003)
    def test_low_contrast_large_translation(self):
        a=(self.a.astype(np.float32)*.12+100).astype(np.uint8)
        b=cv2.warpAffine(a,np.float32([[1,0,-22],[0,1,15]]),(320,240),borderMode=cv2.BORDER_REFLECT)
        r,why=estimate(a,b,.05,.1,200)
        self.assertIsNotNone(r,why)
        self.assertAlmostEqual(r["vx"],.15,delta=.015)
        self.assertAlmostEqual(r["vy"],-.22,delta=.015)
    def test_blank(self):
        a=np.zeros_like(self.a)
        self.assertIsNone(estimate(a,a,.05,.1,200)[0])
    def test_rotation(self):
        m=cv2.getRotationMatrix2D((159.5,119.5),-3,1)
        b=cv2.warpAffine(self.a,m,(320,240))
        r,why=estimate(self.a,b,.05,.1,200)
        self.assertIsNotNone(r,why)
        self.assertAlmostEqual(r["wz"],np.deg2rad(3)/.05,delta=.08)
        self.assertAlmostEqual(r["vx"],0,delta=.004)
        self.assertAlmostEqual(r["vy"],0,delta=.004)
if __name__=="__main__":unittest.main()
