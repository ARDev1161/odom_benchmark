import unittest
import math
try:
    import cv2
    import numpy as np
except ImportError:
    cv2=None
if cv2 is not None:
    from plane_aware_flow import DOWN,estimate_tracks,estimate,project

def rx(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def ry(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def rz(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def scene(k,r0,r1,h0,h1,d,yaw):
    rng=np.random.default_rng(42)
    ground=np.column_stack((rng.uniform(-.045,.045,(300,2)),np.zeros(300)))
    def pixels(r,h,origin,angle):
        cam=(ground-np.array([*origin,h]))@rz(angle)@r
        image=cam@k.T
        return image[:,:2]/image[:,2,None]
    a,b=pixels(r0,h0,(0,0),0),pixels(r1,h1,d,yaw)
    good=np.all((a>8)&(a<[312,232])&(b>8)&(b<[312,232]),axis=1)
    return a[good],b[good]

@unittest.skipIf(cv2 is None,"OpenCV optional in pure Python bootstrap")
class PlaneFlow(unittest.TestCase):
    def setUp(self):
        self.k=np.array([[200.,0.,159.5],[0.,200.,119.5],[0.,0.,1.]])
    def case(self,r0,r1,h0,h1,noise=0):
        d=np.array([.012,-.006]);yaw=.04;dt=.05
        a,b=scene(self.k,r0,r1,h0,h1,d,yaw)
        if noise:
            b=b+np.random.default_rng(3).normal(0,noise,b.shape)
            b[:12]+=np.array([14.,-12.])
        r,why=estimate_tracks(a,b,dt,self.k,r0,r1,h0,h1)
        self.assertIsNotNone(r,why)
        expected=(rz(-yaw/2)@np.array([*d,0]))[:2]/dt
        self.assertAlmostEqual(r["vx"],expected[0],delta=.004)
        self.assertAlmostEqual(r["vy"],expected[1],delta=.004)
        self.assertAlmostEqual(r["wz"],yaw/dt,delta=.04)
        return a,b,r
    def test_level(self):self.case(DOWN,DOWN,.1,.1)
    def test_height_change(self):
        a,b,_=self.case(DOWN,DOWN,.1,.12)
        self.assertIsNone(estimate_tracks(a,b,.05,self.k,DOWN,DOWN,.1,.1)[0])
    def test_tilt_change(self):
        self.case(ry(.12)@rx(-.08)@DOWN,ry(-.09)@rx(.1)@DOWN,.1,.1)
    def test_combined_noisy_outliers(self):
        self.case(ry(.16)@rx(-.12)@DOWN,ry(-.1)@rx(.08)@DOWN,.11,.09,.15)
    def test_bad_calibration(self):
        with self.assertRaises(ValueError):project([[1,2]],self.k,np.zeros((3,3)),.1)
        with self.assertRaises(ValueError):project([[1,2]],self.k,DOWN,0.)
    def test_degenerate_and_blank(self):
        a=np.tile([150.,120.],(30,1))
        self.assertIsNone(estimate_tracks(a,a,.05,self.k,DOWN,DOWN,.1,.1)[0])
        image=np.zeros((240,320),np.uint8)
        self.assertIsNone(estimate(image,image,.05,self.k,DOWN,DOWN,.1,.1)[0])
    def test_image_translation(self):
        a=np.zeros((240,320),np.uint8)
        for x,y in np.random.default_rng(42).integers([20,20],[300,220],size=(150,2)):
            cv2.rectangle(a,(int(x),int(y)),(int(x+4),int(y+4)),200,-1)
        b=cv2.warpAffine(a,np.float32([[1,0,-3],[0,1,6]]),(320,240))
        r,why=estimate(a,b,.05,self.k,DOWN,DOWN,.1,.1)
        self.assertIsNotNone(r,why)
        self.assertAlmostEqual(r["vx"],.06,delta=.003)
        self.assertAlmostEqual(r["vy"],-.03,delta=.003)

if __name__=="__main__":unittest.main()
