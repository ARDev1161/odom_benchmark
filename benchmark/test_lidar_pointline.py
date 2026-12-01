"""Synthetic algorithm contract, not simulator performance evidence."""
import unittest
try:
    import numpy as np
    from lidar_pointline import fit
except ImportError:
    np=None
@unittest.skipIf(np is None,"optional numpy/scipy test dependencies")
class ScanTest(unittest.TestCase):
    def raycast(self,x,y,yaw):
        # Non-symmetric closed room with an interior wall segment.
        segments=[((-2.,-1.5),(3.,-1.5)),((3.,-1.5),(3.,2.)),((3.,2.),(-2.,2.)),
                  ((-2.,2.),(-2.,-1.5)),((1.,.3),(1.,1.2)),((1.,1.2),(1.6,1.2))]
        a=np.arange(360)*2*np.pi/360+yaw
        d=np.column_stack((np.cos(a),np.sin(a)));p=np.array([x,y]);r=np.full(len(a),np.inf)
        cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
        for aa,bb in segments:
            aa=np.array(aa);v=np.array(bb)-aa
            den=cross(d,v);valid=abs(den)>1e-10
            t=np.divide(cross(aa-p,v),den,out=np.zeros_like(den),where=valid)
            u=np.divide(cross(aa-p,d),den,out=np.zeros_like(den),where=valid)
            good=valid&(t>0)&(u>=0)&(u<=1)
            r[good]=np.minimum(r[good],t[good])
        return np.where(np.isfinite(r),r,0.)
    def test_transform(self):
        a=self.raycast(0,0,0)
        b=self.raycast(.025,-.012,.045)
        z,reason=fit(a,b,0.,2*np.pi/360,.1)
        self.assertEqual(reason,"ok")
        self.assertLess(abs(z["dx"]-.025),.005)
        self.assertLess(abs(z["dy"]+.012),.005)
        self.assertLess(abs(z["dyaw"]-.045),.005)
    def test_gap_and_missing(self):
        a=self.raycast(0,0,0)
        self.assertIsNone(fit(a,a,0.,2*np.pi/360,.3)[0])
        self.assertIsNone(fit(np.zeros_like(a),a,0.,2*np.pi/360,.1)[0])
    def test_corridor_degenerate(self):
        a=np.arange(360)*2*np.pi/360
        s=np.abs(np.sin(a));r=np.divide(1.,s,out=np.zeros_like(s),where=s>.2)
        self.assertIsNone(fit(r,r,0.,2*np.pi/360,.1)[0])
if __name__=="__main__":unittest.main()
