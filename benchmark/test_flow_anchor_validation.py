import unittest
from flow_anchor_validation import Imu,correct,produce

def imu(accel=.4):
    return Imu([dict(stamp_ns=str(t),valid="1",epoch="1",coast_w="1",coast_x="0",coast_y="0",coast_z="0",fx=str(accel),fy="0",fz="9.81")
                for t in range(5_000_000,305_000_000,5_000_000)])
def pair(lo,hi,vx,wz=0):
    return dict(start_ns=lo,stamp_ns=hi,reason="ok",vx=vx,vy=0.,wz=wz)
class AnchorTest(unittest.TestCase):
    def test_endpoint_velocity(self):
        a,_=correct(pair(100_000_000,150_000_000,.2),imu())
        self.assertAlmostEqual(a["body"][0],.21)
        self.assertAlmostEqual(a["body"][1],0)
    def test_no_future_sample(self):
        i=imu()
        a,_=correct(pair(100_000_000,153_000_000,.2),i)
        i.v=[v if t<=153_000_000 else (1,0.,(100.,0.)) for t,v in zip(i.t,i.v)]
        b,_=correct(pair(100_000_000,153_000_000,.2),i)
        self.assertEqual(a,b)
    def test_consistency_and_yaw_gate(self):
        f=[pair(50_000_000,100_000_000,.2),pair(150_000_000,200_000_000,.24)]
        a=[dict(kind="rolling",stamp_ns="200000000",vx=".24",vy="0",error_m_s=".1")]
        c,v,d=produce(f,imu(),a)
        self.assertEqual(len(v),1)
        f[-1]["wz"]=1.
        c,v,d=produce(f,imu(),a)
        self.assertEqual(len(c),1);self.assertFalse(v);self.assertEqual(d[0]["reason"],"yaw_disagree")
if __name__=="__main__":unittest.main()
