import unittest
from replay_joint_camera import derive, camera_pairs, covariance, AXES, WORLDS

class JointCameraTest(unittest.TestCase):
    def setUp(self):
        self.a=1_000_000_000;self.t=self.a+50_000_000
        self.d=dict(start_ns=self.a,stamp_ns=self.t,reason="ok",vx=.1,vy=.2,wz=.3)
        self.e=dict(stamp_ns=str(self.t),source="flow",model="floor_flow_xy",start_ns=str(self.a),vx=".1",vy=".2",wz="")
    def test_single_event_and_yaw_fault(self):
        p=camera_pairs([self.d],self.a)
        x,n=derive([self.e],p,True,"camera_yaw_bias",self.a,self.t+1)
        self.assertEqual(len(x),1);self.assertEqual(n,1)
        self.assertEqual(x[0]["model"],"camera_twist_se2")
        self.assertAlmostEqual(float(x[0]["wz"]),.55)
        x,n=derive([self.e],p,False,"camera_yaw_bias",self.a,self.t+1)
        self.assertEqual(x,[self.e]);self.assertEqual(n,0)
    def test_identity(self):
        p=camera_pairs([self.d],self.a)
        with self.assertRaises(ValueError):derive([dict(self.e,vx=".11")],p,True,"nominal",self.a,self.t+1)
        with self.assertRaises(ValueError):derive([],p,True,"nominal",self.a,self.t+1)
    def test_covariance(self):
        c=[[1.,0.,0.],[0.,2.,0.],[0.,0.,3.]]
        models={k:dict(covariance=c) for k in ("pilot_diagonal","learned_diagonal","learned_full")}
        r=dict(axes=AXES,scope="leave_one_route_out_same_seed_same_camera_not_independent_platform",held_out={k:dict(models=models) for k in WORLDS})
        self.assertEqual(covariance(r,"office")["joint_full"],[1,0,0,0,2,0,0,0,3])
        models["learned_full"]=dict(covariance=[[1,2,0],[2,2,0],[0,0,3]])
        with self.assertRaises(ValueError):covariance(r,"office")
if __name__=="__main__":unittest.main()
