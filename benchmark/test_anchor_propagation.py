import unittest
from diagnose_anchor_propagation import camera_height,error_attribution
class AttributionTest(unittest.TestCase):
    def test_height(self):
        self.assertAlmostEqual(camera_height(dict(xyz=[0,0,.01],quat_xyzw=[0,0,0,1])),.098)
    def test_initial_velocity_error(self):
        rows=[dict(stamp_ns=t,xyz=[t*1e-9*.2,0,0],quat_xyzw=[0,0,0,1]) for t in range(0,1_100_000_000,10_000_000)]
        p=dict(valid=True,anchor_ns=50_000_000,stamp_ns=550_000_000,kind="rolling",anchor_vx=.3,anchor_vy=0.,dx_m=.15,dy_m=0.,dyaw_rad=0.,vx=.3,vy=0.)
        r=error_attribution(p,rows,[r["stamp_ns"] for r in rows])
        self.assertAlmostEqual(r["initial_displacement_error_m"],.05)
        self.assertAlmostEqual(r["propagation_residual_m"],0.)
        self.assertAlmostEqual(r["velocity_propagation_residual_m_s"],0.)
if __name__=="__main__":unittest.main()
