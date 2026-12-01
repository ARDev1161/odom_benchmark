import unittest
try:
    import numpy as np
except ImportError:
    np=None
if np is not None:
    from ahrs_probe import run,rotate,conj
@unittest.skipIf(np is None,"numpy required in dedicated GNSS/AHRS CI")
class RecoveryTests(unittest.TestCase):
    def rows(self,times,accel=(0,0,9.81),gyro=(0,0,0)):
        return [dict(stamp_ns=t,accel=accel,gyro=gyro) for t in times]
    def test_gap_new_epoch(self):
        rows=self.rows(range(10_000_000,510_000_000,10_000_000))+self.rows(range(800_000_000,1_200_000_000,10_000_000))
        out=list(run(rows))
        self.assertTrue(out[49]["valid"])
        self.assertTrue(out[50]["gap"])
        self.assertFalse(out[50]["valid"])
        self.assertEqual(out[-1]["epoch"],2)
        self.assertTrue(out[-1]["valid"])
        self.assertFalse(out[-1]["yaw_absolute"])
        self.assertEqual(sum(r["reinitialized"] for r in out),2)
    def test_no_recovery_in_motion(self):
        rows=self.rows(range(10_000_000,510_000_000,10_000_000))+self.rows(range(800_000_000,1_200_000_000,10_000_000),gyro=(1,0,0))
        out=list(run(rows))
        self.assertFalse(out[-1]["valid"])
        self.assertEqual(out[-1]["epoch"],1)
    def test_tilt_initialization(self):
        out=list(run(self.rows(range(10_000_000,510_000_000,10_000_000),accel=(0,9.81,0))))
        q=np.array(out[-1]["quat_xyzw"])[[3,0,1,2]]
        np.testing.assert_allclose(rotate(conj(q),[0,0,1]),[0,1,0],atol=1e-8)
    def test_planar_gate_rejects_horizontal_acceleration_at_near_gravity_norm(self):
        rows=self.rows(range(10_000_000,510_000_000,10_000_000))
        rows+=self.rows(range(510_000_000,2_510_000_000,10_000_000),accel=(.4,0,9.81))
        ordinary=list(run(rows))
        gated=list(run(rows,planar_gravity_gate=True))
        self.assertTrue(ordinary[-1]["tilt_correction"])
        self.assertFalse(gated[-1]["tilt_correction"])
        self.assertTrue(gated[-1]["valid"])
        q=np.array(gated[-1]["quat_xyzw"])[[3,0,1,2]]
        np.testing.assert_allclose(rotate(conj(q),[0,0,1]),[0,0,1],atol=1e-8)
    def test_planar_gate_keeps_static_tilt_initialization(self):
        out=list(run(self.rows(range(10_000_000,510_000_000,10_000_000),accel=(0,9.81,0)),planar_gravity_gate=True))
        q=np.array(out[-1]["quat_xyzw"])[[3,0,1,2]]
        np.testing.assert_allclose(rotate(conj(q),[0,0,1]),[0,1,0],atol=1e-8)
        self.assertTrue(out[-1]["tilt_correction"])
if __name__=="__main__":unittest.main()
