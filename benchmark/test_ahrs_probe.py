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
if __name__=="__main__":unittest.main()
