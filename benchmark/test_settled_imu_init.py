import unittest
try:
    import numpy as np
except ImportError:
    np=None
if np is not None:
    from ahrs_probe import run,rotate,conj
@unittest.skipIf(np is None,"numpy required in dedicated IMU CI")
class SettledInitTests(unittest.TestCase):
    def test_reject_settling_and_recover(self):
        rows=[]
        for t in range(10_000_000,2_010_000_000,10_000_000):
            a=(.08 if t<300_000_000 else 0.,0.,9.81)
            if t<300_000_000 and t%40_000_000==0:a=(.18,0.,9.81)
            rows.append(dict(stamp_ns=t,accel=a,gyro=(0,0,0)))
        legacy=list(run(rows,planar_gravity_gate=True))
        stable=list(run(rows,planar_gravity_gate=True,settled_initialization=True))
        self.assertTrue(legacy[25]["valid"])
        self.assertFalse(stable[50]["valid"])
        self.assertTrue(stable[-1]["valid"])
        q=np.array(stable[-1]["quat_xyzw"])[[3,0,1,2]]
        np.testing.assert_allclose(rotate(conj(q),[0,0,1]),[0,0,1],atol=.001)
    def test_gap_clears_quiet_history(self):
        times=list(range(10_000_000,710_000_000,10_000_000))+list(range(900_000_000,1_300_000_000,10_000_000))
        out=list(run([dict(stamp_ns=t,accel=(0,0,9.81),gyro=(0,0,0)) for t in times],settled_initialization=True))
        self.assertFalse(any(r["valid"] for r in out))
if __name__=="__main__":unittest.main()
