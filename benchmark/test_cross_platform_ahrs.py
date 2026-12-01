import unittest
try:
    import numpy as np
except ImportError:
    np=None
if np is not None:
    from cross_platform_ahrs import compare
@unittest.skipIf(np is None,"numpy required")
class CrossPlatformTests(unittest.TestCase):
    def test_unknown_mount_no_absolute_tilt_claim(self):
        raw=[dict(stamp_ns=t,gyro=[0,0,0],accel=[0,0,9.81]) for t in range(10_000_000,2_100_000_000,10_000_000)]
        truth=[dict(stamp_ns=r["stamp_ns"],xyz=[0,0,0],quat_xyzw=[0,0,0,1]) for r in raw]
        # Synthetic observer for the evaluator contract only; real candidate
        # behavior is exercised separately on the immutable bags.
        def observer(rows,settled_initialization=False,planar_gravity_gate=False):
            start=800_000_000 if settled_initialization else 200_000_000
            for row in rows:
                valid=row["stamp_ns"]>=start
                yield dict(stamp_ns=row["stamp_ns"],valid=valid,epoch=int(valid),
                           reinitialized=row["stamp_ns"]==start,gap=False,
                           tilt_correction=False,quat_xyzw=[0,0,0,1])
        r=compare(raw,truth,False,observer)
        self.assertTrue(r["all_common"]>0)
        self.assertIsNone(r["policies"]["settled"]["tilt_rmse_deg"])
        self.assertAlmostEqual(r["paired"]["settled"]["candidate"]["relative_rotation_angle_rmse_deg"],0)
        self.assertTrue(r["policies"]["settled"]["first_valid_ns"]>r["policies"]["legacy"]["first_valid_ns"])
if __name__=="__main__":unittest.main()
