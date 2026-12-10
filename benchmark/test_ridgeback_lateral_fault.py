import unittest
from ridgeback_lateral_fault import inject, anchor_clock
class Lateral(unittest.TestCase):
    def test_changes_only_vy_of_wheel_in_half_open_window(self):
        original='stamp_ns,source,model,start_ns,vx,vy,wz\n100,wheel,wheel_planar_twist,0,1,0.1,0\n120,imu,gyro_z,0,,,0\n150,wheel,wheel_planar_twist,0,1,0.1,0\n'
        edited,counts=inject(original,[(100,150,0.2)])
        a,b=original.splitlines(),edited.splitlines()
        self.assertEqual(counts,[1])
        self.assertEqual(a[:1]+a[2:],b[:1]+b[2:])
        self.assertEqual(b[1].split(',')[:5],a[1].split(',')[:5])
        self.assertAlmostEqual(float(b[1].split(',')[5]),.3)
        self.assertEqual(b[1].split(',')[6],a[1].split(',')[6])
    def test_missing_or_overlapping_fault_fails(self):
        source='stamp_ns,source,model,start_ns,vx,vy,wz\n100,wheel,wheel_planar_twist,0,1,0,0\n'
        for windows in [[(120,130,.2)],[(90,110,.2),(100,120,.2)]]:
            with self.assertRaises(ValueError): inject(source,windows)

    def test_legacy_capture_anchor_is_explicit(self):
        self.assertEqual(anchor_clock({}, {}, [{"stamp_ns":3}]), (3,"first_reference_sample"))
        self.assertEqual(anchor_clock({}, {"motion_start_ns":5}, [{"stamp_ns":3}]), (5,"capture_motion_start"))
        with self.assertRaises(ValueError):
            anchor_clock({"evaluation_window_start_ns":8}, {"motion_start_ns":5}, [{"stamp_ns":3}])
