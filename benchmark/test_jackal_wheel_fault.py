from pathlib import Path
import tempfile
import unittest
from jackal_wheel_fault import overlay


class FaultProbeTest(unittest.TestCase):
    def test_half_open_and_one_field(self):
        h = "stamp_ns,source,model,start_ns,vx,vy,wz"
        lines = [h, "99,wheel,wheel_twist,0,0.2,,0.4",
                 "100,wheel,wheel_twist,0,0.2,,0.4", "150,imu,gyro_z,0,,,0.4",
                 "199,wheel,wheel_twist,0,-0.2,,-0.4",
                 "200,wheel,wheel_twist,0,0.2,,0.4",
                 "200,lidar2d_0_laser,lidar_twist_se2,50,1,2,3"]
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = [Path(tmp) / n for n in ("in.csv", "out.csv")]
            src.write_text("\n".join(lines)+"\n")
            n = overlay(src, dst, 100, 200, "wheel_gain")
            out = dst.read_text().splitlines()
            self.assertEqual(n, 2)
            self.assertEqual([out[i] for i in (0,1,3,5,6)],
                             [lines[i] for i in (0,1,3,5,6)])
            self.assertAlmostEqual(float(out[2].split(",")[4]), .3)
            self.assertAlmostEqual(float(out[4].split(",")[4]), -.3)
            self.assertEqual(out[4].split(",")[6], "-0.4")
            self.assertEqual(overlay(src,dst,100,200,"yaw_control"),2)
            self.assertAlmostEqual(float(dst.read_text().splitlines()[2].split(",")[6]), .7)
            with self.assertRaises(ValueError):
                overlay(src,dst,100,100,"wheel_gain")
