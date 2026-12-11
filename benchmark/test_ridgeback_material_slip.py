import math
import unittest

from ridgeback_material_slip import SIDE, project, audit


class MaterialSlipTest(unittest.TestCase):
    def test_ideal_strafe_is_not_driven_axis_slip(self):
        for wheel, side in SIDE.items():
            for sign in (-1, 1):
                with self.subTest(wheel=wheel, sign=sign):
                    # r=(0,0,-R), so w_y=side*v_y/R cancels drive projection.
                    driven, free = project((0, sign*.15, 0), (0, side*sign*2, 0),
                                           (0, 0, .075), (0, 0, 0), (0, 0, 1), (1, side, 0))
                    self.assertAlmostEqual(driven, 0)
                    self.assertAlmostEqual(abs(free), .15*math.sqrt(2))

    def test_wrong_roller_handedness_creates_signed_residual(self):
        d, n = project((0, .15, 0), (0, 2, 0), (0, 0, .075),
                       (0, 0, 0), (0, 0, -2), (1, -1, 0))
        self.assertAlmostEqual(d, -.15*math.sqrt(2))
        self.assertAlmostEqual(n, 0)

    def test_projection_tracks_rotated_chassis(self):
        d, n = project((-.15, 0, 0), (-2, 0, 0), (0, 0, .075),
                       (0, 0, 0), (0, 0, 1), (-1, 1, 0))
        self.assertAlmostEqual(d, 0)
        self.assertAlmostEqual(abs(n), .15*math.sqrt(2))

    def test_missing_manifold_normal_and_wall_are_not_floor_samples(self):
        for normal in [(), (1, 0, 0), (0, 0, math.nan)]:
            with self.subTest(normal=normal):
                with self.assertRaises(ValueError):
                    project((1, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), normal, (1, 1, 0))

    def test_native_converter_may_emit_a_gz_attribute_without_xml_namespace(self):
        urdf, sdf = [], []
        for w, side in SIDE.items():
            link = w+"_wheel_link"
            ode = f'<ode><mu>1</mu><mu2>0</mu2><fdir1 gz:expressed_in="base_link">1 {side} 0</fdir1></ode>'
            urdf.append(f"<gazebo reference='{link}'><collision><surface><friction>{ode}</friction></surface></collision></gazebo>")
            sdf.append(f"<link name='{link}'><collision name='{link}_collision'><geometry><cylinder/></geometry><surface><friction>{ode}</friction></surface></collision></link>")
        report = audit('<robot xmlns:gz="http://gazebosim.org/schema">'+"".join(urdf)+'</robot>',
                       "<?xml version='1.0'?><sdf><model><link name='base_link'/>"+"".join(sdf)+'</model></sdf>')
        self.assertIn('expressed_in="base_link"', report["rear_right"]["native_ode_xml"])
