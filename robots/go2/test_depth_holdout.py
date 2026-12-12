import unittest
import xml.etree.ElementTree as ET

import numpy as np

from scenario import add_holdout_geometry, holdout_command

try:
    from depth_holdout import measured_excitation
    from scipy.spatial.transform import Rotation
except ModuleNotFoundError as e:
    if e.name != "scipy":
        raise
    Rotation = None


class DepthHoldoutTests(unittest.TestCase):
    def test_only_holdout_schedule_has_strafe_and_both_turns(self):
        v = [holdout_command(t) for t in (1, 2.5, 4.0, 5.5, 7.5, 9)]
        self.assertEqual(v[0], (0., 0., 0.))
        self.assertEqual(v[-1], (0., 0., 0.))
        self.assertGreater(v[1][1], 0.)
        self.assertLess(v[3][1], 0.)
        self.assertGreater(v[2][2], 0.)
        self.assertLess(v[4][2], 0.)

    def test_geometry_has_different_orientations_and_no_collisions(self):
        world = ET.Element("world")
        add_holdout_geometry(world)
        poses = [model.findtext("pose").split() for model in world.findall("model")]
        self.assertGreaterEqual(len(set(p[-1] for p in poses)), 3)
        self.assertTrue(all(m.findtext("static") == "true" for m in world.findall("model")))
        self.assertEqual(world.findall(".//collision"), [])

    @unittest.skipIf(Rotation is None, "SciPy not installed")
    def test_forward_drift_while_turned_is_not_body_lateral_motion(self):
        t = np.linspace(0, 2, 101)
        rotation = Rotation.from_rotvec(np.column_stack([0. * t, 0. * t, np.full_like(t, np.pi / 2)]))
        v = np.column_stack([0. * t, t, 0. * t])
        motion = measured_excitation(v, rotation)
        self.assertAlmostEqual(motion["body_lateral_path_m"], 0.)
        self.assertAlmostEqual(motion["world_xy_path_m"], 2.)

    @unittest.skipIf(Rotation is None, "SciPy not installed")
    def test_opposed_lateral_and_turn_motion_do_not_cancel_excitation(self):
        t = np.linspace(0, 2, 101)
        q = Rotation.from_rotvec(np.column_stack([0. * t, 0. * t, .3 * (1. - abs(t - 1.))]))
        p = np.column_stack([0. * t, 1. - abs(t - 1.), 0. * t])
        motion = measured_excitation(p, q)
        self.assertGreater(motion["body_lateral_positive_m"], .9)
        self.assertGreater(motion["body_lateral_negative_m"], .9)
        self.assertGreater(motion["heading_left_deg"], 16.)
        self.assertGreater(motion["heading_right_deg"], 16.)
