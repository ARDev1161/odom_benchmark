import math
import unittest
import xml.etree.ElementTree as ET

from scenario import command, ground_friction
from score_contact_fk import score, turn_evidence


def pose(t, yaw):
    return {"stamp_ns": t, "xyz": [0., 0., .3],
            "quat_xyzw": [0., 0., math.sin(yaw/2), math.cos(yaw/2)]}


class TurnTest(unittest.TestCase):
    def test_commands_change_turn_sign(self):
        self.assertEqual(command(4., "straight"), (.15, 0.))
        self.assertEqual(command(4., "figure_s"), (.15, .20))
        self.assertEqual(command(7., "figure_s"), (.15, -.20))
        self.assertEqual(command(9., "figure_s"), (0., 0.))

    def test_low_friction_only_changes_named_plane(self):
        w = ET.fromstring("""<world><model name="ground_plane"><link name="link">
          <collision name="collision"><geometry><plane/></geometry></collision></link>
          </model><model name="box"><link><collision name="collision"/></link></model></world>""")
        self.assertIsNone(ground_friction(w, False))
        self.assertEqual(ground_friction(w, True), .05)
        floor = w.find("model[@name='ground_plane']/link/collision")
        self.assertEqual(float(floor.findtext("surface/friction/ode/mu")), .05)
        self.assertEqual(float(floor.findtext("surface/friction/ode/mu2")), .05)
        self.assertIsNone(w.find("model[@name='box']/link/collision/surface"))

    def test_turn_wrap_and_reverse(self):
        self.assertGreater(turn_evidence([pose(0, 3.05), pose(1, -3.05)], 0, 2)["yaw_delta_rad"], .18)
        self.assertLess(turn_evidence([pose(0, -3.05), pose(1, 3.05)], 0, 2)["yaw_delta_rad"], -.18)
        self.assertIsNone(turn_evidence([pose(0, 0.)], 1, 2)["yaw_delta_rad"])

    def test_zero_availability_is_reported_separately_from_reference_count(self):
        truth = [pose(t, t / 1e9) for t in range(0, 100_000_001, 20_000_000)]
        report = score([], truth, 0, (("test", 0., .1),))["test"]
        self.assertEqual(report["reference_ticks"], 4)
        self.assertEqual(report["common_ticks"], 0)
        self.assertTrue(all(v["coverage"] == 0 for v in report["available"].values()))


if __name__ == "__main__":
    unittest.main()
