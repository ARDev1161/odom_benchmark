import math
import unittest
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from passive_range import MOUNTS, PROFILES, dot, fixture_xml, geometry, projected_position


class HoldoutGeometry(unittest.TestCase):
    def test_elevated_fixture_ray_and_projection_agree(self):
        name = "holdout_raised"
        self.assertEqual(PROFILES[name][2], 6_000_000)
        xml = '<mujoco><compiler meshdir="."/><worldbody><body name="base_Link"/></worldbody><sensor/></mujoco>'
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "robot.xml"
            path.write_text(xml)
            root = ET.fromstring(fixture_xml(path, name))
        sites = root.findall("worldbody/body/site")
        self.assertEqual(len(sites), 2)
        n, face = geometry(name)
        axis = (math.cos(math.radians(24)), 0., math.sin(math.radians(24)))
        for s in sites:
            for observed, expected in zip(map(float, s.get("zaxis").split()), axis, strict=True):
                self.assertAlmostEqual(observed, expected)
        ranges = [(face - dot(n, mount) - 1.1)/dot(n, axis) for mount in MOUNTS]
        self.assertAlmostEqual(projected_position((1.,0.,0.,0.), ranges, name), 1.1)
        self.assertIsNone(projected_position((1.,0.,0.,0.), [-1., ranges[-1]], name))
