import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from turtlebot3 import compose
from worlds import NAMES
class CompositionTests(unittest.TestCase):
    def test_preserve_model_and_truth_isolated(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"model.sdf"
            p.write_text('<sdf version="1.8"><model name="turtlebot3_waffle_pi"><link name="base_link"/><plugin name="drive" filename="drive"/></model></sdf>')
            for name in NAMES:
                root=ET.fromstring(compose(name,p))
                robot=root.find(".//model[@name='turtlebot3_waffle_pi']")
                self.assertIsNotNone(robot.find("link[@name='base_link']"))
                self.assertIsNotNone(robot.find("plugin[@name='drive']"))
                self.assertEqual(robot.find("plugin[@name='gz::sim::systems::PosePublisher']/publish_model_pose").text,"true")
    def test_reject_wrong_model(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"model.sdf";p.write_text('<sdf><model name="other"/></sdf>')
            with self.assertRaises(ValueError):compose(NAMES[0],p)
if __name__=="__main__":unittest.main()
