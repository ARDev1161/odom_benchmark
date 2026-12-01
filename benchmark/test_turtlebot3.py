import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from turtlebot3 import compose, assert_imu_origin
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
    def test_imu_joint_anchor_is_not_sensor_pose(self):
        model=ET.fromstring("""<model><link name="base_footprint"/>
          <link name="base_link"/><link name="imu_link"><sensor name="tb3_imu" type="imu"/></link>
          <joint name="imu_joint" type="fixed"><parent>base_link</parent><child>imu_link</child>
          <pose>-.032 0 .068 0 0 0</pose></joint></model>""")
        self.assertEqual(assert_imu_origin(model),(0.,0.,0.))
        ET.SubElement(model.find("link[@name='imu_link']"),"pose").text="-.032 0 .068 0 0 0"
        with self.assertRaises(ValueError):assert_imu_origin(model)
    def test_reject_wrong_model(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"model.sdf";p.write_text('<sdf><model name="other"/></sdf>')
            with self.assertRaises(ValueError):compose(NAMES[0],p)
if __name__=="__main__":unittest.main()
