import math
import tempfile
import unittest
from pathlib import Path
from tb3_four_source_events import geometry,wheel,pose
import xml.etree.ElementTree as ET

SDF="""<sdf><world name="office"><model name="turtlebot3_waffle_pi">
<link name="base_footprint"/><link name="base_link"><sensor name="down_flow" type="camera"><pose>.17 0 .09 0 1.5707963267948966 0</pose><topic>down_flow/image</topic><gz_frame_id>down_flow</gz_frame_id><camera><horizontal_fov>1.2</horizontal_fov><image><width>320</width><height>240</height></image></camera></sensor></link>
<link name="imu_link"><sensor name="tb3_imu" type="imu"/></link>
<joint name="imu_joint" type="fixed"><parent>base_link</parent><child>imu_link</child></joint>
<link name="base_scan"><sensor name="hls_lfcd_lds" type="gpu_lidar"><pose>-.064 0 .121 0 0 0</pose><gz_frame_id>base_scan</gz_frame_id></sensor></link>
<plugin name="diff"><left_joint>wheel_left_joint</left_joint><right_joint>wheel_right_joint</right_joint><wheel_separation>.287</wheel_separation><wheel_radius>.033</wheel_radius></plugin>
</model></world></sdf>"""

class GeometryTest(unittest.TestCase):
    def test_wheel_and_mount(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"world.sdf";p.write_text(SDF)
            g=geometry(p,"office")
            self.assertEqual(g["scan_planar"],[-.064,0.,0.])
            self.assertEqual(g["flow_xyz"],[.17,0.,.09])
            self.assertEqual(wheel(2,2,g["radius_m"],g["track_m"]),(.066,0.))
            self.assertAlmostEqual(wheel(-1,1,g["radius_m"],g["track_m"])[1],.066/.287)
    def test_reject_incompatible_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"world.sdf"
            for text in (SDF.replace(".17 0 .09",".2 0 .09"),SDF.replace("-.064 0 .121 0 0 0","-.064 0 .121 0 .1 0"),SDF.replace("1.2</horizontal","1.3</horizontal")):
                p.write_text(text)
                with self.assertRaises(ValueError):geometry(p,"office")
        with self.assertRaises(ValueError):pose(ET.fromstring('<sensor><pose relative_to="other">0 0 0 0 0 0</pose></sensor>'))

if __name__=="__main__":unittest.main()
