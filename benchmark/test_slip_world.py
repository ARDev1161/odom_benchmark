import unittest
import xml.etree.ElementTree as ET
from slip_world import configure, ANGULAR_ACCEL_LIMIT_RAD_S2

class SlipWorldTests(unittest.TestCase):
    def fixture(self):
        return ET.fromstring("""<sdf><world><model name="floor"><link><collision/></link></model>
        <model name="turtlebot3_waffle_pi"><link name="base_footprint"/>
        <link name="base_link"/><link name="imu_link"><sensor name="tb3_imu" type="imu"/></link>
        <joint name="imu_joint" type="fixed"><parent>base_link</parent><child>imu_link</child></joint>
        <link name="wheel_left_link"><collision/></link><link name="wheel_right_link"><collision/></link>
        <plugin name="gz::sim::systems::DiffDrive"><max_linear_acceleration>1.0</max_linear_acceleration></plugin>
        </model></world></sdf>""")
    def test_symmetric_limit_all_treatments(self):
        for profile in ("dry","low","asymmetric"):
            root=self.fixture()
            meta=configure(root,profile)
            drive=root.find(".//plugin")
            self.assertEqual(float(drive.findtext("max_angular_acceleration")),ANGULAR_ACCEL_LIMIT_RAD_S2)
            self.assertEqual(float(drive.findtext("min_angular_acceleration")),-ANGULAR_ACCEL_LIMIT_RAD_S2)
            self.assertEqual(drive.findtext("max_linear_acceleration"),"1.0")
            self.assertEqual(meta["angular_accel_limit_rad_s2"],2.)
    def test_original_control_unmodified(self):
        root=self.fixture()
        meta=configure(root,"dry",legacy_unlimited=True)
        self.assertIsNone(root.find(".//plugin/max_angular_acceleration"))
        self.assertIsNone(meta["angular_accel_limit_rad_s2"])

if __name__=="__main__":unittest.main()
