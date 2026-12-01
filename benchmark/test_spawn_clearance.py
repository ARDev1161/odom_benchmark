import unittest
import xml.etree.ElementTree as ET
from spawn_clearance import apply

class SpawnTests(unittest.TestCase):
    def fixture(self):
        root=ET.fromstring("""<sdf><world><model name="floor"><pose>0 0 -.1 0 0 0</pose><link><collision><geometry><box><size>24 24 .2</size></box></geometry></collision></link></model>
        <model name="turtlebot3_waffle_pi"><pose>0 0 0 0 0 0</pose><link name="base_link"/></model></world></sdf>""")
        model=root.find(".//model[@name='turtlebot3_waffle_pi']")
        for side in ("left","right"):
            model.append(ET.fromstring(f"""<link name="wheel_{side}_link"><collision><pose>0 0 .023 -1.5707963267948966 0 0</pose><geometry><cylinder><radius>.033</radius><length>.018</length></cylinder></geometry></collision></link>"""))
            model.append(ET.fromstring(f"""<link name="caster_back_{side}_link"><pose>-.177 0 -.004 0 0 0</pose><collision><geometry><sphere><radius>.005</radius></sphere></geometry></collision></link>"""))
        return root
    def test_geometry_only(self):
        r=apply(self.fixture(),"lifted")
        self.assertAlmostEqual(r["initial_penetration_m"],.01)
        self.assertAlmostEqual(r["spawn_after_m"],.011)
        self.assertFalse(r["truth_input"])
    def test_original_control_unchanged(self):
        root=self.fixture();before=ET.tostring(root)
        r=apply(root,"original")
        self.assertEqual(ET.tostring(root),before)
        self.assertEqual(r["spawn_after_m"],0.)
if __name__=="__main__":unittest.main()
