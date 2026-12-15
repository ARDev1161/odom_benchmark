import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET
from jackal_longitudinal_course import approach, install, DURATION, RAMP_START

class JackalCourseTest(unittest.TestCase):
    def test_command_cycle_is_uniform_and_stops(self):
        expected={0:0,1.5:0,2:.20,2.5:.4,5:.4,6.8:.4,7.2:.2,7.6:0,8.5:0,9:.15,9.5:.3,10.5:.3,11:.0,12:.0}
        for t,v in expected.items():
            self.assertAlmostEqual(approach(t),v,delta=1e-9,msg=t)
        travel=sum(approach(i*.01)*.01 for i in range(int(DURATION/.01)))
        self.assertGreater(travel,RAMP_START+1.)
        self.assertLess(travel,4.0)

    def test_matched_geometry_and_flush_ramp_start(self):
        from worlds import build
        with TemporaryDirectory() as d:
            p=Path(d)/'world.sdf'
            original=build('calibration_arena')
            p.write_text(original);install(p,'flat')
            self.assertEqual(p.read_text(),original)
            install(p,'incline')
            w=ET.parse(p).getroot().find('world')
            model=w.find("model[@name='longitudinal_ramp']")
            pose=list(map(float,model.findtext('pose').split()))
            length,_,height=map(float,model.findtext('link/collision/geometry/box/size').split())
            theta=-pose[4]
            self.assertAlmostEqual(theta,math.radians(6))
            self.assertAlmostEqual(pose[0]-length/2*math.cos(theta)-height/2*math.sin(theta),RAMP_START,places=8)
            self.assertAlmostEqual(pose[2]-length/2*math.sin(theta)+height/2*math.cos(theta),0.,places=8)
            w.remove(model);ET.indent(w,level=1)
            old=ET.fromstring(original).find('world');ET.indent(old,level=1)
            self.assertEqual(ET.tostring(w),ET.tostring(old))
            with self.assertRaises(ValueError):
                install(p,'unexpected')
