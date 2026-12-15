import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET
from jackal_longitudinal_course import approach, install, DURATION, RAMP_START

class JackalCourseTest(unittest.TestCase):
    def test_command_cycle_is_uniform_and_stops(self):
        expected={0:0,1.5:0,2:.20,2.5:.4,5:.4,6.8:.4,7.2:.2,7.6:0,9.5:0,12:0,12.5:.15,13:.3,14:.3,14.6:.0,16:.0}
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

    def test_downhill_is_flush_and_starts_on_level_deck(self):
        from worlds import build
        from jackal_longitudinal_course import spawn_z
        with TemporaryDirectory() as d:
            p=Path(d)/"world.sdf"
            p.write_text(build("calibration_arena"))
            install(p,"downhill")
            w=ET.parse(p).getroot().find("world")
            ramp=w.find("model[@name='longitudinal_ramp']")
            x,_,z,_,theta,_=map(float,ramp.findtext("pose").split())
            length,_,height=map(float,ramp.findtext("link/collision/geometry/box/size").split())
            self.assertAlmostEqual(theta,math.radians(6))
            left=x-length/2*math.cos(theta)+height/2*math.sin(theta)
            high=z+length/2*math.sin(theta)+height/2*math.cos(theta)
            low=z-length/2*math.sin(theta)+height/2*math.cos(theta)
            self.assertAlmostEqual(left,RAMP_START)
            self.assertAlmostEqual(low,0.)
            deck=w.find("model[@name='descent_deck']")
            dx,_,dz,*_=map(float,deck.findtext("pose").split())
            dl,_,dh=map(float,deck.findtext("link/collision/geometry/box/size").split())
            self.assertAlmostEqual(dx+dl/2,left)
            self.assertLess(dx-dl/2,0.)
            self.assertAlmostEqual(dz+dh/2,high)
            self.assertAlmostEqual(spawn_z("downhill"),high+.15)
            self.assertEqual(spawn_z("flat"),.15)

    def test_acceptance_checks_direction_not_magnitude_alone(self):
        from audit_jackal_course_capture import accepts_pitch
        self.assertTrue(accepts_pitch("downhill",0.,6.))
        self.assertFalse(accepts_pitch("downhill",0.,-6.))
        self.assertTrue(accepts_pitch("incline",0.,-6.))
        self.assertFalse(accepts_pitch("downhill",5.,6.))
        self.assertTrue(accepts_pitch("flat",0.,.1))
