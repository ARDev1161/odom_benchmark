import math
import unittest
from clearpath_wheel_kinematics import model, twist

NAMES=["fl","fr","rl","rr"]
class KinematicsTests(unittest.TestCase):
    def diff(self, **extra):
        p=dict(left_wheel_names=["fl","rl"],right_wheel_names=["fr","rr"],
               wheel_radius=.1,wheel_separation=.4)
        p.update(extra)
        return model("jackal",p,NAMES)

    def mecanum(self, **extra):
        p={corner+"_wheel_command_joint_name":n for corner,n in zip(
            ("front_left","front_right","rear_left","rear_right"),NAMES)}
        p["kinematics"]=dict(wheels_radius=.1,sum_of_robot_center_projection_on_X_Y_axis=.5)
        p.update(extra)
        return model("ridgeback",p,NAMES)

    def test_differential(self):
        g=self.diff(wheel_separation_multiplier=1.5)
        self.assertEqual(twist(g,dict.fromkeys(NAMES,2.)),(.2,None,0.))
        v=twist(g,dict(zip(NAMES,[-3,3,-3,3])))
        self.assertAlmostEqual(v[2],1.)
        self.assertIsNone(v[1])

    def test_mecanum_axes(self):
        g=self.mecanum()
        for rates,target in [([10]*4,(1,0,0)),([-10,10,10,-10],(0,1,0)),
                             ([-5,5,-5,5],(0,0,1))]:
            for a,b in zip(twist(g,dict(zip(NAMES,rates))),target):
                self.assertAlmostEqual(a,b)

    def test_invalid_geometry(self):
        with self.assertRaises(ValueError):self.diff(wheel_radius=0.)
        with self.assertRaises(ValueError):self.diff(right_wheel_names=["fr","rl"])
        with self.assertRaises(ValueError):self.mecanum(kinematics={"wheels_radius":.1})
        with self.assertRaises(ValueError):self.mecanum(**{"kinematics.base_frame_offset.x":.1})
        with self.assertRaises(ValueError):twist(self.mecanum(),dict.fromkeys(NAMES,math.nan))

if __name__=="__main__":unittest.main()
