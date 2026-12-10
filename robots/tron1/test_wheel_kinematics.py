import unittest
from wheel_kinematics import add, cross, rolling_contact_point, estimate, UpTracker


class KinematicsTest(unittest.TestCase):
    def test_ground_radius_projection_is_perpendicular_to_axle(self):
        p=rolling_contact_point((0, 0, 0), (0, .6, .8), (0, 0, 1), .127)
        self.assertAlmostEqual(.6*p[1]+.8*p[2], 0.)
        self.assertAlmostEqual(sum(x*x for x in p), .127**2)

    def test_no_slip_sign_and_gyro_term(self):
        p=rolling_contact_point((.10, 0, -.7), (0, 1, 0), (0, 0, 1), .127)
        # Hinge rate +2 rad/s about a +Y axle yields forward travel.
        joint_v=cross((0, 2, 0), (0, 0, -.127))
        v=estimate(p, (0, 1, 0), joint_v)
        self.assertAlmostEqual(v[0], 1.081)
        self.assertAlmostEqual(v[2], .10)

    def test_up_readiness_is_causal_and_propagates_body_pitch(self):
        f=UpTracker(9.81)
        for i in range(125):
            self.assertIsNone(f.feed(i*2_000_000,(0,0,0),(0,0,9.81)))
        self.assertEqual(f.feed(250_000_000,(0,0,0),(0,0,9.81)), (0.,0.,1.))
        v=f.feed(252_000_000,(0,0.5,0),(0,0,0))
        self.assertAlmostEqual(v[0], -.001, places=8)

    def test_gap_and_vertical_axle_invalid(self):
        f=UpTracker(9.81)
        f.feed(0,(0,0,0),(0,0,9.81))
        self.assertIsNone(f.feed(500_000_000,(0,0,0),(0,0,9.81)))
        self.assertIsNone(rolling_contact_point((0,0,0),(0,0,1),(0,0,1),.127))

    def test_world_to_body_is_inverse_heading_rotation(self):
        from math import sqrt
        from score_wheel_kinematics import world_to_body
        result=world_to_body((sqrt(.5),0,0,sqrt(.5)),(0,1,0))
        self.assertAlmostEqual(result[0],1.)
        self.assertAlmostEqual(result[1],0.)
