import unittest
from contact_capture import align, floor_points, patch_xacro

class ContactTests(unittest.TestCase):
    def test_ground_only_and_both_pair_orders(self):
        foot = "Hexapod_Robot::leg_l1_foot::leg_l1_foot_collision_collision"
        ground = "ground_plane::link::collision"
        fake = "Hexapod_Robot::leg_l2_foot::leg_l2_foot_collision_collision"
        self.assertEqual(floor_points("leg_l1", [(foot, ground, 2), (ground, foot, 1),
                         (foot, fake, 9), (ground, fake, 9), (foot, ground, 0)]), 3)

    def test_only_preceding_samples_within_bound(self):
        joined = align([{"stamp_ns": 100000000}, {"stamp_ns": 200000000}],
                       [99000000, 200000001], [100000000, 200000000])
        self.assertEqual([(x["imu_age_ns"], x["joints_age_ns"]) for x in joined],
                         [(1000000, 0), (None, 0)])

    def test_topic_added_to_contact_not_only_sensor(self):
        x = "<sensor><contact><collision>x</collision></contact>\n<topic>contact/${leg}</topic></sensor>"
        new = patch_xacro(x)
        self.assertIn("<topic>/contact/${leg}</topic></contact>", new)
        self.assertIn("<collision>x</collision>", new)
        with self.assertRaises(ValueError):
            patch_xacro(new)

if __name__ == "__main__":
    unittest.main()
