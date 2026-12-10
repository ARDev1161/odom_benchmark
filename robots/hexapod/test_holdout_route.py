"""Independent route gates reject commands that failed to move the model."""
import math
import unittest

from headless_smoke import assess


class HoldoutRouteTest(unittest.TestCase):
    def setUp(self):
        # Spawn yaw +pi/2: body +Y (reverse) points along world -X.
        self.poses = {
            "stand": (0., 0., .14, math.pi / 2),
            "reverse": (-.35, .01, .14, math.pi / 2),
            "clockwise_arc": (-.10, .10, .14, .47),
            "stop": (-.10, .10, .14, .46),
        }
        self.counts = dict(truth=100, imu=100, joints=100)

    def test_accepts_realized_reverse_and_clockwise_moving_arc(self):
        self.assertEqual(assess(self.poses, self.counts, .08, "holdout"), [])

    def test_rejects_forward_motion_labeled_reverse(self):
        poses = dict(self.poses, reverse=(.35, .01, .14, math.pi / 2))
        self.assertIn("insufficient reverse displacement", assess(poses, self.counts, .08, "holdout"))

    def test_rejects_pure_rotation_labeled_moving_arc(self):
        poses = dict(self.poses, clockwise_arc=(-.35, .01, .14, .47))
        self.assertIn("insufficient arc translation", assess(poses, self.counts, .08, "holdout"))

    def test_rejects_wrong_turn_direction(self):
        poses = dict(self.poses, clockwise_arc=(-.1, .10, .14, 2.47))
        self.assertIn("insufficient clockwise yaw", assess(poses, self.counts, .08, "holdout"))
