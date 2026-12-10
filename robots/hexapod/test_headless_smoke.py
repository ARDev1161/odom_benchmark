import unittest

from headless_smoke import assess, angle_error


class SmokeGate(unittest.TestCase):
    def test_standing_walking_turning_and_real_sensor_streams_required(self):
        phases = {
            "stand": (0.0, 0.0, 0.14, 0.0),
            "forward": (0.01, -0.40, 0.14, 0.02),
            "turn": (0.04, -0.43, 0.14, 0.6),
            "stop": (0.04, -0.44, 0.14, 0.61),
        }
        nominal = {"truth": 100, "imu": 100, "joints": 100}
        self.assertEqual(assess(phases, nominal, 0.08), [])
        self.assertTrue(assess(phases, dict(nominal, imu=0), 0.08))
        self.assertTrue(assess(phases, nominal, 0.0))
        self.assertTrue(assess(dict(phases, turn=(0.04, -0.43, 0.14, 0.01)), nominal, 0.08))
        self.assertTrue(assess(dict(phases, stop=(0.04, -0.44, -0.5, 0.61)), nominal, 0.08))
        self.assertTrue(assess(dict(phases, forward=(0.01, 0.40, 0.14, 0.02)), nominal, 0.08))

    def test_forward_projection_uses_model_negative_y_at_nonzero_spawn_yaw(self):
        from math import pi
        phases = {
            "stand": (0.0, 0.0, 0.14, pi / 2),
            "forward": (0.40, 0.0, 0.14, pi / 2),
            "turn": (0.43, 0.03, 0.14, 2.2),
            "stop": (0.44, 0.03, 0.14, 2.2),
        }
        self.assertEqual(assess(phases, {"truth": 100, "imu": 100, "joints": 100}, 0.08), [])

    def test_yaw_wrap(self):
        self.assertAlmostEqual(angle_error(-3.0, 3.0), 0.2831853)


if __name__ == "__main__":
    unittest.main()
