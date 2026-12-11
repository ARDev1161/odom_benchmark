import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from x500_depth_cadence import retained_indices, stream_evidence


class TestCadence(unittest.TestCase):
    def test_floor_is_strict_and_starts_with_the_same_observation(self):
        self.assertEqual(retained_indices([100, 440000100, 440000101, 880000101, 880000102]),
                         [0, 2, 4])

    def test_clock_separation_and_frame_accounting(self):
        result = stream_evidence(
            native=[(100, 1500), (200, 1700), (300, 1900), (400, 2100)],
            received={100: 1400, 200: 1800, 400: 2400},
            camera_info={100: 1490, 400: 2450}, selected=[100, 400])
        self.assertEqual(result["native_not_seen_by_ros"], [300])
        self.assertEqual(result["ros_depth_without_exact_info"], [200])
        self.assertEqual(result["ros_minus_native_callback_ns"], [-100, 100, 300])
        self.assertEqual(result["retained_pair_ready_ns"], [1490, 2450])


if __name__ == "__main__":
    unittest.main()
