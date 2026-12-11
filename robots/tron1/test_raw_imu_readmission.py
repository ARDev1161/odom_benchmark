import unittest

from raw_imu_readmission import DT_NS, nominal_threshold, vector_deltas


def timeline(n):
    return [{"stamp_ns": i * DT_NS, "q": [], "dq": [],
             "accel": [i, 0., 0.], "gyro": [0., 2 * i, 0.]} for i in range(n)]


class TestRawIMUReadmission(unittest.TestCase):
    def test_endpoint_delta_and_causal_prefix(self):
        self.assertEqual(vector_deltas(timeline(11)), [None] * 10 + [(10., 20.)])
        self.assertEqual(vector_deltas(timeline(20))[:11], vector_deltas(timeline(11)))

    def test_broken_clock_and_unmeasured_fields_rejected(self):
        data = timeline(11)
        data[-1]["stamp_ns"] += DT_NS
        with self.assertRaises(ValueError):
            vector_deltas(data)
        data = timeline(11)
        data[-1]["pose"] = [0., 0., 0.]
        with self.assertRaises(ValueError):
            vector_deltas(data)

    def test_nearest_rank_threshold_is_not_interpolated(self):
        self.assertEqual(nominal_threshold(range(1000)), 994)
