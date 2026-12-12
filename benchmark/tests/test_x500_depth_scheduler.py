import unittest

from x500_depth_scheduler import fifo


class TestSingleWorker(unittest.TestCase):
    def test_no_busy_wait_and_clear_after_gap(self):
        rows = fifo([100, 300, 800], [240, 90, 50], 200)
        self.assertEqual([(r["wait_ns"], r["finish_ns"], r["response_ns"],
                           r["met_deadline"]) for r in rows],
                         [(0, 340, 240, False), (40, 430, 130, True), (0, 850, 50, True)])

    def test_exact_deadline_and_simultaneous_ready(self):
        rows = fifo([0, 0], [5, 5], 10)
        self.assertEqual([r["response_ns"] for r in rows], [5, 10])
        self.assertTrue(all(r["met_deadline"] for r in rows))

    def test_invalid_stream_rejected(self):
        for args in [([2, 1], [1, 1], 1), ([2], [], 1),
                     ([2], [0], 1), ([2], [1], 0), ([], [], 1)]:
            with self.assertRaises(ValueError):
                fifo(*args)
