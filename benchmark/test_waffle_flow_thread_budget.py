import unittest

import cv2
import numpy as np

from waffle_flow_thread_budget import compare, disjoint, measure_fit, selected


class BudgetAudit(unittest.TestCase):
    def test_rejects_time_disorder_even_on_skipped_frame(self):
        with self.assertRaisesRegex(ValueError, "order"):
            list(disjoint([(1, None), (2, None), (2, None)]))

    def test_locked_pair_cadence_includes_failed_and_unusable_images(self):
        pairs = list(selected(disjoint((i, i) for i in range(1, 40))))
        self.assertEqual(pairs, [(1, 2, 1, 2), (17, 18, 17, 18), (33, 34, 33, 34)])

    def test_balanced_identical_tape_and_repeat_comparison(self):
        old = []
        def evaluate(pair, threads):
            old.append((pair[0], threads))
            return {"reason": "tracking" if pair[0] == 3 else "ok"}, 10, 5
        frames = np.zeros((8, 8), np.uint8)
        tape = [(i, i+1, frames, frames) for i in (1, 3, 5)]
        timing, rows = compare(tape, evaluate, block_size=2)
        self.assertEqual([threads for start, threads in old if start == 1], [2, 1, 1, 2])
        self.assertEqual([threads for start, threads in old if start == 5], [1, 2, 2, 1])
        self.assertEqual(len(timing[1][0]), 3)
        self.assertEqual(rows[1][0], rows[2][1])
        self.assertEqual(rows[1][0][1], {"reason": "tracking"})

    def test_actual_fit_matches_across_threads_on_authored_image(self):
        generator = np.random.default_rng(11)
        a = generator.integers(0, 256, size=(240, 320), dtype=np.uint8)
        b = np.roll(a, 1, axis=0)
        old = cv2.getNumThreads()
        try:
            one, cpu, wall = measure_fit((1, 50_000_001, a, b), 1)
            two, _, _ = measure_fit((1, 50_000_001, a, b), 2)
        finally:
            cv2.setNumThreads(old)
        self.assertEqual(one["reason"], "ok")
        self.assertEqual(one, two)
        self.assertGreater(cpu, 0)
        self.assertGreater(wall, 0)

    def test_mismatch_is_visible_not_filtered(self):
        pair = (1, 2, None, None)
        _, rows = compare([pair], lambda p, n: ({"threads": n}, 1, 2))
        self.assertNotEqual(rows[1][0], rows[2][0])


if __name__ == "__main__":
    unittest.main()
