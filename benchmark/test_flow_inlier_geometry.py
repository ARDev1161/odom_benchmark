"""Controls for diagnostic-only geometry from the optical-flow fit."""
import unittest

import cv2
import numpy as np

from optical_flow import estimate, inlier_geometry


class InlierGeometryTest(unittest.TestCase):
    def test_spread_controls_at_equal_inlier_count(self):
        spread = np.array([[-40, -40], [40, -40], [-40, 40], [40, 40]])
        cluster = spread / 20 + [85, 50]
        line = np.column_stack([spread[:, 0], spread[:, 0]])
        wide, narrow, diagonal = (inlier_geometry(p) for p in (spread, cluster, line))
        self.assertAlmostEqual(wide["centered_rms_radius_px"], np.sqrt(3200))
        self.assertEqual(wide["minor_major_variance_ratio"], 1)
        self.assertEqual(wide["image_center_variance_inflation"], 1)
        self.assertAlmostEqual(narrow["centered_rms_radius_px"], np.sqrt(8))
        self.assertGreater(narrow["image_center_variance_inflation"], 1000)
        self.assertEqual(diagonal["minor_major_variance_ratio"], 0)
        self.assertAlmostEqual(diagonal["centered_rms_radius_px"], wide["centered_rms_radius_px"])
        collapsed = inlier_geometry(np.ones((4, 2)))
        self.assertEqual(collapsed["centered_rms_radius_px"], 0)
        self.assertIsNone(collapsed["minor_major_variance_ratio"])
        self.assertIsNone(collapsed["image_center_variance_inflation"])

    def test_real_tracker_preserves_default_fit_and_capture(self):
        cv2.setNumThreads(1)
        rng = np.random.default_rng(225)
        a = rng.integers(0, 256, (144, 192), dtype=np.uint8)
        b = cv2.warpAffine(a, np.float32([[1, 0, 2], [0, 1, -3]]), (192, 144))
        for retry in (False, True):
            with self.subTest(retry=retry):
                cv2.setRNGSeed(42)
                expected, reason = estimate(a, b, .05, .12, 180, corner_retry=retry)
                self.assertEqual(reason, "ok")
                cv2.setRNGSeed(42)
                actual, observed = estimate(a, b, .05, .12, 180, corner_retry=retry, geometry=True)
                sample = actual.pop("inlier_geometry")
                self.assertEqual((actual, observed), (expected, reason))
                self.assertGreater(sample["centered_rms_radius_px"], 40)
                self.assertGreater(sample["minor_major_variance_ratio"], .3)


if __name__ == "__main__":
    unittest.main()
