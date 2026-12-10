import unittest
from score_contact_fk import score
from contact_fk import ARMS


class ScoreTest(unittest.TestCase):
    def test_exact_common_comparison_rotates_reference_to_body(self):
        # Robot yaw +90 degrees. World velocity +Y becomes body velocity +X.
        quat = [0, 0, 2**-.5, 2**-.5]
        truth = [dict(stamp_ns=t, xyz=[0, t*1e-9, 0], quat_xyzw=quat) for t in
                 (2_000_000_000, 2_020_000_000, 2_040_000_000)]
        estimates = [dict(stamp_ns=t, candidates=dict.fromkeys(ARMS, [1, 0, 0]))
                     for t in (2_019_999_999, 2_020_000_000)]
        result = score(estimates, truth, 0)["walk"]
        self.assertEqual(result["common_ticks"], 1)
        self.assertEqual(result["reference_ticks"], 1)
        self.assertAlmostEqual(result["common"]["fresh"]["rmse_xy_m_s"], 0)
        self.assertAlmostEqual(result["common"]["zero"]["rmse_xy_m_s"], 1)
