import unittest

from physical_core import summarize_validity, STEP


def row(valid):
    return {"valid": valid, "trajectory_gap": False, **({"xyz": [0, 0, 0]} if valid else {})}


class PhysicalValidityTests(unittest.TestCase):
    def test_recovery_distinguishes_contact_from_fresh_core(self):
        ts = [i * STEP for i in range(1, 11)]
        rows = dict(zip(ts, [row(x) for x in (1, 1, 1, 1, 0, 0, 0, 1, 1, 1)]))
        out = summarize_validity(rows, ts, [ts[0], ts[1], ts[7], ts[8], ts[9]],
                                 ts[4], ts[6], ts[6] + 1)
        self.assertEqual(out["first_invalid_since_trigger_ns"], ts[4])
        self.assertEqual(out["first_core_valid_after_recontact_ns"], ts[7])
        self.assertEqual(out["last_fk_before_airborne_ns"], ts[1])
        self.assertEqual(out["invalid_duration_on_grid_ns"], 3 * STEP)
        self.assertEqual(out["trajectory_gap_ticks"], 0)

    def test_invalid_pose_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "invalid pose"):
            summarize_validity({STEP: dict(row(False), xyz=[1, 2, 3])}, [STEP], [],
                               STEP, STEP, STEP + 1)
