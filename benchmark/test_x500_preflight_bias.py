import unittest
from x500_preflight_bias import audit

def sample(t, w=(.001,.002,.003), a=(0,0,9.8)):
    return {"stamp_ns":t,"gyro":list(w),"accel":list(a)}

class AuditTest(unittest.TestCase):
    def test_excludes_future_and_never_claims_calibration(self):
        rows=[sample(i*4_000_000) for i in range(251)]
        rows.append(sample(1_004_000_000, (3.,0.,0.)))
        report=audit(rows,1_000_000_000)
        self.assertTrue(report["windows"]["last_300ms"]["stationarity_screen"])
        self.assertTrue(report["windows"]["last_1000ms"]["stationarity_screen"])
        self.assertEqual(report["windows"]["last_300ms"]["samples"],76)
        self.assertEqual(report["windows"]["last_1000ms"]["nonoverlapping_100ms_blocks"],10)
        self.assertFalse(report["calibrated_prior"])
    def test_gap_and_moving_windows_fail(self):
        rows=[sample(i*4_000_000) for i in range(251) if not 201<=i<=220]
        self.assertFalse(audit(rows,1_000_000_000)["windows"]["last_300ms"]["stationarity_screen"])
        rows=[sample(i*4_000_000, w=(.2,0,0) if i==240 else (.001,0,0)) for i in range(251)]
        self.assertFalse(audit(rows,1_000_000_000)["windows"]["last_300ms"]["stationarity_screen"])
    def test_missing_ready_rejected(self):
        with self.assertRaises(ValueError):
            audit([sample(0),sample(4)],2)
if __name__=="__main__": unittest.main()
