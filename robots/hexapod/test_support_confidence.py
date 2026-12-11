import unittest
from support_confidence import diagnostic, gated, classifications

class SupportConfidence(unittest.TestCase):
    def row(self, *vectors):
        return {"stamp_ns": 20, "velocity_m_s": [0.0, 0.0, 0.0],
                "support_velocity_m_s": {str(i): v for i,v in enumerate(vectors)}}

    def test_two_feet_is_unknown(self):
        r = self.row([0,0,0],[.20,0,0])
        self.assertIsNone(diagnostic(r))
        self.assertIsNone(next(gated([r], .02))["velocity_m_s"])

    def test_only_planar_spread_and_zero_retained(self):
        r = self.row([0,0,-5],[0,0,3],[0,0,2])
        self.assertEqual(diagnostic(r), 0)
        self.assertEqual(next(gated([r], .02))["velocity_m_s"], [0.,0.,0.])

    def test_exact_missing_and_common_mode_slip_not_detected(self):
        r = self.row([.03,0,0],[.03,0,0],[.03,0,0])
        partially = classifications([r], {(20,"0"): True, (21,"1"): True}, 0, 40)
        self.assertEqual(partially["unknown_or_insufficient_support"], 1)
        labelled = classifications([r], {(20,str(i)): True for i in range(3)}, 0, 40)
        self.assertEqual(labelled["gates"]["0.02"]["fn"], 1)
