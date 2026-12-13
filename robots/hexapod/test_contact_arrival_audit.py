import unittest

from contact_arrival_audit import eligibility

M=1_000_000

class ArrivalAuditTest(unittest.TestCase):
    def test_delayed_newer_no_result_beats_old_positive(self):
        ticks=[20*M,40*M,60*M,80*M]
        # positive at 20 arrives at 55, negative at 40 arrives at 45
        verdict=[(20*M,True,55*M),(40*M,False,45*M),(60*M,True,75*M)]
        got=eligibility(ticks,verdict)
        self.assertFalse(got[40*M]['verdict40'])
        self.assertFalse(got[60*M]['verdict40'])
        self.assertTrue(got[60*M]['silence40'])
        self.assertTrue(got[80*M]['verdict40'])
        self.assertFalse(got[80*M]['same_tick'])

    def test_source_age_start_and_inclusive_budget(self):
        ticks=[20*M,40*M,60*M,80*M,100*M]
        got=eligibility(ticks,[(20*M,True,21*M)])
        self.assertEqual([v['verdict40'] for v in got.values()],[False,True,True,False,False])
        self.assertEqual([v['verdict60'] for v in got.values()],[False,True,True,True,False])
        self.assertTrue(got[80*M]['silence60'])

    def test_invalid_receipt_cannot_admit_future_observation(self):
        for x in ([(20,True,19)], [(20,True,20),(20,False,22)]):
            with self.assertRaises(ValueError):
                eligibility([20,40],x)

    def test_silence_is_not_explicit_negative(self):
        got=eligibility([20,40,60],[(20,True,20),(40,False,40)])
        self.assertTrue(got[20]['same_tick'])
        self.assertFalse(got[40]['verdict40'])
        self.assertTrue(got[40]['silence40'])

if __name__=='__main__':unittest.main()
