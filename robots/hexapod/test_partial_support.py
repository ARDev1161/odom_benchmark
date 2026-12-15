import unittest
from partial_support import classify, compare, FEET

def frame(support=("leg_l1","leg_l2"), unknown=None):
    return {leg: dict(state="unavailable" if leg==unknown else "contact" if leg in support else
                     "no_floor_report", floor_force_world_n=[[0,0,10]] if leg in support else [],
                     points=[[0,0,0]] if leg in support else [],
                     clearance_m=0 if leg in support else .010)
            for leg in FEET}

class PartialSupportTest(unittest.TestCase):
    def test_requires_matched_loss_and_positive_remaining_support(self):
        baseline=frame()
        self.assertEqual(classify(baseline,frame(("leg_l2",))),"partial")
        self.assertEqual(classify(baseline,baseline),"supported")
        self.assertEqual(classify(baseline,frame(())),"air")
        self.assertEqual(classify(baseline,frame(("leg_l2",), "leg_l1")),"unknown")

    def test_merely_no_contact_at_floor_does_not_prove_unloading(self):
        a,b=frame(),frame(("leg_l2",))
        b["leg_l1"]["clearance_m"]=.001
        self.assertEqual(classify(a,b),"supported")
        b["leg_l2"]["floor_force_world_n"]=[[0,0,.1]]
        self.assertEqual(classify(a,b),"uncertain_support")

    def test_contiguous_not_total_and_missing_sample_breaks_run(self):
        a={i*1_000_000:frame() for i in range(100)}
        b={t:frame(("leg_l2",)) for t in a}
        del b[50_000_000]
        r=compare(a,b)
        self.assertEqual(r["state_counts"],{"partial":99,"unknown":1})
        self.assertEqual(r["longest_partial_samples"],50)
        self.assertFalse(r["certified_partial"])
        b[50_000_000]=frame(("leg_l2",))
        self.assertTrue(compare(a,b)["certified_partial"])
