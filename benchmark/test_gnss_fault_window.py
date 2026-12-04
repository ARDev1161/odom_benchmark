"""Deterministic synthetic perturbation tests; not simulated capture evidence."""
import unittest
from gnss_noise import perturb

class FaultWindowTests(unittest.TestCase):
    def lines(self):
        return [f"{(i+1)*10**9} 45 20 100 0 0" for i in range(12)]
    def test_default_unchanged(self):
        rows=list(perturb(self.lines(),"outage",42))
        self.assertEqual([i for i,(_,r) in enumerate(rows) if r["kind"]=="injected_no_fix"],[3,4,5])
    def test_explicit_half_open_window(self):
        for profile,kind in (("outage","injected_no_fix"),("multipath","multipath")):
            rows=list(perturb(self.lines(),profile,42,5.,2.))
            self.assertEqual([i for i,(_,r) in enumerate(rows) if r["kind"]==kind],[5,6])
    def test_same_noise_outside_fault(self):
        good=list(perturb(self.lines(),"gaussian",42,5.,2.))
        bad=list(perturb(self.lines(),"multipath",42,5.,2.))
        outage=list(perturb(self.lines(),"outage",42,5.,2.))
        for i in (0,4,7,11):
            self.assertEqual(good[i],bad[i])
            self.assertEqual(good[i],outage[i])
        for i in (5,6):
            delta=[b-a for a,b in zip(good[i][1]["injected_enu_m"],bad[i][1]["injected_enu_m"])]
            for x,y in zip(delta,(4,-3,0)):self.assertAlmostEqual(x,y)
    def test_bad_window(self):
        for start,duration in ((-1,2),(1,0),(float("nan"),2)):
            with self.assertRaises(ValueError):list(perturb(self.lines(),"outage",42,start,duration))

if __name__=="__main__":unittest.main()
