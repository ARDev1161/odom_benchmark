import unittest
from lidar_quality_recovery import Gate

def q(t,p=.01,s=.95,status="ok"):
    return dict(end_ns=t*200_000_000,registration_p90_m=p,registration_support=s,status=status)
class GateTests(unittest.TestCase):
    def test_hysteresis(self):
        g=Gate()
        self.assertTrue(g.step(q(1))[0])
        self.assertFalse(g.step(q(2,.2))[0])
        self.assertFalse(g.step(q(3))[0])
        self.assertFalse(g.step(q(4,.03))[0]) # not strong enough
        self.assertFalse(g.step(q(5))[0])
        self.assertFalse(g.step(q(6))[0])
        self.assertTrue(g.step(q(7))[0])
        self.assertEqual(g.transitions[-1]["duration_ns"],1_000_000_000)
    def test_missing_and_independent(self):
        a,b=Gate(),Gate()
        self.assertFalse(a.step(q(1,status="gap"))[0])
        self.assertTrue(b.step(q(1))[0])
        self.assertFalse(b.step(q(5))[0])
        self.assertFalse(a.step(q(2))[0])
        with self.assertRaises(ValueError):a.step(q(2))
    def test_missing_quality(self):
        g=Gate()
        self.assertFalse(g.step(q(1,None))[0])
        self.assertFalse(g.step(q(2))[0])
        self.assertFalse(g.step(q(3))[0])
        self.assertTrue(g.step(q(4))[0])
if __name__=="__main__":unittest.main()
