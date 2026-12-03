import unittest
from yaw_integrity import History,Integrity,NS

class IntegrityTest(unittest.TestCase):
    def test_history_is_causal(self):
        h=History();h.push(NS,1.);h.push(NS+10_000_000,2.)
        self.assertAlmostEqual(h.mean(NS,NS+20_000_000,30_000_000),1.5)
        self.assertIsNone(h.mean(NS,NS+50_000_000,30_000_000))
    def test_two_family_disagreement(self):
        p=Integrity()
        for i in range(31):
            t=NS+i*10_000_000;p.wheel.push(t,0.);p.imu.push(t,.25)
            state=p.state(t)
        self.assertEqual(state,"ambiguous")
        p.camera(t-50_000_000,t,0.)
        self.assertEqual(p.state(t),"attributed_imu")
        self.assertEqual(p.state(t+NS),"insufficient")
    def test_missing_and_recovery(self):
        p=Integrity()
        for i in range(31):
            t=NS+i*10_000_000;p.wheel.push(t,0.);p.imu.push(t,0.)
        self.assertEqual(p.state(t),"consistent")
        self.assertEqual(p.state(t+NS),"insufficient")

if __name__=="__main__":unittest.main()
