import unittest
from adaptive_velocity import choose, predict, monitor_rows

class AdaptiveVelocityTest(unittest.TestCase):
    def test_unknown_does_not_promote_bridge(self):
        r=choose([1.,0.],[2.,0.],None,100000000,.1)
        self.assertEqual(r["adaptive"],[1.,0.])
        self.assertIsNone(r["guarded"])

    def test_disagreement_and_decay(self):
        a=choose([1.,0.],[2.,0.],(8.,True),100000000,.1)
        b=choose([1.,0.],[2.,0.],(8.,True),2000000000,.4)
        self.assertGreater(a["weight"],b["weight"])
        self.assertIsNone(a["guarded"])
        self.assertLess(a["weight"],1.)

    def test_no_extension(self):
        self.assertIsNone(choose(None,[2.,0.],None,2000000001,.1)["adaptive"])
        self.assertIsNone(choose(None,[2.,0.],None,100000000,.6)["adaptive"])

    def test_causal_monitor_and_wheel(self):
        p=dict(kind="rolling",anchor_ns=100000000,stamp_ns=200000000,
               horizon_ns=100000000,valid=True,available_ns=205000000,
               vx=2.,vy=0.,error_budget_m_s=.1)
        r=predict([p],[(190000000,1.),(201000000,99.)],
                  [(201000000,190000000,(16.,True))])[0]
        self.assertEqual(r["wheel"],[1.,0.])
        self.assertEqual(r["reason"],"monitor_unknown")
        self.assertIsNone(r["monitor_end_ns"])

    def test_reference_rejected(self):
        with self.assertRaises(ValueError):
            monitor_rows([{"reference":{}}])

if __name__=="__main__":
    unittest.main()
