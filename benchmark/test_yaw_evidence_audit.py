import unittest
from yaw_evidence_audit import History,classify,family,audit

class EvidenceTests(unittest.TestCase):
    def test_zoh_and_stale(self):
        h=History();h.push(100,1.);h.push(150,3.);h.push(250,99.)
        self.assertEqual(h.mean(100,200,50),200.)
        self.assertIsNone(h.mean(100,210,50))
        self.assertIsNone(h.mean(99,200,100))
    def test_votes(self):
        self.assertEqual(classify(.1,.35,.11),"gyro")
        self.assertEqual(classify(.35,.1,.11),"wheel")
        self.assertEqual(classify(.1,.11,.35),"lidar")
        self.assertEqual(classify(-.3,0.,.3),"ambiguous")
        self.assertEqual(family({"a":(1,"gyro")},["a","b"],1),"missing_lidar")
        self.assertEqual(family({"a":(1,"gyro"),"b":(1,"wheel")},["a","b"],1),"family_disagreement")
    def test_fault_injection_and_clock(self):
        a=1_000_000_000;b=a+100_000_000
        rows=[]
        for t in range(a,b+1,10_000_000):
            for src in ("imu","wheel"):
                rows.append(dict(stamp_ns=t,source=src,wz=.1))
            if t==b:rows.append(dict(stamp_ns=t,source="lidar",start_ns=a,wz=.1))
            rows.append(dict(stamp_ns=t,source="clock"))
        r=audit(rows,["lidar"],a,b+1,"gyro_bias")
        self.assertEqual(r["clock_decisions"]["during"]["gyro"],1)
        self.assertEqual(r["clock_decisions"]["during"]["decision_correct"],1)

if __name__=="__main__":unittest.main()
