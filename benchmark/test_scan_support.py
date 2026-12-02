import unittest
from scan_support import support,audit
class ScanSupportTest(unittest.TestCase):
    def test_empty_is_not_zero_motion(self):
        x=support([False]*64,[True]*64)
        self.assertTrue(x["empty_scan"])
        self.assertEqual(x["common_adjacent_triples"],0)
    def test_disjoint_beams(self):
        x=support([i%2==0 for i in range(64)],[i%2==1 for i in range(64)])
        self.assertFalse(x["empty_scan"])
        self.assertEqual(x["common_returns"],0)
    def test_endpoint_identity_and_missing_duration(self):
        g=(64,0,.01,.63,.1,3.5)
        scans=[(i*100_000_000,g,[bool(i>2)]*64) for i in range(1,6)]
        pairs=[dict(start_ns=100_000_000,end_ns=200_000_000,status="rejected"),
               dict(start_ns=300_000_000,end_ns=400_000_000,status="ok")]
        x=audit(scans,pairs,100_000_000,300_000_000)
        self.assertEqual(x["groups"]["rejected"]["empty"],1)
        self.assertEqual(x["groups"]["ok"]["common_adjacent_triples"]["median"],62)
        self.assertEqual(x["window"]["rejected"],1)
        self.assertEqual(x["unpaired_tail_scans"],1)
        self.assertAlmostEqual(x["max_accepted_endpoint_gap_s"],.3)
        pairs[0]["start_ns"]=10
        with self.assertRaisesRegex(ValueError,"endpoints"):audit(scans,pairs,0,1)
if __name__=="__main__":unittest.main()
