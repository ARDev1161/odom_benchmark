import unittest
from capture_reference import bracketed, reference_report, InitialSupport

class CaptureReferenceTest(unittest.TestCase):
    def test_exact_interpolated_and_outside(self):
        self.assertTrue(bracketed([100,200],100))
        self.assertTrue(bracketed([100,200],150))
        self.assertFalse(bracketed([100,200],99))
        self.assertFalse(bracketed([100,200],201))
        self.assertFalse(bracketed([100,200_000_100],200))
    def test_capture_floor_and_per_stream_support(self):
        truth=[dict(stamp_ns=t) for t in (100,200,300)]
        r=reference_report(truth,100,{"imu":[110,250],"lidar":[180,280]})
        self.assertTrue(r["initial_truth_covered"])
        r=reference_report(truth,100,{"imu":[99,250],"lidar":[180,280]})
        self.assertFalse(r["initial_truth_covered"])
        self.assertTrue(r["first_sensor_truth_bracket"]["lidar"])
    def test_missing_reference_and_reversal(self):
        self.assertFalse(reference_report([],100,{"imu":[120,130]})["initial_truth_covered"])
        self.assertFalse(reference_report([dict(stamp_ns=100)],100,{})["initial_truth_covered"])
        with self.assertRaises(ValueError):
            reference_report([dict(stamp_ns=200),dict(stamp_ns=100)],100,{"imu":[150,160]})

    def test_initial_support_gap_does_not_discard_post_admission(self):
        s=InitialSupport()
        base=1_000_000_000
        self.assertEqual(s.offer("wheel",base+50_000_000,"bad"),[])
        self.assertEqual(s.flush([base]),[])
        self.assertEqual(s.flush([base,base+200_000_000]),[])
        self.assertEqual(s.dropped,{"wheel":1})
        s.offer("wheel",base+220_000_000,"first")
        s.offer("wheel",base+240_000_000,"next")
        self.assertEqual(s.flush([base,base+200_000_000,base+230_000_000]),
                         [("wheel",base+220_000_000,"first"),("wheel",base+240_000_000,"next")])
        self.assertEqual(s.offer("wheel",base+500_000_000,"later"),[(base+500_000_000,"later")])
        self.assertEqual(s.flush([base,base+600_000_000]),[])
    def test_bounded_startup(self):
        s=InitialSupport(limit=1)
        s.offer("imu",100,None)
        with self.assertRaisesRegex(RuntimeError,"buffer exhausted"):
            s.offer("imu",200,None)

if __name__=="__main__":unittest.main()
