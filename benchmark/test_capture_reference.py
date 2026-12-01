import unittest
from capture_reference import bracketed, reference_report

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

if __name__=="__main__":unittest.main()
