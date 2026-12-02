import unittest
from replay_window import slice_rows,timing,trajectory_integrity

def row(t,source="wheel",start=0):
    return dict(stamp_ns=str(t),source=source,start_ns=str(start))

class ReplayWindowTests(unittest.TestCase):
    def test_no_crossing_intervals(self):
        rows=[row(90),row(100),row(110,"flow",90),row(120,"flow",100),row(120,"clock")]
        self.assertEqual(list(slice_rows(rows,100)),[rows[1],rows[3],rows[4]])
    def test_invalid(self):
        for t,a in ((0,0),(10,10),(10,-1)):
            with self.assertRaises(ValueError):list(slice_rows([row(t,start=a)],1))
    def test_physical_cadence(self):
        r=timing([row(100,"lidar"),row(200,"imu"),row(1_500_000_100,"lidar")])
        self.assertEqual(r["lidar"]["first_gap_over_1s"],[100,1_500_000_100])
        self.assertEqual(r["imu"]["endpoint_gaps_over_1s"],0)
    def test_sticky_gap(self):
        rows=[dict(stamp_ns=1,valid=True,trajectory_gap=False),dict(stamp_ns=2,valid=False,trajectory_gap=True),dict(stamp_ns=3,valid=False,trajectory_gap=True)]
        self.assertEqual(trajectory_integrity(rows),dict(first_trajectory_gap_ns=2,trajectory_gap_ticks=2,last_valid_stamp_ns=1,valid_after_first_gap_ticks=0))

if __name__=="__main__":unittest.main()
