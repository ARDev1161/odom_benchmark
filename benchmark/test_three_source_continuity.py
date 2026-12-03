import unittest
from three_source_continuity import masks, remove, audit, NS

def event(t,k,a=0):
    return dict(stamp_ns=str(t),source=k,start_ns=str(a))

class ContinuityTest(unittest.TestCase):
    def test_masks(self):
        self.assertEqual(len(masks()),8)
        self.assertEqual(len(set(masks())),8)
        self.assertIn((),masks())
    def test_remove_crossing_and_instantaneous(self):
        rows=[event(10,"flow",5),event(20,"flow",10),event(30,"flow",20),event(40,"flow",30),
              event(20,"imu"),event(20,"clock")]
        data,n=remove(rows,("flow","imu"),15,30)
        self.assertEqual(n,{"flow":2,"imu":1})
        self.assertEqual(data,[rows[0],rows[3],rows[5]])
    def test_gap_and_arrival_are_separate(self):
        rows=[event(NS,"flow"),event(NS,"imu"),event(NS,"wheel"),event(3*NS,"flow")]
        est=[dict(stamp_ns=NS,valid=True,trajectory_gap=False),
             dict(stamp_ns=2*NS,valid=False,trajectory_gap=True),
             dict(stamp_ns=3*NS,valid=False,trajectory_gap=True)]
        a=audit(rows,est,("flow","imu","wheel"),2*NS,3*NS)
        self.assertEqual(a["first_gap_ns"],2*NS)
        self.assertEqual(a["phases"]["during"]["invalid:sticky_gap"],1)
        self.assertEqual(a["phases"]["after"]["arrival:flow"],1)
        self.assertIsNone(a["first_valid_after_window_ns"])
    def test_future_arrival_not_used(self):
        a=audit([event(2*NS,"flow")],[dict(stamp_ns=NS,valid=False,trajectory_gap=False)],("flow",),2*NS,3*NS)
        self.assertEqual(a["phases"]["before"]["invalid:no_fresh_arrival"],1)

if __name__=="__main__":unittest.main()
