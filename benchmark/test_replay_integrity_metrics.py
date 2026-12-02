import unittest
from replay_integrity_metrics import observations,segment,recovery,evaluate_integrity

def pose(t,x=0.,valid=True):
    return dict(stamp_ns=t,xyz=[x,0.,0.],quat_xyzw=[0.,0.,0.,1.],valid=valid)

class IntegrityTest(unittest.TestCase):
    def test_valid_does_not_imply_accurate(self):
        truth=[pose(t) for t in (100,200,300,400)]
        rows=list(observations(truth,[pose(100,3),pose(200,1),pose(300,valid=False)],"se3"))
        result=segment(rows)
        self.assertEqual(result["counts"]["matched_valid"],2)
        self.assertEqual(result["counts"]["invalid"],2)
        x=next(x for x in result["thresholds"] if x["error_limit_m"]==2.)
        self.assertEqual(x["valid_exceeding_fraction"],.25)
        self.assertEqual(x["valid_within_fraction"],.25)
        self.assertEqual(x["exceeding_given_matched_valid"],.5)

    def test_stale_pose_is_not_compared_to_later_truth(self):
        truth=[pose(100,0),pose(100_000_100,10),pose(200_000_100,20)]
        rows=list(observations(truth,[pose(100)],"se3"))
        self.assertEqual(rows[1],(100_000_100,"matched_valid",0.))
        self.assertEqual(rows[2],(200_000_100,"missing",None))

    def test_recovery_requires_contiguous_confirmation(self):
        end=1_000_000_000
        rows=[(end+i*50_000_000,"matched_valid",1.) for i in range(121)]
        rows[25]=(rows[25][0],"invalid",None)
        self.assertIsNone(recovery(rows,end,2.)["confirmed_ns"])
        rows.extend((end+i*50_000_000,"matched_valid",1.) for i in range(121,150))
        r=recovery(rows,end,2.)
        self.assertEqual(r["window_start_ns"],end+26*50_000_000)
        self.assertAlmostEqual(r["recovery_confirmation_s"],6.3)

    def test_phase_denominator(self):
        truth=[pose(i*50_000_000) for i in range(1,11)]
        result=evaluate_integrity(truth,[pose(50_000_000,3)],150_000_000,300_000_000,"se3")
        self.assertEqual(result["phases"]["before"]["reference_ticks"],2)
        self.assertEqual(result["phases"]["during"]["reference_ticks"],3)
        self.assertEqual(result["phases"]["after"]["reference_ticks"],5)
        self.assertEqual(result["phases"]["after"]["matched_valid_fraction"],0.)

if __name__=="__main__":unittest.main()
