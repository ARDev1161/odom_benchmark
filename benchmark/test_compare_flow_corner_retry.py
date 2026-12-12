import unittest
from compare_flow_corner_retry import compare

def row(t,reason,v=0.0):
    result=dict(start_ns=t-1,stamp_ns=t,reason=reason)
    if reason=="ok": result.update(vx=v,vy=0.0,wz=0.0)
    return result

class RetryComparison(unittest.TestCase):
    def test_counts_recovered_lost_and_changed(self):
        a=[row(1,"texture"),row(2,"ok",.2),row(3,"ok",.3),row(4,"coverage")]
        b=[row(1,"ok",.1),row(2,"tracking"),row(3,"ok",.4),row(4,"coverage")]
        report,common,recovered=compare(a,b)
        self.assertEqual(report["new_pairs_by_original_rejection"],{"texture":1})
        self.assertEqual((report["baseline_accepted"],report["candidate_accepted"],report["lost"],report["common_changed"]),(2,2,1,1))
        self.assertEqual([r["stamp_ns"] for r in common],[3])
        self.assertEqual([r["stamp_ns"] for r in recovered],[1])

    def test_different_timestamps_refused(self):
        with self.assertRaisesRegex(ValueError,"not identical"):
            compare([row(1,"ok")],[row(2,"ok")])
        with self.assertRaisesRegex(ValueError,"not identical"):
            compare([row(1,"ok")]*2,[row(1,"ok")]*2)
