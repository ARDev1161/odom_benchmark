import unittest
from phase_blackout_anchors import select,PHASES,OFFSETS_NS
class ScheduleTests(unittest.TestCase):
    def test_fixed_cutoffs_and_missing_anchors(self):
        commands=[dict(phase=p,stamp_ns=(i+1)*2_000_000_000) for i,p in enumerate(PHASES)]
        a=commands[0]["stamp_ns"]
        flow=[dict(reason="ok",start_ns=a-100_000_000,stamp_ns=a-50_000_000,vx=.2,vy=0.,wz=0.),
              dict(reason="ok",start_ns=a-50_000_000,stamp_ns=a,vx=.8,vy=0.,wz=0.)]
        anchors,plan=select(flow,commands)
        self.assertEqual(len(plan),len(PHASES)*len(OFFSETS_NS))
        self.assertEqual(len(anchors),1)
        self.assertEqual(anchors[0]["stamp_ns"],a-50_000_000)
        self.assertEqual(plan[0]["anchor_age_ns"],50_000_000)
        self.assertEqual(plan[1]["status"],"missing")
if __name__=="__main__":unittest.main()
