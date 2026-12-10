import unittest
from ridgeback_paired_lidar import compare
def row(t,x,valid=True): return dict(stamp_ns=t,xyz=[x,0.,0.],quat_xyzw=[0.,0.,0.,1.],valid=valid)
class Paired(unittest.TestCase):
    def test_declared_origins_and_intersection(self):
        ts=[0,10_000_000,20_000_000,30_000_000]
        truth=[row(t,x) for x,t in enumerate(ts)]
        first=[row(t,x) for x,t in enumerate(ts)]
        late=[row(t,x-1,x>=1) for x,t in enumerate(ts)]
        scored=compare(truth,0,{'a':(first,0),'b':(late,ts[1])})
        self.assertEqual(scored['common'],3)
        self.assertEqual(scored['arms']['a']['ate_rmse_m'],0)
        self.assertEqual(scored['arms']['b']['ate_rmse_m'],0)
    def test_dont_bridge_or_change_trajectory_clock(self):
        ts=[0,10_000_000,200_000_000,210_000_000]
        truth=[row(ts[i],x) for i,x in [(0,0),(2,2),(3,3)]]
        a=[row(t,x) for x,t in enumerate(ts)]
        report=compare(truth,0,{'a':(a,0),'b':(a,0)})
        self.assertEqual(report["common"],3)
        with self.assertRaisesRegex(ValueError,'clock'):
            compare(truth,0,{'a':(a,0),'b':(a[1:],0)})
