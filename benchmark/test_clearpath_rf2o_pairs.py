import math
import unittest
from types import SimpleNamespace
from export_clearpath_scans import Decimator,geometry
from clearpath_rf2o_pairs import convert,truth_delta

class RF2OTests(unittest.TestCase):
    def test_native_cadence(self):
        d=Decimator(100_000_000)
        stamps=[1+i*26_000_000 for i in range(20)]
        kept=[t for t in stamps if d.add(t)]
        self.assertEqual(kept,stamps[::4])
        self.assertFalse(d.add(stamps[-1]))
        self.assertEqual(d.duplicates,1)
        self.assertEqual(d.max_raw_gap_ns,26_000_000)
    def test_geometry(self):
        s=SimpleNamespace(ranges=[1.]*720,angle_min=-math.pi,angle_max=math.pi,
                          angle_increment=2*math.pi/719,range_min=.05,range_max=25.,time_increment=0.)
        self.assertEqual(geometry(s)[0],720)
        s.time_increment=.001
        with self.assertRaises(ValueError):geometry(s)
    def test_rear_rotation_and_translation(self):
        row=dict(start_ns=1,end_ns=104000001,status="ok",dx=-.2,dy=0,dyaw=0)
        a=next(convert([row],(-.4,0,math.pi)))
        self.assertAlmostEqual(a[3],.2)
        self.assertAlmostEqual(a[4],0)
        # A 90-degree pure base rotation moves rear sensor (0.4,-0.4)
        # in base axes, or (-0.4,0.4) in rear-facing sensor axes.
        row.update(dx=-.4,dy=.4,dyaw=math.pi/2)
        a=next(convert([row],(-.4,0,math.pi)))
        for v,ref in zip(a[3:],(0,0,math.pi/2)):self.assertAlmostEqual(v,ref)
    def test_gap_and_overlap(self):
        row=dict(start_ns=1,end_ns=300000001,status="gap",dx="",dy="",dyaw="")
        self.assertEqual(next(convert([row],(0,0,0)))[3:],(None,None,None))
        with self.assertRaises(ValueError):list(convert([row,row],(0,0,0)))
        with self.assertRaises(ValueError):list(convert([dict(row,status="ok",dx=0,dy=0,dyaw=0)],(0,0,0)))
    def test_truth_relative(self):
        a=dict(xyz=[1,1,0],quat_xyzw=[0,0,math.sqrt(.5),math.sqrt(.5)])
        b=dict(a,xyz=[1,2,0])
        for v,ref in zip(truth_delta(a,b),(1,0,0)):self.assertAlmostEqual(v,ref)
if __name__=="__main__":unittest.main()
