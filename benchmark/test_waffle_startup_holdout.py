import unittest
import numpy as np
from waffle_floor_contrast import attenuate
from waffle_startup_holdout import startup

class Holdout(unittest.TestCase):
    def test_medium_fixed_transform(self):
        x=np.array([[[0,128,255]]],dtype=np.uint8)
        np.testing.assert_array_equal(attenuate(x,.45),[[[70,128,185]]])
        with self.assertRaises(ValueError):
            attenuate(x,1.2)

    def test_distinguishes_first_from_sustained_output(self):
        sec=1_000_000_000
        ts=[50,100,1000,1100,1200,3000,10000,15000]
        rows=[dict(start_ns=(t-20)*1_000_000,stamp_ns=t*1_000_000,reason=r) for t,r in zip(ts, ['tracking','ok','ok','ok','ok','tracking','ok','tracking'])]
        gt=[dict(stamp_ns=sec,xyz=[0,0,0]),dict(stamp_ns=2*sec,xyz=[.021,0,0])]
        s=startup(rows,gt)
        self.assertEqual(s['first_accepted_ns'],100_000_000)
        self.assertEqual(s['sustained_start_ns'],sec)
        self.assertEqual(s['first_motion_truth_ns'],2*sec)
        self.assertEqual(s['startup_rejections'],{'tracking':1})
        self.assertEqual(s['accepted_first_3s'],4)

    def test_no_flow_is_not_a_success(self):
        rows=[dict(start_ns=1,stamp_ns=10,reason='tracking')]
        gt=[dict(stamp_ns=5,xyz=[0,0,0]),dict(stamp_ns=10,xyz=[0,0,0])]
        s=startup(rows,gt)
        self.assertIsNone(s['first_accepted_ns'])
        self.assertIsNone(s['sustained_start_ns'])
        self.assertIsNone(s['first_motion_truth_ns'])
        self.assertEqual(s['accepted_first_10s'],0)
