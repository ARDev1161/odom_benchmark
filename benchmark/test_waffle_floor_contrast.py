import unittest
import numpy as np
from waffle_floor_contrast import attenuate, wrap, audit

class Contrast(unittest.TestCase):
    def test_preserves_order_and_midpoint(self):
        x=np.array([[[0,128,255]]],dtype=np.uint8)
        np.testing.assert_array_equal(attenuate(x),[[[109,128,147]]])

    def test_reject_invalid_input(self):
        for x in (np.array([0]),np.array([0],dtype=np.uint8)):
            with self.assertRaises(ValueError):attenuate(x)

    def test_inject_only_after_world_generation(self):
        s='python3 benchmark/flow_world.py a b\nexport GZ_SIM_RESOURCE_PATH=x\n'
        self.assertEqual(wrap(s).replace('python3 benchmark/waffle_floor_contrast.py texture "$out/floor_texture.png" "${M11_FLOOR_CONTRAST:?}"\n',''),s)
        for bad in ('',s+s):
            with self.assertRaises(ValueError):wrap(bad)

    def test_counts_trailing_gap_and_absent_support(self):
        pair=lambda t,r:dict(start_ns=(t-1)*10,stamp_ns=t*10,reason=r)
        x=audit([pair(2,'ok'),pair(4,'fit'),pair(6,'ok'),pair(8,'fit'),pair(10,'fit')])
        self.assertEqual(x['longest_output_pause_ns'],40)
        self.assertEqual(x['accepted'],2)
        self.assertEqual(audit([pair(2,'fit'),pair(4,'fit')])['longest_output_pause_ns'],30)

    def test_reject_duplicate_stamps(self):
        with self.assertRaises(ValueError):
            audit([dict(start_ns=10,stamp_ns=20,reason='ok')]*2)
