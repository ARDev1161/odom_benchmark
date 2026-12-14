import unittest

from support_force import measure, audit

def row(st='contact', forces=None):
    return dict(state=st, points=[[[0,0,0],[0,0,1]]], floor_force_world_n=forces)

class TestForce(unittest.TestCase):
    def test_support(self):
        self.assertEqual(measure(row(forces=[[2,0,4]])), ('load', 4))
    def test_empty_is_distinct_from_missing(self):
        self.assertEqual(measure(dict(state='no_floor_report',points=[],floor_force_world_n=[])), ('no_floor_contact', 0))
        self.assertEqual(measure(dict(state='unavailable',points=[],floor_force_world_n=None)), ('unknown', None))
        self.assertEqual(measure(row(forces=[None])), ('unknown', None))
    def test_bad_values(self):
        for forces in ([[]], [[0,0,float('nan')]], []):
            self.assertEqual(measure(row(forces=forces)), ('unknown', None))
    def test_sign_not_silently_flipped(self):
        self.assertEqual(measure(row(forces=[[0,0,-4]])), ('unexpected_sign', None))
    def test_frame_needs_all_feet(self):
        with self.assertRaises(ValueError):
            audit([dict(row(forces=[[0,0,4]]), leg='leg_l1', tick=1, stamp_ns=1, read_steady_ns=2)])
