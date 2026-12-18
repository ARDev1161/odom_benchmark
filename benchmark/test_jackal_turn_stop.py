import math
import unittest

from jackal_turn_stop import accept_fixture, command, DURATION, SEED

def fixture(fast_w=.16, slow_w=-.014, drift=0., stop_rate=0.):
    angle=0.
    rows=[]
    for i in range(900):
        t=i/50
        if 8.2<=t<9.45: angle+=fast_w/50
        if 9.65<=t<10.95: angle+=slow_w/50
        if 11.3<=t<13.8: angle+=stop_rate/50
        rows.append(dict(stamp_ns=i*20_000_000,xyz=[t*drift, 0., 0.],
                         quat_xyzw=[0.,0.,math.sin(angle/2),math.cos(angle/2)]))
    return rows

class JackalTurnStop(unittest.TestCase):
    def test_distinct_rotation_and_restart(self):
        self.assertEqual((SEED,DURATION),(93,18.))
        self.assertEqual(command(8.6),(0.,.16))
        self.assertEqual(command(10.),(0.,-.014))
        self.assertEqual(command(12.5),(0.,0.))
        self.assertAlmostEqual(command(14.5)[0],.15)
        self.assertEqual(command(14.5)[1],0.)
    def test_truth_acceptance_does_not_take_command_as_motion(self):
        ok,m=accept_fixture(fixture(),0)
        self.assertTrue(ok)
        self.assertTrue(m["slow_motion_observed"])
        self.assertFalse(accept_fixture(fixture(fast_w=0.),0)[0])
        self.assertFalse(accept_fixture(fixture(drift=.2),0)[0])
        self.assertFalse(accept_fixture(fixture(stop_rate=.02),0)[0])
        ok,m=accept_fixture(fixture(slow_w=0.),0)
        self.assertTrue(ok)
        self.assertFalse(m["slow_motion_observed"])
    def test_truth_gap_fails_closed(self):
        rows=fixture()
        with self.assertRaises(ValueError):
            accept_fixture([x for x in rows if not 12.1<=x["stamp_ns"]/1e9<=12.4],0)
