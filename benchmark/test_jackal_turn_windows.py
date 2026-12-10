import unittest, math
from jackal_turn_windows import select_turns
class Windows(unittest.TestCase):
    def test_disjoint_signed_turns_and_straight_control(self):
        dt=20_000_000
        clock=list(range(0,20_000_000_000,dt))
        imu=[(t, .6 if 3e9<=t<6e9 else -.5 if 10e9<=t<13e9 else 0.) for t in clock]
        wheel=[(t,.20) for t in clock]
        out=select_turns(clock, imu, wheel)
        self.assertEqual([c[0] for c in out],["left","right","straight"])
        self.assertGreater(out[0][2],1)
        self.assertLess(out[1][2],-.8)
        self.assertAlmostEqual(out[2][2],0)
        for _,a,_ in out:
            for _,b,_ in out:
                self.assertTrue(a==b or abs(a-b)>=5e9)
    def test_reject_missing_motion_or_sensor_gap(self):
        clock=list(range(0,20_000_000_000,20_000_000))
        imu=[(t,0.) for t in clock]
        with self.assertRaises(ValueError):
            select_turns(clock,imu,[(t,.2) for t in clock])
        with self.assertRaises(ValueError):
            select_turns(clock,imu[::10],[(t,.2) for t in clock])
    def test_no_straight_if_all_straight_ticks_stationary(self):
        clock=list(range(0,20_000_000_000,20_000_000))
        imu=[(t,.5 if 3e9<=t<6e9 else -.5 if 11e9<=t<14e9 else 0.) for t in clock]
        with self.assertRaises(ValueError):
            select_turns(clock,imu,[(t,0.) for t in clock])
