import math
import unittest

from evaluate_bridge_pose import Stream, integrate, pair, summarize, reference


class BridgePoseTest(unittest.TestCase):
    def test_straight_and_rotation(self):
        times = [i*10_000_000 for i in range(101)]
        wheel = Stream([(t, (1., 0.)) for t in times], 20_000_000)
        gyro = Stream([(t, (math.pi/2,)) for t in times], 20_000_000)
        self.assertAlmostEqual(integrate(wheel, None, 0, times[-1])[0], 1.)
        x, y, h = integrate(wheel, gyro, 0, times[-1])
        self.assertAlmostEqual(x, 2/math.pi, places=4)
        self.assertAlmostEqual(y, 2/math.pi, places=4)
        self.assertAlmostEqual(h, math.pi/2)

    def test_no_gap_bridging(self):
        s = Stream([(0, (1., 0.)), (100_000_000, (1., 0.))], 20_000_000)
        self.assertIsNone(integrate(s, None, 0, 100_000_000))
        self.assertIsNone(integrate(s, None, 1, 10_000_000))

    def test_truth_anchor_frame(self):
        q = [0., 0., math.sqrt(.5), math.sqrt(.5)]
        rows = [dict(stamp_ns=0, xyz=[5., 7., 0.], quat_xyzw=q),
                dict(stamp_ns=10, xyz=[5., 8., 0.], quat_xyzw=q)]
        x, y, h = reference(rows, [0, 10], 0, 10)
        self.assertAlmostEqual(x, 1.)
        self.assertAlmostEqual(y, 0.)
        self.assertAlmostEqual(h, 0.)

    def test_common_support(self):
        def row(a, bridge):
            return dict(kind="rolling", anchor_ns=a, horizon_ns=100000000,
                        truth=[0., 0., 0.], bridge=bridge,
                        wheel=[3., 0., 0.], wheel_gyro=[2., 0., 0.])
        a = [row(1, [1., 0., 0.]), row(2, [9., 0., 0.])]
        g = [row(1, [0., 0., 0.]), row(2, None)]
        r = summarize(pair(a, g))["rolling"]["100000000"]
        self.assertEqual(r["common_matched"], 1)
        self.assertEqual(r["common_support"]["ahrs"]["translation_rmse_m"], 1.)
        self.assertEqual(r["common_support"]["wheel"]["translation_rmse_m"], 3.)
        self.assertEqual(r["all_support"]["wheel"]["matched"], 2)


if __name__ == "__main__":
    unittest.main()
