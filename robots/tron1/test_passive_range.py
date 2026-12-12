import math
import unittest

import passive_range as ranging


class PassiveRangeTest(unittest.TestCase):
    def test_projected_position_corrects_attitude_and_mount(self):
        a = .24
        q = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
        n, front = ranging.geometry("oblique")
        expected = .37
        distances = []
        for x, y, _ in ranging.MOUNTS:
            lever = n[0] * (x * math.cos(a) - y * math.sin(a)) + n[1] * (x * math.sin(a) + y * math.cos(a))
            incidence = n[0] * math.cos(a) + n[1] * math.sin(a)
            distances.append((front - lever - expected) / incidence)
        self.assertAlmostEqual(ranging.projected_position(q, distances, "oblique"), expected)
        self.assertIsNone(ranging.projected_position(q, [distances[0], -1], "oblique"))
        self.assertIsNone(ranging.projected_position(q, [distances[0], distances[1] + .1], "oblique"))

    def test_causal_comparison_abstains_after_invalid_ray(self):
        def reading(i, distances):
            return dict(stamp_ns=i*10_000_000, imu_quat_wxyz=[1, 0, 0, 0], range_m=distances)

        rays = [reading(0, [3, 3]), reading(1, [2.99, 2.99]), reading(2, [-1, 2.98]),
                reading(3, [2.97, 2.97]), reading(4, [2.96, 2.96])]
        wheels = [dict(stamp_ns=i*2_000_000, articulated_xyz_m_s=[0, 0, 0],
                       left_right_delta_m_s=0) for i in range(24)]
        decisions = ranging.compare(rays, wheels, "square")
        self.assertEqual([d["stamp_ns"] for d in decisions], [10_000_000, 40_000_000])
        self.assertAlmostEqual(decisions[0]["range_normal_m_s"], 1)
        self.assertTrue(decisions[0]["disagrees"])
        self.assertFalse(decisions[0]["baseline_dwell"])
        self.assertTrue(decisions[1]["baseline_dwell"])
        wheels[-1]["articulated_xyz_m_s"] = [99, 0, 0]
        self.assertEqual(decisions, ranging.compare(rays, wheels, "square"))
