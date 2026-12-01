import unittest

from aggregate_bridge import CAPTURES, aggregate, compare_capture, grouped


def row(anchor, vx, valid=True):
    return dict(kind="rolling", anchor_ns=anchor, horizon_ns=100000000,
                stamp_ns=anchor+100000000, valid=valid,
                reference=[0., 0.], wheel=[3., 0.], hold=[4., 0.],
                bridge=[vx, 0.], error_budget_m_s=10.)


class AggregateBridgeTest(unittest.TestCase):
    def test_paired_support(self):
        result = grouped(compare_capture(
            [row(1, 1.), row(2, 9.)], [row(1, 2.), row(2, 2., False)]))
        value = result["rolling"]["100000000"]
        self.assertEqual(value["requested"], 2)
        self.assertEqual(value["common_matched"], 1)
        self.assertEqual(value["common_support"]["ahrs"]["bridge_vector_rmse_m_s"], 1.)
        self.assertEqual(value["common_support"]["gyro_coast"]["bridge_vector_rmse_m_s"], 2.)
        self.assertGreater(value["all_support"]["ahrs"]["bridge_vector_rmse_m_s"], 6.)

    def test_missing_anchor_and_mismatched_reference(self):
        with self.assertRaises(ValueError):
            compare_capture([row(1, 1.)], [row(2, 1.)])
        different = row(1, 1.)
        different["reference"] = [1., 0.]
        with self.assertRaises(ValueError):
            compare_capture([row(1, 1.)], [different])

    def test_all_treatments_and_weighted_pool(self):
        captures = {name: ([row(1, 1.)], [row(1, 2.)]) for name in CAPTURES}
        captures["dry-0"] = ([row(1, 3.), row(2, 3.)],
                             [row(1, 2.), row(2, 2.)])
        result = aggregate(captures)
        value = result["pooled"]["rolling"]["100000000"]
        self.assertEqual(value["common_matched"], 7)
        self.assertAlmostEqual(value["common_support"]["ahrs"]["bridge_vector_rmse_m_s"],
                               (23/7)**0.5)
        self.assertEqual(result["treatments"]["dry"]["rolling"]["100000000"]["requested"], 3)
        del captures["low-0"]
        with self.assertRaises(ValueError):
            aggregate(captures)


if __name__ == "__main__":
    unittest.main()
