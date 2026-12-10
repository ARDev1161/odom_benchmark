import unittest
from imu_delta import Monitor, DT_NS

class DiagnosticTests(unittest.TestCase):
    def test_compensation_and_sustained_disagreement(self):
        m = Monitor()
        for i in range(51):
            r = m.feed(i*DT_NS, 2., 2.*i*DT_NS*1e-9)
        self.assertAlmostEqual(r[0], 0.)
        self.assertFalse(r[1])
        for i in range(51, 112):
            r = m.feed(i*DT_NS, 2., .2)
        self.assertAlmostEqual(r[0], .2)
        self.assertTrue(r[1])
        self.assertEqual(m.feed(120*DT_NS, 2., .2), (None, None))

    def test_steady_common_mode_is_invisible(self):
        m = Monitor()
        for i in range(100):
            r = m.feed(i*DT_NS, 0., .4)
        self.assertAlmostEqual(r[0], 0.)
        self.assertFalse(r[1])

    def test_missing_input_resets_window(self):
        m = Monitor()
        for i in range(51):
            r = m.feed(i*DT_NS, 0., .4)
        self.assertFalse(r[1])
        self.assertEqual(m.feed(51*DT_NS, None, None), (None, None))
        self.assertEqual(m.feed(52*DT_NS, 0., .4), (None, None))
        with self.assertRaises(ValueError):
            m.feed(52*DT_NS, 0., .4)
