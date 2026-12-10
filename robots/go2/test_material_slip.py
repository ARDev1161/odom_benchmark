import unittest

from material_slip import score


def row(tick, *, speed=1., omega=1., state="contact", point=(0., 0., 0.), normal=(0., 0., 1.)):
    return dict(tick=tick, stamp_ns=tick*1_000_000, dt_ns=1_000_000, leg="lf",
                state=state, origin=(0.,0.,1.), linear=(speed,0.,0.), angular=(0.,omega,0.),
                points=[(point, normal)] if state == "contact" else [])


class MaterialSlipTest(unittest.TestCase):
    def analyze(self, rows):
        return score(rows, 0, windows=[("test", 0., 1.)])["test"]["lf"]

    def test_rolling_cancels_translation(self):
        m = self.analyze([row(1), row(2)])
        self.assertEqual(m["persistent_contact_ticks"], 1)
        self.assertEqual(m["persistent_speed_m_s"]["p95"], 0.)

    def test_gap_breaks_support(self):
        m = self.analyze([row(1), row(3)])
        self.assertEqual(m["observed_contact_ticks"], 2)
        self.assertEqual(m["persistent_contact_ticks"], 0)
        self.assertIsNone(m["persistent_speed_m_s"])

    def test_sliding_is_not_zero(self):
        m = self.analyze([row(1, omega=0.), row(2, omega=0.)])
        self.assertEqual(m["persistent_speed_m_s"]["p95"], 1.)
        self.assertEqual(m["persistent_ticks_above_0_05_m_s"], 1)

    def test_invalid_contact_is_not_no_contact(self):
        m = self.analyze([row(1), row(2, normal=(1., 0., 0.)), row(3)])
        self.assertEqual(m["observed_contact_ticks"], 3)
        self.assertEqual(m["ambiguous_contact_ticks"], 1)
        self.assertEqual(m["no_floor_report_ticks"], 0)
        self.assertEqual(m["persistent_contact_ticks"], 0)

    def test_step_stamp_mismatch_breaks_connection(self):
        a, b = row(1), row(2)
        b["stamp_ns"] += 1
        self.assertEqual(self.analyze([a,b])["persistent_contact_ticks"], 0)

    def test_contact_manifold_is_not_averaged(self):
        a, b = row(1), row(2)
        b["points"].append(((0.,0.,.02), (0.,0.,-1.)))
        m = self.analyze([a,b])
        self.assertEqual(m["multi_point_ticks"], 1)
        self.assertEqual(m["persistent_contact_ticks"], 1)
        self.assertAlmostEqual(m["persistent_speed_m_s"]["p95"], .02)

    def test_duplicate_foot_tick_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "not strictly increasing"):
            self.analyze([row(1),row(1)])
