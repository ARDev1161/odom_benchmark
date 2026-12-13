import unittest
from moving_core import comparable_urdf, recovery_metrics


class MovingCoreTest(unittest.TestCase):
    def test_does_not_confuse_validity_lag_with_contact_gap(self):
        rows = {t*1_000_000: {"valid": t < 40 or t >= 380} for t in range(-200, 701, 20)}
        metric = recovery_metrics(rows, [20_000_000, 360_000_000, 380_000_000],
                                  23_000_000, 348_000_000, 353_000_000)
        self.assertEqual(metric["valid_ticks_during_airborne"], 0)
        self.assertEqual(metric["first_fk_delay_after_recontact_ns"], 7_000_000)
        self.assertEqual(metric["first_valid_delay_after_recontact_ns"], 27_000_000)
        self.assertEqual(metric["longest_invalid_on_grid_ns"], 340_000_000)


    def test_accepts_only_expected_pulse_switch(self):
        template = b"""<robot><link name='%s'/><gazebo><plugin name='m11::HexapodMaterialSlip'>
            <enable_pulse>%s</enable_pulse></plugin></gazebo></robot>"""
        control = comparable_urdf(template%(b"base",b"false"), "control")
        self.assertEqual(control,comparable_urdf(template%(b"base",b"true"),"pulse"))
        self.assertNotEqual(control,comparable_urdf(template%(b"other",b"true"),"pulse"))
        with self.assertRaises(ValueError):
            comparable_urdf(template%(b"base",b"false"),"pulse")
