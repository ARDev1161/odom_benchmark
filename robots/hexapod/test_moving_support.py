import unittest

from physical_unloading import moving_trigger, phase_pulse_window


class MovingSupportTest(unittest.TestCase):
    def test_keeps_standing_schedule_and_only_fires_in_configured_phase(self):
        self.assertEqual(phase_pulse_window("stand", "stand", 50), (800000050, 900000050))
        self.assertIsNone(phase_pulse_window("stand", "reverse", 50))
        self.assertEqual(phase_pulse_window("reverse", "reverse", 50), (2000000050, 2100000050))
        with self.assertRaises(ValueError):
            phase_pulse_window("stand", "typo", 50)

    def test_measured_motion_not_command_and_no_scoring_outside_phase(self):
        trigger = 2_000_000_000
        truth = [(t*1_000_000, t/10_000, 0) for t in range(1550, 2001, 10)]
        self.assertAlmostEqual(moving_trigger([0, 5_000_000_000], trigger, trigger+100_000_000, truth), .03)
        for bad_end, bad_truth in ((trigger+500_000_000, truth),
                                  (5_000_000_000, [(t,0,0) for t,_,_ in truth]),
                                  (5_000_000_000, truth[::10])):
            with self.assertRaises(ValueError):
                moving_trigger([0,bad_end], trigger, trigger+100_000_000, bad_truth)
