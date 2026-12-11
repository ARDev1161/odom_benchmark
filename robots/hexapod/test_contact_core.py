import unittest

from contact_core import build_events, summarize


class ContactCoreTest(unittest.TestCase):
    def test_sensor_separation_and_no_fabricated_angular_or_vertical_fk(self):
        rows = {20_000_000: {"gyro_z_rad_s": 0.125, "velocity_m_s": [0.2, -0.3, 4.]},
                40_000_000: {"gyro_z_rad_s": 0.25, "velocity_m_s": None}}
        events = list(build_events(rows, (20_000_000, 60_000_000)))
        self.assertEqual(events, [
            (20_000_000, "imu", "gyro_z", 0, "", "", 0.125),
            (20_000_000, "contact", "contact_fk_xy", 0, 0.2, -0.3, ""),
            (20_000_000, "clock", "clock", 0, "", "", ""),
            (40_000_000, "imu", "gyro_z", 0, "", "", 0.25),
            (40_000_000, "clock", "clock", 0, "", "", ""),
        ])

    def test_gaps_are_counted_and_invalid_baseline_is_not_scored(self):
        t = [i * 20_000_000 for i in range(1, 5)]
        good = dict(valid=True, trajectory_gap=False, xyz=[0., 0., 0.],
                    quat_xyzw=[0., 0., 0., 1.], vy_observed=True)
        bad = dict(valid=False, trajectory_gap=False, vy_observed=False)
        f = {t[0]: good, t[1]: good, t[2]: bad, t[3]: good}
        gyro = {stamp: bad for stamp in t}
        truth = {stamp: (float(i), 0., 0.) for i, stamp in enumerate(t)}
        report = summarize(t, gyro, f, truth)
        self.assertEqual(report["contact_valid_ticks"], 3)
        self.assertEqual(report["longest_contact_invalid_gap_ns"], 20_000_000)
        self.assertEqual(report["paired_valid_core_ticks"], 0)
        self.assertIsNone(report["gyro_only_ate_m"])
        self.assertEqual(report["zero_common_scored_intervals"], 1)
        self.assertEqual(report["zero_ate_m"], 1.)
