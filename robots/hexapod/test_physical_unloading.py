import unittest
from physical_unloading import compare_native, scheduled_window

class PhysicalUnloadingTest(unittest.TestCase):
    def test_stamp_window_has_fixed_offset_and_duration(self):
        self.assertEqual(scheduled_window(50), (800_000_050, 900_000_050))

    def test_drive_requires_clearance_and_positive_recontact(self):
        def trial(support):
            rows=[]
            for tick in range(951):
                for leg in ("leg_l1","leg_l2","leg_l3","leg_r1","leg_r2","leg_r3"):
                    airborne= support and 300 <= tick < 450
                    rows.append(dict(stamp_ns=tick*1_000_000,leg=leg,
                                     state="no_floor_report" if airborne else "contact",
                                     clearance_m=.025 if airborne else -.001,
                                     force_n=520 if support and 250 <= tick < 350 else 0))
            return rows
        result=compare_native(trial(False),trial(True),250_000_000,250_000_000)
        self.assertGreaterEqual(result["pulse"]["max_airborne_ns"],100_000_000)
        self.assertEqual(result["control"]["max_airborne_ns"],0)
        with self.assertRaises(ValueError):
            compare_native(trial(False),trial(False),250_000_000,250_000_000)
        rows=trial(True)
        for row in rows:
            if row["clearance_m"] > 0:
                row["clearance_m"]=None
        with self.assertRaises(ValueError):
            compare_native(trial(False),rows,250_000_000,250_000_000)
