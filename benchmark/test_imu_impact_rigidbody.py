import importlib.util
import unittest
from imu_impact_rigidbody import CASES, compare, simulate

@unittest.skipUnless(
    all(importlib.util.find_spec(pkg) for pkg in ('pybullet', 'numpy')),
    'optional physics dependencies are not installed',
)
class RigidBodyImpact(unittest.TestCase):
    def test_sensor_capture_keeps_evaluation_fields_out(self):
        sensor, truth = simulate('stationary_side_push_fast')
        self.assertEqual(set(sensor), {'frame', 'imu', 'wheels'})
        self.assertGreater(truth['peak_contact_n'], 1.)
        self.assertLess(truth['pre_speed_mps'], .01)
        self.assertLess(truth['delta_v_mps'][1], -.04)
        self.assertGreater(len(sensor['imu']), 500)
        self.assertGreater(len(sensor['wheels']), 250)

    def test_cli_report_accounts_for_every_physical_trial(self):
        report = compare()
        truth = report['truth']
        self.assertEqual(set(truth), set(CASES))
        self.assertTrue(all(row['onset_s'] is not None for row in truth.values() if row['is_impact']))
        self.assertLess(truth['front_barrier']['delta_v_mps'][0], -.04)
        self.assertFalse(truth['floor_ridge']['is_impact'])
        self.assertGreater(truth['floor_ridge']['peak_contact_n'], 1.)
        self.assertEqual(truth['brake_step']['peak_contact_n'], 0.)
        self.assertGreater(truth['brake_step']['speed_at_1_499_mps'], .3)
        self.assertLess(truth['brake_step']['speed_at_2_mps'], .05)
        self.assertGreater(abs(truth['turn']['yaw_change_rad_1_499_to_3']), .15)
        for mode in report['modes'].values():
            self.assertEqual(set(mode['cases']), set(truth))
            self.assertEqual(mode['misses'], sum(
                row['is_impact'] and not mode['cases'][name]['detected'] for name, row in truth.items()))
            self.assertEqual(mode['false_alarms'], sum(
                sum(e['label'] == 'probable_impact' for e in result['events']) - int(result['detected'])
                for result in mode['cases'].values()))
