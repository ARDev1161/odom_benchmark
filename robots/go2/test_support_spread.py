import unittest
from support_spread import alarm, persistent_labels, score

class SupportSpreadTests(unittest.TestCase):
    def test_planar_threshold_and_unknown(self):
        self.assertIsNone(alarm({'lf': [0, 0, 2]}))
        self.assertFalse(alarm({'lf': [0, 0, 2], 'rf': [0.05, 0, -2]}))
        self.assertTrue(alarm({'lf': [0, 0, 0], 'rf': [0.051, 0, 0]}))

    def test_unknown_is_not_a_nonslip_label(self):
        row = {'stamp_ns': 2, 'per_foot': {'lf': [0, 0, 0], 'rf': [0.08, 0, 0]},
               'candidates': {'fresh_two': [0.04, 0, 0]}}
        c = score([row], {(2, 'lf'): .08, (3, 'rf'): 0}, 0, [('turn', 0, 1)])['turn']
        self.assertEqual((c['eligible'], c['flagged'], c['missing_label'], c['tp'], c['fp']),
                         (1, 1, 1, 0, 0))

    def test_one_slipping_admitted_foot_is_enough(self):
        row = {'stamp_ns': 2, 'per_foot': {'lf': [0, 0, 0], 'rf': [0, 0, 0]},
               'candidates': {'fresh_two': [0, 0, 0]}}
        c = score([row], {(2, 'lf'): .08, (2, 'rf'): 0}, 0, [('turn', 0, 1)])['turn']
        self.assertEqual((c['fn'], c['tn'], c['missing_label']), (1, 0, 0))

    def test_material_label_requires_consecutive_contact_ticks(self):
        row = dict(leg='lf', tick=1, stamp_ns=1, dt_ns=1, state='contact',
                   origin=[0, 0, 0], linear=[.08, 0, 0], angular=[0, 0, 0],
                   points=[[[0, 0, 0], [0, 0, 1]]])
        rows = [row, dict(row, tick=2, stamp_ns=2, state='no_floor_report'),
                dict(row, tick=3, stamp_ns=3), dict(row, tick=4, stamp_ns=4)]
        self.assertEqual(persistent_labels(rows), {(4, 'lf'): .08})
