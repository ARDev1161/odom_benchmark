import unittest

from ridgeback_frozen_contact import associate, label_interval


class ContactAssociation(unittest.TestCase):
    def test_acquisition_label_is_open_left_and_requires_complete_grid(self):
        stamps = [2,4,6,8,10]
        labels = [True,False,None,False,True]
        self.assertIs(label_interval(stamps, labels, 2, 4, 2), False)
        self.assertIsNone(label_interval(stamps, labels, 2, 8, 2))
        self.assertIs(label_interval(stamps, labels, 4, 10, 2), True)
        self.assertIsNone(label_interval([2,8], [False,False], 2, 8, 2))

    def test_alarm_has_third_same_sign_vote_and_no_duplicate_vote(self):
        rows = [(100_000_000*i, 100_000_000*i-80_000_000, 100_000_000*i-2_000_000, v)
                for i, v in enumerate([.03,.03,.03,None,-.04,-.04,-.04], 1)]
        self.assertEqual([x[-1] for x in associate(rows, 0)],
                         [False,False,True,None,False,False,True])
