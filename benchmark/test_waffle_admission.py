import unittest
from waffle_admission import verify

RAW='stamp_ns,kind,v0,v1\n'+''.join(f'{i},{k},0,0\n' for i in range(1,6) for k in ('wheel','imu','clock'))
NO=[dict(start_ns=10,stamp_ns=20,reason='tracking')]
OK=[dict(start_ns=10,stamp_ns=20,reason='ok',vx=1.,vy=2.)]

class Audit(unittest.TestCase):
    def test_zero_flow_is_evidence(self):
        self.assertEqual(verify(RAW.splitlines(),NO)['counts']['flow'],0)
    def test_requires_all_real_samples(self):
        with self.assertRaises(ValueError): verify(RAW.splitlines(),OK)
    def test_acceptance_identity(self):
        self.assertEqual(verify((RAW+'20,flow,1,2\n').splitlines(),OK)['counts']['flow'],1)
        with self.assertRaises(ValueError): verify((RAW+'20,flow,2,1\n').splitlines(),OK)
        with self.assertRaises(ValueError): verify((RAW+'20,flow,1,2\n').splitlines(),NO)
    def test_rejects_duplicate_or_missing_sensor(self):
        with self.assertRaises(ValueError): verify((RAW+'5,imu,0,0\n').splitlines(),NO)
        with self.assertRaises(ValueError): verify(RAW.splitlines()[:-1],NO)
    def test_pairs_disjoint(self):
        with self.assertRaises(ValueError): verify(RAW.splitlines(),NO*2)
