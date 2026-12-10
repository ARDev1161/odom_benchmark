import unittest
from types import SimpleNamespace
from fault_support import Fault, calc, WINDOW

class FaultTests(unittest.TestCase):
    def test_fault_is_bounded_and_restored(self):
        m=SimpleNamespace(npair=0,geom_contype=[1,2,4],geom_conaffinity=[3,5,6],
                          geom_friction=[[1.,.1,.1],[1.,.1,.1],[1.,.1,.1]])
        f=Fault("left_unloaded",m,0,1,2)
        f.update(4000)
        self.assertEqual(m.geom_contype,[1,0,4])
        self.assertEqual(m.geom_conaffinity,[3,0,6])
        f.update(4250)
        self.assertEqual(m.geom_contype,[1,2,4])
        self.assertEqual(m.geom_conaffinity,[3,5,6])
        f=Fault("both_low_traction",m,0,1,2)
        f.update(4000)
        self.assertEqual(m.geom_friction,[[.002]*3]*3)
        f.update(4250)
        self.assertEqual(m.geom_friction,[[1.,.1,.1]]*3)
    def test_no_oracle_in_disagreement_gate(self):
        stamps=[3_999_000_000+i*1_000_000 for i in range(3)]
        estimated=[dict(stamp_ns=t,articulated_xyz_m_s=[.4,0.,0.],left_right_delta_m_s=0.01)
                   for t in stamps]
        truth=[dict(stamp_ns=t,position=[0.,0.,0.],quat_wxyz=[1.,0.,0.,0.]) for t in stamps]
        loaded=dict(normal_load_n=100.,max_slip_m_s=.3)
        support=[dict(stamp_ns=t,left=loaded,right=loaded) for t in stamps]
        self.assertEqual(calc(estimated,truth,support,"both_low_traction",min_rows=1)["fault"]["harmful_accepted"],1)
        estimated[1]["left_right_delta_m_s"]=.25
        self.assertEqual(calc(estimated,truth,support,"both_low_traction",min_rows=1)["fault"]["harmful_accepted"],0)
    def test_fixture_requires_achieved_fault(self):
        stamps=[3_999_000_000+i*1_000_000 for i in range(3)]
        e=[dict(stamp_ns=t,articulated_xyz_m_s=None,left_right_delta_m_s=None) for t in stamps]
        truth=[dict(stamp_ns=t,position=[0.,0.,0.],quat_wxyz=[1.,0.,0.,0.]) for t in stamps]
        ok=dict(normal_load_n=100.,max_slip_m_s=0.)
        support=[dict(stamp_ns=t,left=ok,right=ok) for t in stamps]
        with self.assertRaisesRegex(ValueError,"target"):
            calc(e,truth,support,"left_unloaded",min_rows=1)
