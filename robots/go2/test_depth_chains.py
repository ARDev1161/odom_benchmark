import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from depth_chains import chain_updates, score_chains


def fit(x=0., y=0., heading=0., axes=(1,1,1,1,1,1)):
    return np.array([x,y,0.]), Rotation.from_rotvec([0,0,heading]), np.asarray(axes,bool)


class ChainTest(unittest.TestCase):
    def test_turn_translates_next_increment_in_rotated_frame(self):
        stamps=np.arange(3,dtype=np.int64)*100_000_000
        w, reason=chain_updates(stamps,[fit(1,0,np.pi/2),fit(1)],"planar")
        self.assertFalse(reason)
        self.assertEqual(w[0]["start"],0)
        np.testing.assert_allclose(w[0]["xyz"],[[0,0,0],[1,0,0],[1,1,0]],atol=1e-12)

    def test_gap_and_rejected_axis_reset_instead_of_bridge(self):
        stamps=np.array([0,100,300,400,500,600])*1_000_000
        f=[fit(x=1),fit(x=20),fit(x=1),fit(x=50,axes=(1,0,1,1,1,1)),fit(x=1)]
        w,reasons=chain_updates(stamps,f,"planar")
        self.assertEqual(reasons,{"time_gap":1,"unsupported":1})
        self.assertEqual([(c["start"],len(c["xyz"])) for c in w],[(0,2),(2,2),(4,2)])
        self.assertEqual([c["xyz"][-1][0] for c in w],[1,1,1])

    def test_scoring_is_relative_and_zero_baseline_uses_same_frames(self):
        stamps=np.arange(3,dtype=np.int64)*100_000_000
        w,_=chain_updates(stamps,[fit(x=1),fit(x=1)],"full")
        truth=Rotation.from_euler('z',np.pi/2)
        pos=truth.apply([[0,0,0],[1,0,0],[2,0,0]])+np.array([11,22,3])
        ori=Rotation.from_quat(np.tile(truth.as_quat(),(3,1)))
        out=score_chains(stamps,w,pos,ori,"full")
        self.assertAlmostEqual(out["xy_rmse_m"],0.)
        self.assertAlmostEqual(out["xy_zero_rmse_m"],np.sqrt(2.5))
        self.assertEqual(out["scored_updates"],2)


    def test_planar_reference_accepts_a_batch_and_empty_chain_is_unavailable(self):
        stamps=np.arange(3,dtype=np.int64)*100_000_000
        pos=np.array([[0.,0.,0.],[1.,0.,0.],[2.,0.,0.]])
        ori=Rotation.identity(3)
        segments,_=chain_updates(stamps,[fit(x=1),fit(x=1)],"planar")
        self.assertEqual(score_chains(stamps,segments,pos,ori,"planar")["xy_rmse_m"],0.)
        empty=score_chains(stamps,[],pos,ori,"planar")
        self.assertIsNone(empty["xy_rmse_m"])
        self.assertEqual(empty["longest_gap_ms"],200.)
