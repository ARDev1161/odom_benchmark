"""Simulation-only Hexapod FK regression checks."""
import unittest
from xml.etree import ElementTree as ET

import numpy as np

from contact_fk import axis_rotation, foot_velocity, stream, latest, parse_chain, estimates
from score_contact_fk import body_velocity, metrics


class TestContactFk(unittest.TestCase):
    def test_right_handed_joint_with_offset_and_gyro(self):
        chain = [("q", np.array([1., 0., 0.]), np.eye(3), np.array([0., 0., 1.])),
                 (None, np.array([1., 0., 0.]), np.eye(3), None)]
        got = foot_velocity(chain, {"q": (np.pi/2, 2.)}, np.array([0., 0., 3.]))
        np.testing.assert_allclose(got, [5., -3., 0.], atol=1e-12)

    def test_roll_uses_local_axis_and_rpy(self):
        model = ET.fromstring("""<robot><joint name="q" type="revolute">
          <origin xyz="0 0 0" rpy="0 0 1.5707963267948966"/>
          <parent link="body"/><child link="hinge"/><axis xyz="1 0 0"/></joint>
          <joint name="foot" type="fixed"><origin xyz="0 1 0"/>
          <parent link="hinge"/><child link="pad"/></joint></robot>""")
        chain = parse_chain(model, "body", "pad")
        got = foot_velocity(chain, {"q": (0., 1.)}, np.zeros(3))
        np.testing.assert_allclose(got, [0., 0., -1.], atol=1e-12)
        np.testing.assert_allclose(axis_rotation([0., 0., 1.], np.pi/2) @ [1., 0., 0.],
                                   [0., 1., 0.], atol=1e-12)

    def test_causal_age_and_empty_event(self):
        seq = stream([{"stamp_ns": 10, "positive": True}, {"stamp_ns": 12, "positive": False},
                      {"stamp_ns": 15, "positive": True}])
        self.assertIsNone(latest(seq, 9, 10))
        self.assertEqual(latest(seq, 11, 1)["stamp_ns"], 10)
        self.assertFalse(latest(seq, 12, 4)["positive"])
        self.assertIsNone(latest(seq, 14, 1))

    def test_regular_ticks_never_use_future_joints_and_require_two_positive_feet(self):
        legs = ("leg_l1", "leg_r1")
        chains = {leg: [("q", np.zeros(3), np.eye(3), np.array([0., 0., 1.])),
                        (None, np.array([1., 0., 0.]), np.eye(3), None)] for leg in legs}
        joints = [{"stamp_ns": t, "message": {"header": {"frame_id": "base_link"}, "name": ["q"],
                                              "position": [0.], "velocity": [dq]}}
                  for t, dq in [(18_000_000, 1.), (22_000_000, 1.5), (45_000_000, 0.)]]
        imu = [{"stamp_ns": 19_000_000, "message": {"header": {"frame_id": "base_link"},
                                                   "angular_velocity": dict(x=0., y=0., z=0.)}},
               {"stamp_ns": 39_000_000, "message": {"header": {"frame_id": "base_link"},
                                                   "angular_velocity": dict(x=0., y=0., z=0.)}}]
        contacts = [{"stamp_ns": 19_000_000, "leg": leg,
                     "pairs": [(f"Hexapod_Robot::{leg}_foot::{leg}_foot_collision_collision",
                                "ground_plane::link::collision", 1)]} for leg in legs]
        contacts.append({"stamp_ns": 38_000_000, "leg": legs[0], "pairs": []})
        a, b = list(estimates(chains, joints, imu, contacts))
        self.assertEqual(a["stamp_ns"], 20_000_000)
        self.assertEqual(a["joint_age_ns"], 2_000_000)
        np.testing.assert_allclose(a["velocity_m_s"], [0., -1., 0.], atol=1e-12)
        self.assertEqual(b["stamp_ns"], 40_000_000)
        self.assertIsNone(b["velocity_m_s"])

    def test_duplicate_stamp_rejected(self):
        with self.assertRaises(ValueError):
            stream([{"stamp_ns": 2}, {"stamp_ns": 2}])

    def test_reference_rotates_into_body_frame(self):
        got = body_velocity((0, np.zeros(3), None),
                            (20_000_000, None, np.array([0., 0., 2**-.5, 2**-.5])),
                            (40_000_000, np.array([.04, 0., 0.]), None))
        np.testing.assert_allclose(got, [0., -1., 0.], atol=1e-12)
        self.assertEqual(metrics([[0., 0., 0.]], [[0., -1., 0.]])["rmse_xy_m_s"], 1.)


if __name__ == "__main__":
    unittest.main()
