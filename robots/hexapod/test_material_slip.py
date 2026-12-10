import unittest
from material_slip import material_speed, score, LEGS


class MaterialSlipTest(unittest.TestCase):
    def test_rotation_at_material_point_can_cancel_center_velocity(self):
        self.assertAlmostEqual(material_speed([0, 0, 1], [1, 0, 5],
            [0, 1, 0], [0, 0, 0], [0, 0, -1]), 0)
        self.assertAlmostEqual(material_speed([0, 0, 1], [0, 0, 0],
            [0, 1, 0], [0, 0, 0], [0, 0, 1]), 1)

    def test_invalid_normal_remains_unknown(self):
        self.assertIsNone(material_speed([0, 0, 1], [0, 0, 0],
            [0, 1, 0], [0, 0, 0], [1, 0, 0]))

    def test_multiple_points_count_as_one_and_missing_tick_breaks_persistence(self):
        rows = [dict(leg=LEGS[0], stamp_ns=t, tick=t, dt_ns=1, state="contact",
                     origin=[0, 0, 1], linear=[.06, 0, 0], angular=[0, 0, 0],
                     points=[[[0, 0, 0], [0, 0, 1]], [[1, 0, 0], [0, 0, 1]]])
                for t in (1, 2, 4, 5)]
        result = score(rows, {"reverse": (1, 6)})["reverse"][LEGS[0]]
        self.assertEqual(result["observed_contact_ticks"], 4)
        self.assertEqual(result["persistent_contact_ticks"], 2)
        self.assertEqual(result["persistent_ticks_above_0_05_m_s"], 2)
        self.assertEqual(result["multi_point_ticks"], 4)

    def test_contact_without_world_twist_is_not_zero_slip(self):
        r = dict(leg=LEGS[1], stamp_ns=1, tick=1, dt_ns=1,
                 state="contact_no_twist", points=[])
        result = score([r], {"reverse": (1, 2)})["reverse"][LEGS[1]]
        self.assertEqual(result["ambiguous_contact_ticks"], 1)
        self.assertIsNone(result["persistent_speed_m_s"])

class SlipSetupTest(unittest.TestCase):
    def test_only_experiment_is_given_an_instrumented_floor(self):
        from xml.etree import ElementTree as ET
        from material_setup import instrument_world
        text = """<!-- gz service --reqtype example -->\n<sdf><world name="empty"><model name="ground_plane"><static>true</static>
        <link name="link"><collision name="collision"><geometry><plane><normal>0 0 1</normal>
        </plane></geometry></collision></link></model></world></sdf>"""
        self.assertIsNone(ET.fromstring(instrument_world(text, False)).find(".//surface"))
        ode = ET.fromstring(instrument_world(text, True)).find(".//ode")
        self.assertEqual([ode.findtext("mu"), ode.findtext("mu2")], ["0.05", "0.05"])
        with self.assertRaisesRegex(ValueError, "stationary"):
            instrument_world(text.replace("0 0 1", "1 0 0"), True)
