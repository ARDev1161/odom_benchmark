"""Tests for diagnostic-only Go2 contact plumbing."""
import unittest
from xml.etree import ElementTree as ET
from contact_probe import LEGS, add_sensors, align

def model():
    root=ET.fromstring('<sdf><model name="go2"><plugin name="unchanged"/></model></sdf>')
    for leg in LEGS:
        link=ET.SubElement(root.find("model"),"link",name=f"{leg}_lower_leg_link")
        col=ET.SubElement(link,"collision",name=f"{leg}_lower_leg_link_fixed_joint_lump__{leg}_foot_link_collision")
        ET.SubElement(ET.SubElement(col,"geometry"),"sphere")
    return root

class ContactTests(unittest.TestCase):
    def test_only_add_sensors_to_actual_foot_collisions(self):
        robot=model()
        before=ET.tostring(robot)
        spec=add_sensors(robot)
        self.assertEqual(set(spec),set(LEGS))
        for leg,data in spec.items():
            link=robot.find(".//link[@name='%s']"%data["link"])
            sensor=link.find("sensor")
            self.assertEqual(sensor.findtext("contact/collision"),data["collision"])
            self.assertEqual(sensor.findtext("topic"),f"/m11_go2_contact/{leg}")
            self.assertEqual(sensor.findtext("contact/topic"),f"/m11_go2_contact/{leg}")
            link.remove(sensor)
        self.assertEqual(ET.tostring(robot),before)

    def test_ambiguous_collision_fails_closed(self):
        robot=model()
        link=robot.find(".//link")
        col=ET.SubElement(link,"collision",name="lf_foot_link_collision")
        ET.SubElement(ET.SubElement(col,"geometry"),"sphere")
        with self.assertRaisesRegex(ValueError,"lf"):
            add_sensors(robot)

    def test_alignment_is_causal_and_missing_is_not_contact_false(self):
        events=[{"stamp_ns":100_000_000,"leg":"lf","floor_pairs":1},
                {"stamp_ns":300_000_000,"leg":"rf","floor_pairs":1}]
        imu=[{"stamp_ns":98_000_000},{"stamp_ns":102_000_000},{"stamp_ns":299_000_000}]
        joints=[{"stamp_ns":90_000_000},{"stamp_ns":310_000_000}]
        a,b=align(events,imu,joints)
        self.assertEqual(a["imu_age_ns"],2_000_000)
        self.assertEqual(a["joints_age_ns"],10_000_000)
        self.assertEqual(b["imu_age_ns"],1_000_000)
        self.assertIsNone(b["joints_age_ns"])
        self.assertEqual(len((a,b)),len(events))
