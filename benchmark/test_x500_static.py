import unittest
from xml.etree import ElementTree as ET
from x500_static import build_world, characterize, compare

SRC = '<sdf><model name="x500_base"><link name="base_link"><sensor name="imu_sensor" type="imu"><update_rate>250</update_rate><imu><angular_velocity><x><noise type="gaussian"><stddev>.001</stddev></noise></x></angular_velocity></imu></sensor></link></model></sdf>'

def session(offset=0., shift=0):
    return [{"stamp_ns": n*4_000_000+shift,
             "gyro": [offset+(n%11-5)*1e-5, 0., 0.],
             "accel":[0., 0., 9.8]} for n in range(3001)]

class StaticTest(unittest.TestCase):
    def test_world_copies_sensor_noise_but_no_controls(self):
        world=ET.fromstring(build_world(SRC))
        self.assertEqual(world.findtext(".//model/static"), "true")
        self.assertEqual(world.findtext(".//sensor/update_rate"), "250")
        self.assertEqual(world.findtext(".//noise/stddev"), ".001")
        self.assertEqual(world.findtext(".//sensor/topic"), "/x500_stationary/imu")
        self.assertEqual(len(world.findall(".//plugin")), 2)
    def test_identical_noise_at_different_timestamps_is_not_independence(self):
        report = compare([characterize(session()), characterize(session(shift=5_000_000))])
        self.assertFalse(report["distinct_gyro_traces"])
        self.assertFalse(report["calibrated_prior"])
        self.assertTrue(compare([characterize(session()), characterize(session(1e-4))])["distinct_gyro_traces"])
    def test_reject_clock_drop_and_motion_instead_of_hiding_them(self):
        rows=session()
        with self.assertRaisesRegex(ValueError,"gap"):
            characterize(rows[:750]+rows[780:])
        rows[800]["accel"]=[0,0,11.]
        with self.assertRaisesRegex(ValueError,"stationary"):
            characterize(rows)
