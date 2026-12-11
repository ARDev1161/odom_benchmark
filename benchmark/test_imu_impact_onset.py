import unittest

from imu_impact import Sample, Wheel
from imu_impact_onset import detect


def pulse(axis=1, clipped=None, gap=None):
    out = []
    for i in range(30):
        value = 8. if 8 <= i <= 10 else (-8. if 11 <= i <= 13 else 0.)
        force = [0., 0., 9.80665]
        force[axis] += value
        if i != gap:
            out.append(Sample(i / 200., tuple(force), (0., 0., -9.80665), i == clipped))
    return out


class OnsetTest(unittest.TestCase):
    def test_catches_first_lobe_without_future(self):
        samples = pulse()
        events = detect(samples)
        self.assertEqual(len(events), 1)
        e = events[0]
        self.assertEqual(e.label, 'probable_impact')
        self.assertAlmostEqual(e.delta_v[1], .12)
        self.assertEqual(detect(samples[:11]), events)
        self.assertGreaterEqual(e.ready_s, e.start_s)

    def test_clipping_or_gap_invalidates_initial_lobe(self):
        for stream in (pulse(clipped=9), pulse(gap=9)):
            self.assertFalse(any(e.label == 'probable_impact' for e in detect(stream)))

    def test_vertical_not_contact(self):
        self.assertEqual(detect(pulse(axis=2)), [])

    def test_stationary_side_has_no_wheel_motion_requirement(self):
        wheels = [Wheel(i/100., 0.) for i in range(15)]
        self.assertEqual(detect(pulse(), wheels, 'imu_wheels')[0].label, 'probable_impact')
        self.assertEqual(detect(pulse(), [], 'imu_wheels')[0].label, 'uncertain')
        # At the emitted ready time, neither future encoders nor future IMU samples are needed.
        e = detect(pulse(), wheels, 'imu_wheels')[0]
        self.assertEqual(detect([s for s in pulse() if s.t <= e.ready_s],
                                [w for w in wheels if w.t <= e.ready_s], 'imu_wheels'), [e])

    def test_correlated_deceleration_can_veto_but_not_before_wheels_arrive(self):
        imu = [Sample(s.t, (-s.force[0], *s.force[1:]), s.gravity, s.clipped)
               for s in pulse(axis=0)]
        wheels = [Wheel(.030, .50), Wheel(.053, .38)]
        verdict, = detect(imu, wheels, 'imu_wheels')
        self.assertEqual(verdict.label, 'braking')
        self.assertEqual(verdict.ready_s, .053)
        self.assertEqual(detect(imu[:11], wheels[:1], 'imu_wheels'), [])
        self.assertEqual(detect(imu, wheels[:1], 'imu_wheels')[0].label, 'uncertain')
        self.assertEqual(detect(imu)[0].label, 'probable_impact')
