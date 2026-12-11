"""Paired physics evaluation of the frozen full-window versus 15-ms onset diagnostic."""
import argparse
import json
import math
import random
from contextlib import contextmanager
from dataclasses import asdict

import imu_impact
import imu_impact_onset
import imu_impact_rigidbody as physics


# Independent simulation trajectories (not just new IMU phases). Do not tune on this set.
HOLDOUT = {
    'side_low_grip': ('push', .42, {'floor_friction': .35}),
    'side_high_grip': ('push', .74, {'floor_friction': 1.25}),
    'front_low_grip': ('push_x', .55, {'floor_friction': .35}),
    'front_moving_slow': ('wall', 0., {'drive_speed': .40}),
    'front_moving_fast': ('wall', 0., {'drive_speed': .78}),
    'hard_brake_grippy': ('brake_step', 0., {'drive_speed': .75, 'motor_force': 1.9}),
    'ramp_brake_low_grip': ('brake_ramp', 0., {'floor_friction': .35}),
    'quick_skid_turn': ('turn', 0., {'turn_duration': .06, 'motor_force': 1.9}),
    'tall_floor_ridge': ('ridge', 0., {'ridge_height': .019}),
    'steady_faster': ('straight', 0., {'drive_speed': .79}),
}
CALIBRATION = {k: (*case, {}) for k, case in physics.CASES.items()}


@contextmanager
def sample_case(case, phase, seed=None, *, command_sink=None):
    import pybullet as pb
    kind, strength, params = case
    if pb.isConnected():
        raise RuntimeError('run the benchmark in its own process')
    states = []
    pb.connect(pb.DIRECT)
    try:
        rng = random.Random(seed)
        wheel_phase = 3 if seed is None else rng.randrange(1, 10)
        recording, truth = physics._record(pb, kind, strength, phase, **params,
                                           wheel_phase=wheel_phase, states_sink=states,
                                           command_sink=command_sink)
        if seed is not None:
            bias = tuple(rng.uniform(-.07, .07) for _ in range(3))
            for row in recording['imu']:
                row['force'] = tuple(a + b + rng.gauss(0., .12)
                                     for a, b in zip(row['force'], bias))
        yield recording, truth, states, pb
    finally:
        pb.disconnect()


def read_delta(pb, states, start, end):
    a = round(start / physics.DT) - 1
    b = round(end / physics.DT) - 1
    _, attitude, u = states[a]
    _, _, v = states[b]
    return physics.relative(pb, attitude, tuple(y-x for x, y in zip(u, v)))


def score(events, truth, onset_gt=None):
    alarms = [e for e in events if e.label == 'probable_impact']
    contact = truth['onset_s']
    hit = next((e for e in alarms if truth['is_impact'] and contact is not None
                and 0 <= e.start_s - contact <= .040), None)
    stats = {'hit': hit is not None, 'false': len(alarms) - int(hit is not None),
             'events': [asdict(e) for e in events]}
    if hit:
        early = onset_gt(hit) if onset_gt else None
        stats.update(latency_ms=1000*(hit.ready_s - contact),
                     planar_amplitude_mps=math.hypot(*hit.delta_v[:2]),
                     planar_truth_40ms_mps=math.hypot(*truth['delta_v_mps'][:2]))
        if early is not None:
            stats.update(planar_truth_same_window_mps=math.hypot(*early[:2]),
                         planar_error_same_window_mps=math.hypot(hit.delta_v[0]-early[0],
                                                                  hit.delta_v[1]-early[1]))
    return stats


def evaluate(suite, phases=range(5)):
    cases = CALIBRATION if suite == 'calibration' else HOLDOUT
    report = {'suite': suite, 'cases': {}}
    for i, (name, case) in enumerate(cases.items()):
        for phase in phases:
            seed = None if suite == 'calibration' else 21709 + i  # same noise/encoder phase per case
            with sample_case(case, phase, seed) as (recording, truth, states, pb):
                if case[0] in ('wall', 'push', 'push_x', 'ridge') and truth['onset_s'] is None:
                    raise RuntimeError(f'physical contact missing: {name}')
                imu = [imu_impact.Sample(**s) for s in recording['imu']]
                wheels = [imu_impact.Wheel(**w) for w in recording['wheels']]
                index = {s.t: k for k, s in enumerate(imu)}
                def same_window(e):
                    k = index[e.start_s]
                    return read_delta(pb, states, imu[k-1].t,
                                      imu[k+imu_impact_onset.WINDOW_INTERVALS-1].t)
                row = {'truth': truth}
                for mode in ('imu_only', 'imu_wheels'):
                    row[mode] = {
                        'full': score(imu_impact.detect(imu, wheels, mode), truth),
                        'onset': score(imu_impact_onset.detect(imu, wheels, mode), truth, same_window),
                    }
                report['cases'][f'{name}@{phase}ms'] = row
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('suite', choices=['calibration', 'holdout'])
    args = p.parse_args()
    print(json.dumps(evaluate(args.suite), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
