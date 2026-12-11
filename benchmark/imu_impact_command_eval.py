"""Offline comparison of advisory command context vs a counterfactual hard veto."""
import argparse
from dataclasses import asdict
import json

import imu_impact
from imu_impact_command import Brake, context
import imu_impact_onset as onset
from imu_impact_onset_eval import CALIBRATION, HOLDOUT, sample_case, score
from imu_impact_rigidbody import DT


# Configs frozen before running the detector. The unbraked run places the
# simulated command relative to the wall; only the evaluator sees its contact.
PAIRS = (
    ('moderate', .66, .78, 1.7, 1, 41109),
    ('fast', .88, 1.12, 1.8, 2, 63319),
    ('low_grip', .73, .42, 1.95, 3, 79133),
)
MODES = ('imu_only', 'imu_wheels')


def compare(recording, truth, commands, brake_s):
    imu = [imu_impact.Sample(**s) for s in recording['imu']]
    wheels = [imu_impact.Wheel(**w) for w in recording['wheels']]
    feeds = {
        'immediate': [Brake(t, t, p, v) for t, p, v in commands],
        '12ms': [Brake(t, t + .012, p, v) for t, p, v in commands],
        'missing': [],
    }
    row = {'truth': truth, 'brake_s': brake_s, 'modes': {}}
    for mode in MODES:
        events = onset.detect(imu, wheels, mode)
        base = score(events, truth)
        hints = {}
        for name, stream in feeds.items():
            flags = [context(e, stream) for e in events]
            kept = [e for e, flag in zip(events, flags) if
                    flag != 'recent_brake' or e.label != 'probable_impact']
            filtered = score(kept, truth)
            filtered.pop('events')
            hints[name] = {'annotations': flags, 'veto_counterfactual': filtered}
        row['modes'][mode] = {'sensor_only': base, 'context': hints}
    return row


def evaluate():
    report = {}
    for suite, cases in [('calibration', CALIBRATION), ('holdout', HOLDOUT)]:
        for i, (name, case) in enumerate(cases.items()):
            for phase in range(5):
                cmds = []
                seed = None if suite == 'calibration' else 21709 + i
                with sample_case(case, phase, seed, command_sink=cmds) as (r, gt, _, pb):
                    report[f'{suite}/{name}@{phase}ms'] = compare(
                        r, gt, cmds, 1.5 if case[0] == 'brake_step' else None)

    for name, speed, friction, force, lead, seed in PAIRS:
        params = dict(drive_speed=speed, floor_friction=friction, motor_force=force)
        with sample_case(('wall', 0., params), 0, seed) as (_, gt, _, pb):
            if gt['onset_s'] is None:
                raise RuntimeError(f'no reference contact: {name}')
            tick = round(gt['onset_s'] / DT) - lead
        for phase in range(5):
            reference_commands = None
            for variant, kind in [('contact', 'wall'), ('control', 'brake_step')]:
                cmds = []
                case = (kind, 0., {**params, 'brake_tick': tick})
                with sample_case(case, phase, seed, command_sink=cmds) as (r, gt, _, pb):
                    if reference_commands is None:
                        reference_commands = cmds
                    elif cmds != reference_commands:
                        raise RuntimeError(f'unmatched commands: {name}/{phase}')
                    onset_s = gt['onset_s']
                    offset = None if onset_s is None else round(onset_s / DT) - tick
                    if variant == 'contact' and (offset is None or not 0 <= offset <= 15):
                        raise RuntimeError(f'expected brake + verified contact: {name}/{phase}: {offset}')
                    if variant == 'control' and onset_s is not None:
                        raise RuntimeError(f'unexpected control contact: {name}/{phase}')
                    report[f'paired/{name}/{variant}@{phase}ms'] = compare(r, gt, cmds, tick*DT)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    print(json.dumps(evaluate(), indent=2, allow_nan=False))
