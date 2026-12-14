"""Capture audit only; not an odometry gate or a force sensor model."""
import argparse
from collections import Counter
from itertools import groupby
import json
import math
from pathlib import Path
from statistics import median

FEET = {f'leg_{side}{i}' for side in 'lr' for i in range(1, 4)}

def measure(row):
    forces = row['floor_force_world_n']
    if row['state'] == 'no_floor_report' and forces == [] and row['points'] == []:
        return 'no_floor_contact', 0
    if row['state'] not in ('contact','contact_no_twist') or not forces or len(forces) != len(row['points']):
        return 'unknown', None
    if any(not f or len(f) != 3 or not all(math.isfinite(x) for x in f) for f in forces):
        return 'unknown', None
    z = math.fsum(f[2] for f in forces)
    return ('load', z) if z >= 0 else ('unexpected_sign', None)

def audit(rows):
    modes = Counter()
    live_loads = []
    missing = 0
    frames = 0
    p_tick, p_stamp, p_read = -1, -1, -1
    read_steps = []
    for tick, group in groupby(rows, key=lambda row: row['tick']):
        frame = list(group)
        timing = {(r['stamp_ns'], r['read_steady_ns']) for r in frame}
        if len(frame) != 6 or {r['leg'] for r in frame} != FEET or len(timing) != 1:
            raise ValueError(f'incomplete or non-synchronous six-foot frame: {tick}')
        ((stamp, read),) = timing
        if tick <= p_tick or stamp <= p_stamp or read <= p_read:
            raise ValueError(f'nonmonotonic acquisition: {tick}')
        if frames:
            read_steps.append(read - p_read)
        p_tick, p_stamp, p_read = tick, stamp, read
        values = [measure(r) for r in frame]
        modes.update(mode for mode, _ in values)
        if any(n is None for _,n in values):
            missing += 1
        elif any(mode == 'load' for mode,_ in values):
            live_loads.append(math.fsum(n for _,n in values))
        frames += 1
    if not frames:
        raise ValueError('empty capture')
    return dict(frames=frames, modes=dict(modes), frames_unknown=missing,
                total_z_n=dict(count=len(live_loads), median=median(live_loads) if live_loads else None),
                local_read_step_ns=dict(median=median(read_steps) if read_steps else None,
                                        max=max(read_steps, default=None)))

if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('tape', type=Path)
    p=cli.parse_args()
    with p.tape.open() as f:
        print(json.dumps(audit(map(json.loads,f)), indent=2, sort_keys=True))
