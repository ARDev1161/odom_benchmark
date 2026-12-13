"""Compare offline publication masks, not delayed or revised estimator outputs."""
import argparse
import csv
from hashlib import sha256
import itertools
import json
from pathlib import Path
from zipfile import ZipFile

MS = 1_000_000
PERIOD = 20*MS
CORE_PIN = 'db342075f18622782e7d81c15d06bf6eef229229'
CAPTURE_PIN = '7df1824fe22c8d68d8b3b848eeb20fe8743cbdb7'
CORE = '311a555e112505304b5de29f195962b1dbc1fe7d52b3cfb6aa4ddac364647ac6'
CAPTURES = {
    'control': (16668390338,'d8b6b7dc5d0d3a2157b474d770d15141ee5ddb2d8e7306de105dd4c89677fd7c'),
    'pulse': (16668270791,'c787284bf8a60dc7bb21b94598032c05078058c63aea75354846db16012c640b')
}
SCHEDULE = {'0ms': (0,), '15ms': (15,), '35ms': (35,), 'mixed35_5_15_0ms': (35,5,15,0)}


def eligibility(clock, verdicts):
    """Each verdict is (acquisition_ns, produced_xy, arrival_ns)."""
    times = [t for t, _, _ in verdicts]
    if clock != sorted(set(clock)) or len(times) != len(set(times)) or any(
            type(t) is not int or t < 0 or type(r) is not int or r < t or type(ok) is not bool
            for t, ok, r in verdicts):
        raise ValueError('noncausal or duplicate stamp/receipt')
    events = sorted(verdicts, key=lambda v: (v[2], v[0]))
    j = 0
    last = None
    positive = None
    result = {}
    for t in clock:
        while j < len(events) and events[j][2] <= t:
            event = events[j]
            if last is None or event[0] > last[0]:
                last = event
            if event[1] and (positive is None or event[0] > positive[0]):
                positive = event
            j += 1
        result[t] = {
            'same_tick': last is not None and last[0] == t and last[1],
            **{name+str(age): v is not None and v[1] and t-v[0] <= age*MS
               for name, v in [('verdict', last), ('silence', positive)] for age in (40,60)}
        }
    return result


def verified_zip(path, digest):
    assert sha256(path.read_bytes()).hexdigest() == digest
    z = ZipFile(path)
    assert z.testzip() is None and len(z.namelist()) == len(set(z.namelist()))
    return z


def report():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('core', type=Path)
    parser.add_argument('capture_dir', type=Path)
    args = parser.parse_args()
    timelines = {}
    with verified_zip(args.core, CORE) as core_zip:
        source = json.loads(core_zip.read('physical-core.json'))
        assert source['capture_commit'] == CAPTURE_PIN and source['core_commit'] == CORE_PIN
        for arm, (artifact, digest) in CAPTURES.items():
            with verified_zip(args.capture_dir/f'{artifact}.zip', digest) as z:
                manifest = {name: h for h,name in (row.split() for row in z.read('SHA256SUMS').decode().splitlines())}
                for file in ('predictions.jsonl', 'pulse_schedule.txt', 'capture-commit.txt'):
                    assert manifest[file] == sha256(z.read(file)).hexdigest()
                assert z.read('capture-commit.txt').decode().strip() == CAPTURE_PIN
                trigger = int(z.read('pulse_schedule.txt').split()[0])
                predictions = [json.loads(r) for r in z.read('predictions.jsonl').splitlines()]
            assert len({r['stamp_ns'] for r in predictions}) == len(predictions)
            status = {r['stamp_ns']: r['velocity_m_s'] is not None for r in predictions}
            meta = source['arms'][arm]
            assert meta['artifact_id'] == artifact
            data = core_zip.read(f'{arm}/events.csv')
            assert sha256(data).hexdigest() == meta['events_sha256']
            rows = list(csv.DictReader(data.decode().splitlines()))
            clock = [int(r['stamp_ns']) for r in rows if r['source'] == 'clock']
            assert all(b-a == PERIOD for a,b in zip(clock,clock[1:]))
            accepted = [int(r['stamp_ns']) for r in rows if r['source'] == 'contact']
            assert accepted == [t for t in clock if status[t]]
            out = {}
            for label, delays in SCHEDULE.items():
                tape = [(t,status[t],t+delays[(t//PERIOD)%len(delays)]*MS) for t in clock]
                out[label] = eligibility(clock, tape)
            for backend in ('mherb_ekf','mherb_ukf'):
                summary = json.loads(core_zip.read(f'{arm}/{backend}.json'))
                src = summary['sources']['contact']
                assert src['accepted'] == src['attempted'] == len(accepted)
                poses = [json.loads(line) for line in core_zip.read(f'{arm}/{backend}.jsonl').splitlines()]
                assert [r['stamp_ns'] for r in poses] == clock
                timelines[(arm, backend)] = (trigger, poses, out)
    # Physical support windows are scoring only and are not used in any mask.
    physical = source['physical']['pulse']
    air_start, air_end, contact = [physical[k] for k in ('airborne_start_ns','airborne_last_ns','recontact_ns')]
    scored = {}
    for (arm, backend), (origin, poses, all_masks) in timelines.items():
        checked = [r for r in poses if -200*MS <= r['stamp_ns']-origin <= 700*MS]
        baseline = [r for r in checked if r['valid']]
        keys = ('same_tick','verdict40','verdict60','silence40','silence60')
        def metrics(kept):
            relative = [r['stamp_ns']-origin for r in kept]
            seq = set(relative)
            flying = [t for t in relative if air_start <= t <= air_end]
            resume = next((t-contact for t in relative if t >= contact),None)
            max_absent = max((len(list(g)) for key,g in itertools.groupby(checked,
                             key=lambda row: row['stamp_ns']-origin not in seq) if key),default=0)
            return {'valid':len(relative),'matched_air_window_valid':len(flying),
                    'matched_air_window_stamps_ns':flying,'resume_after_contact_ns':resume,
                    'longest_invalid_run_on_output_grid_ns':max_absent*PERIOD,
                    'baseline_valid_ticks_withheld':len(baseline)-len(relative)}
        item = {'baseline': metrics(baseline),'modeled':{}}
        for label, mask in all_masks.items():
            item['modeled'][label] = {key:metrics([r for r in baseline if mask[r['stamp_ns']][key]])
                                      for key in keys}
        scored.setdefault(arm,{})[backend]=item
    print(json.dumps({'scope':'offline publication mask, not causal fusion or hardware',
          'core_sha256':CORE,'captures':CAPTURES,'period_ns':PERIOD,'delays_ms':SCHEDULE,
          'score_window_ns':[-200*MS,700*MS],'score_by_arm':scored},indent=2,sort_keys=True))


if __name__ == '__main__':
    report()
