"""Exact X500 replay A/B: AVX2 scalar image loads vs optional masked gathers."""
import argparse
from hashlib import sha256
import io
import json
from pathlib import Path
import platform
import subprocess
import time
import zipfile

import numpy as np

import x500_depth_search_cache as search
from x500_depth_runtime_audit import frozen_temporal_functions, untimed

NATIVE_GAP_NS = 100_000_000
CADENCES_NS = (200_000_000, 400_000_000)
MASK_DELAY_NS = 750_000_000
MASK_WIDTH_NS = 350_000_000
DIGESTS = {
    "seed41": "d9787c935232034e27f8936428dbaf6d80bdb7acc9c7463896458343849ff11a",
    "seed87": "0a9eef2f50e97e79a61cb26e3818ce1c332d4f39f2d874bb99f38a863cbd9e76",
}


def gaps_from_phases(phases):
    if len(phases) != 3:
        raise ValueError("the frozen holdout requires exactly three command phases")
    starts = [int(p['post_command_ns']) for p in phases]
    ends = [int(p['end_ns']) for p in phases]
    if any(not 0 < s < e for s, e in zip(starts, ends)) or any(
            e >= n for e, n in zip(ends, starts[1:])):
        raise ValueError("invalid or overlapping phases")
    gaps = [(t+MASK_DELAY_NS, t+MASK_DELAY_NS+MASK_WIDTH_NS) for t in starts[:2]]
    if any(g[1] >= end for g, end in zip(gaps, ends)):
        raise ValueError("mask escapes its recorded phase")
    return gaps


def index_segments(stamps, masks=()):
    stamps = [int(k) for k in stamps]
    if any(t <= 0 for t in stamps) or any(a >= b for a,b in zip(stamps, stamps[1:])):
        raise ValueError("acquisition stamps must be positive and strictly increasing")
    masks = sorted(masks)
    if any(lo >= hi for lo,hi in masks) or any(
            end > start for (_,end),(start,_) in zip(masks,masks[1:])):
        raise ValueError("expected disjoint ordered half-open masks")
    result = []
    prev = None
    for index,stamp in enumerate(stamps):
        if any(start <= stamp < end for start,end in masks):
            continue
        if (prev is None or stamp-prev > NATIVE_GAP_NS or
                any(prev < end and stamp >= start for start,end in masks)):
            result.append([])
        result[-1].append(index)
        prev = stamp
    return result


def cadence_plan(stamps, cadence, masks=()):
    if cadence not in CADENCES_NS:
        raise ValueError("unregistered cadence")
    result = []
    for source in index_segments(stamps,masks):
        picked = [source[0]]
        for idx in source[1:]:
            if int(stamps[idx])-int(stamps[picked[-1]]) >= cadence:
                picked.append(idx)
        result.append(picked)
    return result


def independent_gaps(phases):
    windows = []
    for phase, (offset, duration) in zip(phases, ((650,300),(900,450))):
        a = phase["post_command_ns"] + offset*1_000_000
        b = a + duration*1_000_000
        if b >= phase["end_ns"] or (windows and a <= windows[-1][1]):
            raise ValueError("expected disjoint interruption entirely in measured phase")
        windows.append((a,b))
    if len(windows) != 2:
        raise ValueError("holdout requires two interruption windows")
    return windows


def run_segments(stamps, depths, k, plan, estimate, register):
    results = []
    for ids in plan:
        s = stamps[ids]
        rows = estimate(s, depths[ids], k, refine=True, register=register)
        if [r['stamp_ns'] for r in rows] != s.tolist():
            raise ValueError("estimator dropped or reordered acquisition stamps")
        for row in rows:
            for field in ('previous_stamp_ns','segment_anchor_ns'):
                value = row[field]
                if value is not None and not s[0] <= value <= row['stamp_ns']:
                    raise ValueError("state crossed an acquisition outage")
        results.extend(rows)
    return results


def queue_report(ready, service, deadline):
    import numpy as np
    if isinstance(deadline,int):
        deadline=[deadline]*len(ready)
    if len(ready)!=len(service) or len(ready)!=len(deadline) or any(d<=0 for d in deadline) or any(s<=0 for s in service):
        raise ValueError("invalid FIFO inputs")
    responses, waits = [], []
    end = 0
    # The pairs share estimator state. Process in estimator order, even if a
    # later pair's callbacks happened to arrive sooner than an earlier one.
    for arrival,duration in zip(ready,service):
        start=max(end,arrival)
        end=start+duration
        waits.append(start-arrival)
        responses.append(end-arrival)
    return dict(attempts=len(ready),queued=sum(w>0 for w in waits),
                inversions=sum(a>b for a,b in zip(ready,ready[1:])),
                met_deadline=sum(dt<=limit for dt,limit in zip(responses,deadline)),
                response_p95_ms=float(np.percentile(responses,95))/1e6 if ready else None,
                wait_max_ms=float(max(waits,default=0))/1e6)


def json_bytes(a):return json.dumps(a,sort_keys=True,allow_nan=False,separators=(',',':')).encode()
def verified_inputs(path,digest):
    raw=path.read_bytes()
    if sha256(raw).hexdigest()!=digest:raise ValueError("capture digest mismatch")
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
        if z.testzip() is not None:raise ValueError("capture ZIP CRC failure")
        meta=json.loads(z.read('holdout-capture.json'))
        with np.load(io.BytesIO(z.read('moving-observations.npz')),allow_pickle=False) as o:
            stamps,depth,k=o['stamps_ns'],o['depths_m'],o['K']
    assert stamps.tolist()==meta['frames_ns'] and depth.shape==(len(stamps),480,640)
    return stamps,depth,k,meta

def evaluate(tape,*,repeats):
    name,path,digest=tape
    stamps,depth,k,meta=verified_inputs(path,digest)
    excludes=(independent_gaps if name=='seed87' else gaps_from_phases)(meta['phases'])
    plans={'native':cadence_plan(stamps,200_000_000),'masked':cadence_plan(stamps,200_000_000,excludes)}
    _,estim=frozen_temporal_functions()
    arms={'scalar_lookup':False,'gather':True}
    warm=next(p[:2] for p in plans['native'] if len(p)>=2)
    outputs={}
    for gather in arms.values():
        search.register_depth(depth[warm[0]],depth[warm[1]],k,vector_pixels=True,gather_pixels=gather)
    for scenario,plan in plans.items():
        stats={arm:[] for arm in arms}; expected=None
        for repeat in range(repeats):
            for arm,gather in (arms.items() if repeat%2==0 else reversed(arms.items())):
                wall,cpu=[],[]
                def timed(a,b,kk,*,refine):
                    w,p=time.perf_counter_ns(),time.process_time_ns()
                    result=search.register_depth(a,b,kk,refine=refine,vector_pixels=True,gather_pixels=gather)
                    wall.append(time.perf_counter_ns()-w)
                    cpu.append(time.process_time_ns()-p)
                    return result
                rows=run_segments(stamps,depth,k,plan,estim,timed)
                cooked=untimed(rows)
                canonical=json_bytes(cooked)
                if expected is None:expected=canonical
                if expected!=canonical:raise ValueError(f'exact output mismatch: {name}/{scenario}/{arm}')
                pairs=[(r['previous_stamp_ns'],r['stamp_ns']) for r in rows if 'estimate' in r]
                assert len(pairs)==len(wall)>0
                reports=queue_report([b for _,b in pairs],wall,200_000_000)
                end=0; responses=[]
                for (_,b),dt in zip(pairs,wall):
                    end=max(end,b)+dt
                    responses.append(end-b)
                first_jobs=[]
                if scenario=='masked':
                    for _,hi in excludes:
                        j=next((j for j,(a,b) in enumerate(pairs) if hi<=a<hi+100_000_000),None)
                        assert j is not None
                        first_jobs.append(dict(acquisition_ns=pairs[j][1],service_ms=wall[j]/1e6,
                            response_ms=responses[j]/1e6,met_deadline=responses[j]<=200_000_000))
                stats[arm].append(dict(cpu_seconds=sum(cpu)/1e9,service_p95_ms=np.percentile(wall,95)/1e6,
                    queue1x=reports, first_recovery_jobs=first_jobs))
                print(name,scenario,arm,repeat,stats[arm][-1],flush=True)
        outputs[scenario]=dict(rows_sha256=sha256(expected).hexdigest(),pair_count=len(pairs),
                               accepted_count=sum(r['status']=='accepted' for r in cooked),profiles=stats)
    return dict(tape=name,tape_sha256=digest,frames=len(stamps),excludes=excludes,outputs=outputs)



def main():
    p=argparse.ArgumentParser(description=__doc__)
    for option in DIGESTS:
        p.add_argument("--"+option,type=Path,help="Verified nested holdout-inputs ZIP")
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--repeats",type=int,default=2)
    a=p.parse_args()
    tapes=[(k,getattr(a,k),v) for k,v in DIGESTS.items() if getattr(a,k)]
    if not tapes or a.repeats < 2:
        p.error("give at least one input tape and two repeats")
    head=subprocess.check_output(["git","rev-parse","HEAD"],cwd=Path(__file__).resolve().parent,text=True).strip()
    result=dict(head=head,platform=platform.platform(),numpy=np.__version__,
                captures=[evaluate(t,repeats=a.repeats) for t in tapes])
    a.out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
