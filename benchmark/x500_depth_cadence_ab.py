"""Offline fixed-cadence sensitivity, not a live scheduler or flight result."""
import argparse
from collections import Counter
from functools import partial
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import time

import numpy as np

from x500_depth_moving import score
from x500_depth_keyframe_replay import read_images
from x500_depth_packed_replay import checked_archive, MODEL_COMMIT
from x500_depth_runtime_audit import frozen_temporal_functions, untimed
from x500_depth_scheduler import fifo, HOLDOUT
from x500_depth_search_cache import register_depth
from x500_depth_sparse_ab import choose_fixed, errors_report, verify_models, valid_depth
from x500_depth_sparse_holdout import verify_motion

CADENCES=(200,300,400,600)
SOURCE_HEAD="ca96e22f97d22acffc9a729149507a6b058f35ad"


def paired(reference, candidate):
    index=lambda rows: {(r['timestamp_ns'],r['anchor_ns']):r['error'] for r in rows}
    a,b=map(index,(reference,candidate))
    assert len(a)==len(reference) and len(b)==len(candidate)
    support=sorted(a.keys() & b.keys())
    return dict(count=len(support), baseline=errors_report([a[k] for k in support]),
                candidate=errors_report([b[k] for k in support]))


def replay(archive, models):
    head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    if head!=SOURCE_HEAD or subprocess.check_output(['git','status','--porcelain','--untracked-files=no']):
        raise ValueError('wrong or modified estimator checkout')
    verify_models(models)
    with checked_archive(archive,HOLDOUT) as z:
        if z.read("models.commit").strip()!=MODEL_COMMIT:
            raise ValueError('wrong model provenance')
        stamps,depths,k=read_images(z,"moving-observations.npz")
        meta=json.loads(z.read("holdout-capture.json"))
    if not np.all(np.diff(stamps)>0) or np.diff(stamps).max()>100_000_000 or not all(map(valid_depth,depths)):
        raise ValueError('not continuous acquired depth; do not subsample across an actual loss')
    arrivals={int(s):max(meta[f][str(s)] for f in ("depth_callbacks_ns","info_callbacks_ns")) for s in stamps}
    rbase=partial(register_depth,vector_pixels=True)
    rbase(depths[0],depths[6],k,refine=True)
    _,estimate=frozen_temporal_functions()
    selected={ms:choose_fixed(stamps,ms*1_000_000) for ms in CADENCES}
    for ms, ix in selected.items():
        assert ix[0]==0 and all(stamps[b]-stamps[a]>=ms*1_000_000 for a,b in zip(ix,ix[1:]))
    output={ms:[] for ms in CADENCES}
    timing={ms:[] for ms in CADENCES}
    for rep in range(2):
        for ms in (CADENCES if rep==0 else reversed(CADENCES)):
            ix=selected[ms]
            wall,cpu=[],[]
            def measure(a,b,intrinsic,*,refine):
                w,p=time.perf_counter_ns(),time.process_time_ns()
                result=rbase(a,b,intrinsic,refine=refine)
                wall.append(time.perf_counter_ns()-w)
                cpu.append(time.process_time_ns()-p)
                return result
            rows=estimate(stamps[ix],depths[ix],k,refine=True,register=measure)
            cleaned=untimed(rows)
            if rep:
                assert cleaned==output[ms]
            else:
                output[ms]=cleaned
            pairs=[(r['previous_stamp_ns'],r['stamp_ns']) for r in rows if 'estimate' in r]
            assert len(wall)==len(pairs)>0
            ready=[max(arrivals[a],arrivals[b]) for a,b in pairs]
            queues={}
            for clock, t in [('callback',ready),('acquisition_1x',[b for a,b in pairs])]:
                for limit in sorted({200,ms}):
                    f=fifo(t,wall,limit*1_000_000)
                    queues[f'{clock}_{limit}ms']=dict(deadlines=sum(r['met_deadline'] for r in f),
                        queued=sum(r['wait_ns']>0 for r in f),
                        max_wait_ms=max(r['wait_ns'] for r in f)/1e6,
                        response_p95_ms=float(np.percentile([r['response_ns'] for r in f],95))/1e6)
            timing[ms].append(dict(attempts=len(pairs), CPU_seconds=sum(cpu)/1e9,
                        service_p95_ms=float(np.percentile(wall,95))/1e6,queues=queues))
            print(rep,ms,len(pairs), timing[ms][-1], flush=True)
    # Access the independent evaluator only after all sensor choices/estimates are fixed.
    with checked_archive(archive,HOLDOUT) as z:
        truth=json.loads(z.read('moving-evaluator-poses.json'))
    scored={ms:score(stamps, output[ms], truth, models, verify_motion=verify_motion)['rows']
            for ms in CADENCES}
    estimates={ms:dict(selected=len(selected[ms]),status=dict(Counter(r['status'] for r in output[ms])),
             scored=len(scored[ms]),total_capture_frames=len(stamps),
             matched=paired(scored[200],scored[ms]),
             worst_accepted_tick_gap_ms=max(np.diff([r['timestamp_ns'] for r in scored[ms]]),default=0)/1e6,
             rmse=errors_report([r['error'] for r in scored[ms]]),
             rows=output[ms]) for ms in CADENCES}
    return dict(input_sha256=HOLDOUT, git_head=head,
                benchmark_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                numpy=np.__version__,machine=platform.machine(),estimates=estimates,timing=timing)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ('archive','models','output'):
        p.add_argument(arg,type=Path)
    a=p.parse_args()
    report=replay(a.archive,a.models)
    a.output.write_text(json.dumps(report,sort_keys=True,indent=2,allow_nan=False)+'\n')
