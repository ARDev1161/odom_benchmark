"""Offline, gap-aware relative pose chains for the frozen Go2 D455 estimator."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from depth_registration import paired_fit, unproject

ARCHIVES = {
    "walk": "dbec49585dffced2176278bbcf600ca7507d95c2a81eec349099e8fff394a3c9",
    "holdout": "20f80a32b311d38f2997deb176198698fb65951a4fef8eeb6ee63784e6e9d3d0",
}
MAX_DT_NS = 150_000_000  # More than two 15 Hz native frame periods is a gap.


def chain_updates(stamps,fits,mode):
    """Every rejected pair ends the current segment; no held or zero pose."""
    if (mode not in {"planar","full"} or len(stamps)!=len(fits)+1
            or not len(fits) or (np.diff(stamps)<=0).any()):
        raise ValueError("aligned strictly increasing frame timestamps required")
    segments=[]
    reasons=Counter()
    current=None
    for i,((delta,rot,valid),dt) in enumerate(zip(fits,np.diff(stamps))):
        needed=valid if mode=="full" else valid[[0,1,5]]
        reason=("time_gap" if dt>MAX_DT_NS else "unsupported" if not np.all(needed)
                else "nonfinite" if not (np.isfinite(delta).all() and np.isfinite(rot.as_quat()).all())
                else "")
        if reason:
            reasons[reason]+=1
            current=None
            continue
        if current is None:
            current=dict(start=i, xyz=[np.zeros(3)], rot=[Rotation.identity()])
            segments.append(current)
        if mode=="planar":
            delta=np.r_[delta[:2],0.]
            rot=Rotation.from_rotvec([0.,0.,rot.as_rotvec()[2]])
        r=current["rot"][-1]
        current["xyz"].append(current["xyz"][-1]+r.apply(delta))
        current["rot"].append(r*rot)
    return segments,dict(reasons)


def score_chains(stamps,segments,pos,ori,mode):
    xy, xy_zero, angle, angle_zero, details=[],[],[],[],[]
    accepted=np.zeros(len(stamps)-1,bool)
    if mode=="planar":
        forward=ori.apply(np.tile([1.,0.,0.],(len(pos),1)))
        ori=Rotation.from_rotvec(np.column_stack((np.zeros((len(pos),2)),np.arctan2(forward[:,1],forward[:,0]))))
    for s in segments:
        start=s["start"]
        stop=start+len(s["xyz"])-1
        accepted[start:stop]=True
        at=slice(start+1,stop+1)
        actual=ori[start].inv().apply(pos[at]-pos[start])
        actual_r=ori[start].inv()*ori[at]
        est=np.asarray(s["xyz"])[1:]
        estimate_r=Rotation.from_quat([r.as_quat() for r in s["rot"][1:]])
        err=np.linalg.norm((est-actual)[:,:2],axis=1)
        e0=np.linalg.norm(actual[:,:2],axis=1)
        ea=np.rad2deg((estimate_r.inv()*actual_r).magnitude())
        ea0=np.rad2deg(actual_r.magnitude())
        xy.extend(err); xy_zero.extend(e0); angle.extend(ea); angle_zero.extend(ea0)
        details.append(dict(first_ns=int(stamps[start]),last_ns=int(stamps[stop]),
                            duration_ms=float((stamps[stop]-stamps[start])/1e6),updates=stop-start,
                            xy_end_error_m=float(err[-1]),xy_end_zero_m=float(e0[-1]),
                            angle_end_error_deg=float(ea[-1]),angle_end_zero_deg=float(ea0[-1])))
    dt=np.diff(stamps)
    cuts=np.r_[0,np.flatnonzero(np.diff(accepted))+1,len(accepted)]
    bad_runs=[dt[i:j] for i,j in zip(cuts[:-1],cuts[1:]) if not accepted[i]]
    rmse=lambda e: float(np.sqrt(np.mean(np.square(e)))) if e else None
    return dict(scored_updates=len(xy),segments=len(details),
                admitted_time_fraction=float(dt[accepted].sum()/dt.sum()),
                longest_chain_ms=max((s["duration_ms"] for s in details),default=0.),
                longest_gap_ms=max((g.sum()/1e6 for g in bad_runs),default=0.),
                xy_rmse_m=rmse(xy),xy_zero_rmse_m=rmse(xy_zero),
                angle_rmse_deg=rmse(angle),angle_zero_rmse_deg=rmse(angle_zero),detail=details)


def replay(kind,path):
    raw=path.read_bytes()
    digest=sha256(raw).hexdigest()
    if digest!=ARCHIVES[kind]:
        raise ValueError("wrong capture ZIP for "+kind)
    with ZipFile(BytesIO(raw)) as z:
        if bad:=z.testzip():
            raise ValueError("corrupt capture: "+bad)
        with np.load(BytesIO(z.read("d455-depth.npz")),allow_pickle=False) as d:
            stamps=d["stamp_ns"]
            clouds=[unproject(frame,d["K_full"],int(d["sampling_stride"])) for frame in d["depth_m"]]
        fits=[paired_fit(a,b) for a,b in zip(clouds[:-1],clouds[1:])]
        chains={mode:chain_updates(stamps,fits,mode) for mode in ("planar","full")}
        # Evaluator uses truth after poses and segment boundaries are frozen.
        truth_raw=z.read("truth.jsonl")
        truth=[json.loads(line) for line in truth_raw.splitlines()]
    ts=np.array([r["stamp_ns"] for r in truth],dtype=np.int64)
    if (np.diff(ts)<=0).any() or ts[0]>stamps[0] or ts[-1]<stamps[-1]:
        raise ValueError("reference must strictly bracket the acquisition range")
    relevant=ts[(ts>=stamps[0]-250_000_000)&(ts<=stamps[-1]+250_000_000)]
    if (np.diff(relevant)>250_000_000).any():
        raise ValueError("gapped evaluator reference")
    t,u=(ts-ts[0])/1e9,(stamps-ts[0])/1e9
    pos=np.array([r["xyz"] for r in truth],float)
    if not np.isfinite(pos).all():
        raise ValueError("nonfinite evaluator positions")
    pos=np.column_stack([np.interp(u,t,v) for v in pos.T])
    ori=Slerp(t,Rotation.from_quat([r["quat_xyzw"] for r in truth]))(u)
    duration=float((stamps[-1]-stamps[0])/1e6)
    return dict(input_sha256=digest,truth_sha256=sha256(truth_raw).hexdigest(),max_gap_ns=MAX_DT_NS,
                candidate_updates=len(fits),interval_ms=duration,
                modes={mode:dict(rejected=reason,**score_chains(stamps,w,pos,ori,mode))
                       for mode,(w,reason) in chains.items()})


if __name__=="__main__":
    p=ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=ARCHIVES)
    p.add_argument("archive",type=Path)
    a=p.parse_args()
    print(json.dumps(replay(a.kind,a.archive),sort_keys=True,indent=2,allow_nan=False))
