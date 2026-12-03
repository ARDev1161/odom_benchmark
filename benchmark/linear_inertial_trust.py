"""Prepare causal, scenario-bound inertial evidence, not new observations.

Two camera pairs are compared with integrated raw acceleration. Gyro is a
shared dependency, so require both historical attitude variants to agree.
An absolute speed discrepancy alone never selects a culprit. No truth here.
"""
import csv
import math
from pathlib import Path
from linear_slip_evidence import series,corrected_imu,build_evidence
from evaluator import load
from interval_inertial_evidence import replace_modes

NS=1_000_000_000

def decisions(evidence):
    result=[];active="none";last=0;good=0;prev=0
    for r in sorted(evidence,key=lambda r:r["available_ns"]):
        t=r["available_ns"]
        if t<r["stamp_ns"]:raise ValueError("noncausal availability")
        if t<prev:raise ValueError("order")
        if t-prev>250_000_000:good=0
        prev=t
        if r["status"]=="unsupported":good=0;continue
        residual=max(map(abs,r["speed_residual"]))
        modes=r["modes"]
        votes={m["vote"] for m in modes.values()}
        candidate="none"
        if set(modes)=={"ahrs","gyro_coast"} and residual>.05:
            if votes=={"wheel_change_disagrees"}:candidate="wheel"
            elif votes=={"camera_change_disagrees"}:candidate="flow"
        if t-last>NS:active="none"
        event=None
        if candidate!="none":
            good=0
            if active not in ("none",candidate):active="none";event="none"
            else:active=candidate;event=active
        elif residual<.025:
            good+=1
            if good>=3 and active!="none":active="none";event="none"
        else:good=0
        if event is not None:
            if result and t==result[-1][0]:result[-1]=(t,"none" if result[-1][1]!=event else event)
            else:result.append((t,event))
            last=t
    return result

def generate(root,data,mount,path,*,interval=False):
    raw=load(root/"raw.flow.jsonl")
    camera={int(r["stamp_ns"]):r for r in data if r["source"]=="flow"}
    wheel=series([(int(r["stamp_ns"]),(float(r["vx"]),)) for r in data if r["source"]=="wheel"])
    pairs=[]
    for old in raw:
        r=dict(old);t=r["stamp_ns"]
        if t in camera:
            v=camera.pop(t)
            if r["reason"]!="ok" or int(v["start_ns"])!=r["start_ns"]:raise ValueError("camera lineage")
            r.update(vx=float(v["vx"]),vy=float(v["vy"]),wz=float(v["wz"]))
        elif r["reason"]=="ok":r["reason"]="excluded_by_scenario"
        pairs.append(r)
    if camera:raise ValueError("unmatched scenario camera")
    with (root/"imu_full.csv").open() as f:rows=list(csv.DictReader(f))
    # Only current scenarios alter flow; raw IMU and wheel stay unchanged.
    imu={}
    for mode in ("ahrs","gyro_coast"):
        samples=[]
        for r in rows:
            v=corrected_imu(r,mode)
            samples.append((int(r["stamp_ns"]),None if v is None else (*v,float(r["epoch"]))))
        imu[mode]=series(samples)
    evidence=build_evidence(wheel,imu,pairs,mount)
    if interval:evidence=replace_modes(evidence,wheel,imu,pairs,mount)
    d=decisions(evidence)
    with path.open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(("available_ns","culprit"));w.writerows(d)
    return dict(votes=len(d),wheel=sum(k=="wheel" for _,k in d),flow=sum(k=="flow" for _,k in d),
                clear=sum(k=="none" for _,k in d),supported=sum(r["status"]=="change_supported" for r in evidence))
