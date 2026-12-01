"""Score preflight readiness separately from movement error; evaluator-only."""
import argparse
import csv
import json
import math
from pathlib import Path
from evaluator import load
from evaluate_bridge_pose import scores

def index(rows):
    d={(r["kind"],r["anchor_ns"],r["horizon_ns"]):r for r in rows}
    if len(d)!=len(rows):raise ValueError("duplicate segments")
    return d

def report(recording,results):
    cmd=json.loads((recording/"commands.json").read_text())
    motion=next(r["stamp_ns"] for r in cmd if r["phase"]=="start")
    record=json.loads((recording/"recording.json").read_text())
    init=json.loads((results/"settled-imu.json").read_text())["initializations"]
    first=init[0]["stamp_ns"] if init else None
    with (results/"settled-imu.csv").open() as f:
        valid=[int(r["stamp_ns"]) for r in csv.DictReader(f) if r["valid"]=="1"]
    ready=any(0<=motion-t<=20_000_000 for t in valid)
    baseline=index(load(results/"baseline.pose.jsonl"))
    settled=index(load(results/"settled.pose.jsonl"))
    corrected=index(load(results/"corrected.pose.jsonl"))
    if baseline.keys()!=settled.keys() or not corrected.keys()<=baseline.keys():raise ValueError("anchor identities")
    rows=[]
    for k,b in baseline.items():
        r=dict(b,baseline=b["bridge"],settled=settled[k]["bridge"],corrected=corrected[k]["bridge"] if k in corrected else None)
        for m in (settled[k],corrected.get(k)):
            if m is not None and any(m[f]!=b[f] for f in ("truth","wheel","wheel_gyro")):raise ValueError("reference mismatch")
        if r["anchor_ns"]+r["horizon_ns"]>motion:rows.append(r)
    summary={}
    for kind in ("rolling","dropout"):
        h=2_000_000_000
        selected=[r for r in rows if r["kind"]==kind and r["horizon_ns"]==h]
        modes=("baseline","settled","corrected","wheel","wheel_gyro")
        common=[r for r in selected if r["truth"] is not None and all(r[m] is not None for m in modes)]
        summary[kind]=dict(requested=len(selected),common=len(common),
            all_support={m:scores(selected,m) for m in modes},paired={m:scores(common,m) for m in modes})
    return dict(preflight_seconds=record["settle_seconds"],motion_start_ns=motion,first_initialization_ns=first,
        initialized_before_motion=first is not None and first<motion,ready_at_motion=ready,
        initial_lead_s=(motion-first)*1e-9 if first is not None else None,summary=summary)

def main():
    p=argparse.ArgumentParser()
    for k in ("recording","results","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();r=report(a.recording,a.results)
    a.output.write_text(json.dumps(r,indent=2,allow_nan=False)+"\n")
    print("SETTLED_START_AB",json.dumps(r,allow_nan=False),flush=True)
if __name__=="__main__":main()
