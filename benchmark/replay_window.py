"""Explicit capture-ready replay window and trajectory integrity diagnostics.

No reference poses are read when selecting events. Preserve the original
event stream and produce a separately hashed, reproducible evaluation window.
Do not bridge or reset unresolved trajectory gaps.
"""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from export_clearpath_scans import sha

HEADER=["stamp_ns","source","model","start_ns","vx","vy","wz"]

def slice_rows(rows,floor):
    if type(floor) is not int or floor<=0:raise ValueError("capture readiness stamp")
    for row in rows:
        t,a=int(row["stamp_ns"]),int(row["start_ns"])
        if t<=0 or a<0 or a and a>=t:raise ValueError("invalid event acquisition interval")
        # No partial interval can cross the estimator's new origin.
        if t>=floor and (a==0 or a>=floor):yield row

def timing(rows):
    last={};result={}
    for row in rows:
        k=row["source"];t=int(row["stamp_ns"])
        r=result.setdefault(k,dict(count=0,first_stamp_ns=t,last_stamp_ns=t,max_endpoint_gap_ns=0,
                                   endpoint_gaps_over_1s=0,first_gap_over_1s=None))
        if k in last:
            d=t-last[k]
            if d<=0:raise ValueError("source timestamps not increasing")
            r["max_endpoint_gap_ns"]=max(r["max_endpoint_gap_ns"],d)
            if d>1_000_000_000:
                r["endpoint_gaps_over_1s"]+=1
                if r["first_gap_over_1s"] is None:r["first_gap_over_1s"]=[last[k],t]
        r["count"]+=1;r["last_stamp_ns"]=t;last[k]=t
    return result

def trajectory_integrity(rows):
    gaps=[r["stamp_ns"] for r in rows if r.get("trajectory_gap") is True]
    first=gaps[0] if gaps else None
    valid=[r["stamp_ns"] for r in rows if r["valid"]]
    return dict(first_trajectory_gap_ns=first,trajectory_gap_ticks=len(gaps),
                last_valid_stamp_ns=valid[-1] if valid else None,
                valid_after_first_gap_ticks=sum(t>=first for t in valid) if first is not None else 0)

def run(recording,events,out):
    rec=json.loads((recording/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    if rec.get("pass") is not True or rec.get("route_mode") is not True or rec.get("completed") is not True:
        raise ValueError("route recording not accepted")
    if sha(recording/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"]:
        raise ValueError("event provenance")
    floor=rec["motion_start_ns"]
    with (events/"events.csv").open() as f:
        rd=csv.DictReader(f)
        if rd.fieldnames!=HEADER:raise ValueError("event schema")
        rows=list(rd)
    before=Counter(r["source"] for r in rows)
    if dict(before)!=m["counts"]:raise ValueError("event counts")
    selected=list(slice_rows(rows,floor));after=Counter(r["source"] for r in selected)
    if set(after)!=set(before) or min(after.values())<5:raise ValueError("missing source after readiness")
    out.mkdir(parents=True,exist_ok=True)
    with (out/"events.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=HEADER,lineterminator="\n");w.writeheader();w.writerows(selected)
    m.update(counts=dict(after),events_sha256=sha(out/"events.csv"),original_events_sha256=m["events_sha256"],
             evaluation_window_start_ns=floor,window_policy="capture_motion_ready_no_crossing_intervals",
             removed_pre_ready={k:before[k]-after[k] for k in before},source_timing=timing(selected))
    (out/"events.json").write_text(json.dumps(m,indent=2,allow_nan=False)+"\n")
    print("M11_READY_WINDOW",json.dumps(dict(floor_ns=floor,removed=m["removed_pre_ready"],source_timing=m["source_timing"])),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();run(a.recording,a.events,a.output)
