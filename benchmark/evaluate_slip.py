"""Evaluator-only reference for kinematic wheel error, NOT tire-contact ground truth.
Keep continuous errors, flag thresholds and unknown support separately.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
from evaluator import load,validate,interpolate,yaw
from collections import Counter

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def reference(truth,times,lo,hi):
    a=interpolate(truth,times,lo,100_000_000);b=interpolate(truth,times,hi,100_000_000)
    if a is None or b is None:return None
    rows=[dict(a,stamp_ns=lo)]+truth[bisect.bisect_right(times,lo):bisect.bisect_left(times,hi)]+[dict(b,stamp_ns=hi)]
    ds=dy=dh=0.
    for x,y in zip(rows,rows[1:]):
        if y["stamp_ns"]-x["stamp_ns"]>100_000_000:return None
        h0,h1=yaw(x["quat_xyzw"]),yaw(y["quat_xyzw"]);delta=wrap(h1-h0);h=h0+delta/2
        dx=y["xyz"][0]-x["xyz"][0];dyw=y["xyz"][1]-x["xyz"][1]
        ds+=math.cos(h)*dx+math.sin(h)*dyw
        dy+=-math.sin(h)*dx+math.cos(h)*dyw
        dh+=delta
    return ds,dy,dh

def summarize(rows):
    out=dict(windows=len(rows),valid=sum(r["valid"] for r in rows),matched=sum(r.get("reference") is not None for r in rows))
    matched=[r for r in rows if r.get("reference") is not None]
    out["monitor_coverage"]=out["valid"]/len(rows) if rows else None
    for key,threshold,flag in (("longitudinal_error_m_s",.05,"longitudinal_disagreement"),("lateral_speed_m_s",.03,"lateral_disagreement"),("yaw_error_rad_s",.15,"angular_disagreement")):
        out[key+"_rmse"]=math.sqrt(sum(r["reference"][key]**2 for r in matched)/len(matched)) if matched else None
        out[key+"_positive"]=sum(abs(r["reference"][key])>threshold for r in matched)
        for mode in ("ahrs","gyro_coast"):
            counts=Counter()
            for r in matched:
                positive=abs(r["reference"][key])>threshold
                if not r["valid"]:counts["unknown_positive" if positive else "unknown_negative"]+=1;continue
                detected=r[mode][flag]
                counts[("tp" if detected else "fn") if positive else ("fp" if detected else "tn")]+=1
            out[mode+"_"+key]={k:counts[k] for k in ("tp","fp","tn","fn","unknown_positive","unknown_negative")}
    return out

def evaluate(truth,windows,commands=None):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    starts=[r["stamp_ns"] for r in commands] if commands else []
    previous=None;rows=[]
    for r in windows:
        lo,hi=r["start_ns"],r["stamp_ns"]
        if hi<=lo or (previous is not None and lo<=previous):raise ValueError("overlapping windows")
        previous=hi;dt=(hi-lo)/1e9
        if r["valid"] and not hi<=r["available_ns"]<=hi+20_000_000:raise ValueError("invalid causal availability")
        ref=reference(truth,times,lo,hi)
        r=dict(r,reference=None)
        if ref is not None:
            ds,dy,dh=ref
            r["reference"]=dict(longitudinal_error_m_s=(r["wheel_ds_m"]-ds)/dt,
                lateral_speed_m_s=dy/dt,yaw_error_rad_s=(r["wheel_dyaw_rad"]-dh)/dt)
        if commands:
            i=bisect.bisect_right(starts,lo)-1
            j=bisect.bisect_left(starts,hi)-1
            r["phase"]=commands[i]["phase"] if i>=0 and i==j else "transition_or_preflight"
        rows.append(r)
    overall=summarize(rows)
    if overall["matched"]<5 or overall["valid"]<5:raise ValueError("insufficient monitor/evaluator support")
    result=dict(overall=overall,thresholds=dict(longitudinal_m_s=.05,lateral_m_s=.03,yaw_rad_s=.15),
        caveat="Kinematic error proxy; cannot infer actual contact slip from parameter names alone.",
        phases={k:summarize([r for r in rows if r.get("phase")==k]) for k in sorted({r["phase"] for r in rows if "phase" in r})})
    return rows,result
def main():
    p=argparse.ArgumentParser();p.add_argument("--truth",type=Path,required=True);p.add_argument("--windows",type=Path,required=True)
    p.add_argument("--commands",type=Path);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    rows,result=evaluate(load(a.truth),load(a.windows),json.loads(a.commands.read_text()) if a.commands else None)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
    print("SLIP_EVALUATION",json.dumps(result["overall"]),flush=True)
if __name__=="__main__":main()
