"""Evaluator-only actual RF2O pair errors; does not produce a calibration profile."""
import argparse
import csv
import json
import math
from pathlib import Path
from evaluator import load, validate, interpolate, yaw

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def sensor_pose(p):
    # Pinned Waffle Pi SDF sensor pose in model frame, parallel to base.
    x,y,_=p["xyz"];a=yaw(p["quat_xyzw"])
    return x-.064*math.cos(a),y-.064*math.sin(a),a
def delta(a,b):
    x,y,t=sensor_pose(a);u,v,s=sensor_pose(b)
    return [math.cos(t)*(u-x)+math.sin(t)*(v-y),-math.sin(t)*(u-x)+math.cos(t)*(v-y),wrap(s-t)]
def evaluate_pairs(truth,rows):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    counts={};errors=[];end=0
    for r in rows:
        a,b=int(r["start_ns"]),int(r["end_ns"])
        if a<=end or b<=a:raise ValueError("overlapping pair endpoints")
        end=b;status=r["status"];counts[status]=counts.get(status,0)+1
        if status!="ok":continue
        p=interpolate(truth,times,a,100_000_000);q=interpolate(truth,times,b,100_000_000)
        if p is None or q is None:
            counts["missing_truth"]=counts.get("missing_truth",0)+1;continue
        t=delta(p,q);v=[float(r[k]) for k in ("dx","dy","dyaw")]
        if not all(math.isfinite(x) for x in v):raise ValueError("nonfinite")
        errors.append([v[0]-t[0],v[1]-t[1],wrap(v[2]-t[2])])
    total=sum(v for k,v in counts.items() if k!="missing_truth")
    if total==0:raise ValueError("no pairs")
    rmse=[math.sqrt(sum(e[i]**2 for e in errors)/len(errors)) for i in range(3)] if errors else None
    return {"attempted":total,"counts":counts,"accepted_fraction":counts.get("ok",0)/total,
            "matched_truth":len(errors),"pair_rmse_xy_m_yaw_rad":rmse,
            "calibration_status":"NOT_CALIBRATED","fusion_admitted":False}
def main():
    p=argparse.ArgumentParser();p.add_argument("--truth",type=Path,required=True);p.add_argument("--pairs",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    with a.pairs.open() as f:result=evaluate_pairs(load(a.truth),csv.DictReader(f))
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print("RF2O_PAIR_METRICS",json.dumps(result),flush=True)
if __name__=="__main__":main()
