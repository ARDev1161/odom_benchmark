"""Long nominal SE(2) evaluation with a single fixed initial-frame alignment.
No fit over the trajectory. Truth never enters replay. Invalid estimates remain invalid.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
from evaluator import load, validate, interpolate, yaw, evaluate

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def pose2(r):return r["xyz"][0],r["xyz"][1],yaw(r["quat_xyzw"])
def relative(a,b):
    x,y,t=pose2(a);u,v,s=pose2(b)
    return (math.cos(t)*(u-x)+math.sin(t)*(v-y),-math.sin(t)*(u-x)+math.cos(t)*(v-y),wrap(s-t))
def align_truth(rows,origin):
    out=[]
    for row in rows:
        x,y,h=relative(origin,row)
        out.append(dict(stamp_ns=row["stamp_ns"],xyz=[x,y,0.],quat_xyzw=[0.,0.,math.sin(h/2),math.cos(h/2)]))
    return out

def long_metrics(truth,estimates,*,origin_stamp_ns=None):
    validate(truth,True);validate(estimates)
    times=[r["stamp_ns"] for r in truth]
    start=estimates[0]["stamp_ns"] if origin_stamp_ns is None else origin_stamp_ns
    # Start is the fixed replay clock, before inspecting error.
    origin=interpolate(truth,times,start,100_000_000)
    if origin is None:
        if abs(start-times[0])>40_000_000:raise ValueError("no fixed initial reference")
        origin=truth[0]
    truth=align_truth(truth,origin)
    result=evaluate(truth,estimates)
    result["initial_alignment"]="truth at first replay clock (fixed, not fitted)"
    ts=[r["stamp_ns"] for r in estimates]
    bad=[0]
    for row in estimates:bad.append(bad[-1]+int(not row["valid"]))
    gaps=[0]
    for i in range(1,len(ts)):gaps.append(gaps[-1]+int(ts[i]-ts[i-1]>100_000_000))
    rmse=lambda a:math.sqrt(sum(x*x for x in a)/len(a)) if a else None
    rpe={}
    for horizon_s in (1,10,30):
        pos=[];ang=[];eligible=0
        for i,t in enumerate(ts):
            j=bisect.bisect_left(ts,t+horizon_s*10**9)
            if j==len(ts) or ts[j]-t-horizon_s*10**9>40_000_000:continue
            eligible+=1
            if bad[j+1]-bad[i]:continue
            # Do not bridge a large output timestamp gap.
            if gaps[j]-gaps[i]:continue
            a=interpolate(truth,times,t,100_000_000);b=interpolate(truth,times,ts[j],100_000_000)
            if a is None or b is None:continue
            dx,dy,dh=relative(estimates[i],estimates[j]);rx,ry,rh=relative(a,b)
            pos.append(math.hypot(dx-rx,dy-ry));ang.append(wrap(dh-rh))
        rpe[str(horizon_s)]={"eligible":eligible,"matched_valid":len(pos),
            "coverage":len(pos)/eligible if eligible else None,"translation_rmse_m":rmse(pos),"yaw_rmse_rad":rmse(ang)}
    result["rpe_by_horizon_s"]=rpe
    # A bag may end with a clock tick a few ms after the final truth message.
    # Choose latest common timestamp, never extrapolate or skip an invalid estimate.
    j=bisect.bisect_right(ts,times[-1])-1
    end=estimates[j] if j>=0 and max(ts[-1],times[-1])-ts[j]<=100_000_000 else {"valid":False,"stamp_ns":None}
    reference=interpolate(truth,times,end["stamp_ns"],100_000_000) if end["stamp_ns"] is not None else None
    result["endpoint_stamp_ns"]=end["stamp_ns"] if reference is not None else None
    result["endpoint_tail_gap_ns"]=max(ts[-1],times[-1])-end["stamp_ns"] if reference is not None else None
    result["endpoint_error_m"]=math.dist(end["xyz"][:2],reference["xyz"][:2]) if end["valid"] and reference else None
    result["endpoint_yaw_error_rad"]=abs(wrap(yaw(end["quat_xyzw"])-yaw(reference["quat_xyzw"]))) if end["valid"] and reference else None
    result["truth_travel_m"]=sum(math.dist(a["xyz"][:2],b["xyz"][:2]) for a,b in zip(truth,truth[1:]))
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument("--truth",type=Path,required=True);p.add_argument("--estimates",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();m=long_metrics(load(a.truth),load(a.estimates));a.output.write_text(json.dumps(m,indent=2)+"\n")
    print("LONG_ROUTE_METRICS",json.dumps(m),flush=True)
if __name__=="__main__":main()
