"""Evaluator only: compare observed camera-origin velocity to isolated truth."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from evaluator import load,validate,interpolate,yaw,evaluate
from flow_world import MOUNT_X

def velocity(truth,observations):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    errors=[];refs=[];meas=[];counts={}
    for r in observations:
        reason=r["reason"];counts[reason]=counts.get(reason,0)+1
        if reason!="ok":continue
        a=interpolate(truth,times,r["start_ns"],100_000_000)
        b=interpolate(truth,times,r["stamp_ns"],100_000_000)
        if a is None or b is None:continue
        ha,hb=yaw(a["quat_xyzw"]),yaw(b["quat_xyzw"])
        dh=math.atan2(math.sin(hb-ha),math.cos(hb-ha));h=ha+dh/2
        def pos(x,y):return np.array(x["xyz"][:2])+MOUNT_X*np.array([math.cos(y),math.sin(y)])
        d=pos(b,hb)-pos(a,ha)
        ref=np.array([[math.cos(h),math.sin(h)],[-math.sin(h),math.cos(h)]])@d/((r["stamp_ns"]-r["start_ns"])/1e9)
        observed=np.array([r["vx"],r["vy"]])
        refs.append(ref);meas.append(observed);errors.append(observed-ref)
    if len(errors)<10:raise ValueError("too few matched actual pairs")
    e=np.array(errors);ref=np.array(refs);m=np.array(meas)
    return dict(matched=len(e),pair_counts=counts,rmse_xy_m_s=np.sqrt(np.mean(e**2,axis=0)).tolist(),
                bias_xy_m_s=np.mean(e,axis=0).tolist(),reference_rms_xy_m_s=np.sqrt(np.mean(ref**2,axis=0)).tolist(),
                measured_rms_xy_m_s=np.sqrt(np.mean(m**2,axis=0)).tolist())

def trajectory(truth,estimates):
    # One fixed gauge, same for every mask; no trajectory fit or per-mask origin.
    times=[r["stamp_ns"] for r in truth]
    t=estimates[0]["stamp_ns"]
    origin=interpolate(truth,times,t,100_000_000)
    if origin is None and 0<=times[0]-t<=100_000_000:
        # Recorder waits for truth and every sensor before issuing motion.
        # First actual reference is usable during this bounded stationary startup.
        origin=truth[0]
    if origin is None:raise ValueError("initial truth outside recording")
    h=yaw(origin["quat_xyzw"]);c,s=math.cos(h),math.sin(h)
    aligned=[]
    for r in truth:
        d=np.array(r["xyz"])-origin["xyz"];a=yaw(r["quat_xyzw"])-h
        aligned.append(dict(stamp_ns=r["stamp_ns"],xyz=[c*d[0]+s*d[1],-s*d[0]+c*d[1],d[2]],quat_xyzw=[0,0,math.sin(a/2),math.cos(a/2)]))
    return evaluate(aligned,estimates)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--truth",type=Path,required=True)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--flow",type=Path);g.add_argument("--estimates",type=Path)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();truth=load(a.truth)
    result=velocity(truth,load(a.flow)) if a.flow else trajectory(truth,load(a.estimates))
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print("FLOW_EVALUATION",json.dumps(result),flush=True)
