"""Retrospective RF2O quality survey. Gates use only scans and pair estimates.
Truth is read separately after gate decisions. No tuning on held-out routes,
no production admission, and no assertion that a geometry proxy is RF2O's Hessian.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np
from evaluator import load,validate,interpolate
from rf2o_metrics import delta,wrap
from rf2o_calibrate import twist

# Explicit diagnostic envelopes, not universal robot limits.
# Sensor translation includes the .064m offset from TB3 base.
MAX_SPEED=.45
MAX_YAW=2.5
MIN_POINTS=24
MIN_RATIO=.005
# Scale rotational Jacobian by a 1m lever length for a dimensionless proxy.
LEVER=1.0

def geometry(ranges,amin,step):
    r=np.asarray(ranges,dtype=float)
    angle=amin+np.arange(len(r))*step
    p=np.column_stack((r*np.cos(angle),r*np.sin(angle)))
    tangent=p[2:]-p[:-2]
    norm=np.linalg.norm(tangent,axis=1)
    good=(r[:-2]>0)&(r[1:-1]>0)&(r[2:]>0)&(norm>.005)&(norm<.30)
    good&=(np.abs(r[2:]-r[1:-1])<.15)&(np.abs(r[:-2]-r[1:-1])<.15)
    if good.sum()<MIN_POINTS:return int(good.sum()),0.
    t=tangent[good]/norm[good,None]
    n=np.column_stack((-t[:,1],t[:,0]))
    x=p[1:-1][good]
    jac=np.column_stack((n,(-n[:,0]*x[:,1]+n[:,1]*x[:,0])/LEVER))
    eig=np.linalg.eigvalsh(jac.T@jac)
    return int(good.sum()),float(max(0,eig[0])/eig[-1]) if eig[-1]>0 else 0.

def read_scans(path):
    out={}
    with path.open() as f:
        for line in f:
            t,n,amin,step,amax,rmin,rmax,*values=line.split()
            t,n=int(t),int(n)
            if len(values)!=n or t in out:raise ValueError("invalid scan")
            out[t]=geometry(list(map(float,values)),float(amin),float(step))
    return out

def decisions(scans,rows):
    out=[]
    for r in rows:
        a,b=int(r["start_ns"]),int(r["end_ns"])
        if a not in scans or b not in scans:raise ValueError("pair scan identity")
        if r["status"]!="ok":out.append((r,None,False,False));continue
        dt=(b-a)/1e9
        if not .05<=dt<=.2:raise ValueError("pair interval")
        z=twist([float(r[k]) for k in ("dx","dy","dyaw")],dt)
        if not np.isfinite(z).all():raise ValueError("nonfinite twist")
        motion=np.linalg.norm(z[:2])<=MAX_SPEED and abs(z[2])<=MAX_YAW
        geometric=all(n>=MIN_POINTS and ratio>=MIN_RATIO for n,ratio in (scans[a],scans[b]))
        out.append((r,z,bool(motion),bool(geometric)))
    return out

def summarize(scans,rows,truth):
    decisions_list=decisions(scans,rows)
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    modes={"raw":[], "motion":[], "geometry":[], "both":[]}
    accepted={k:0 for k in modes}
    for r,z,m,g in decisions_list:
        if z is None:continue
        flags={"raw":True,"motion":m,"geometry":g,"both":m and g}
        a,b=int(r["start_ns"]),int(r["end_ns"])
        p=interpolate(truth,times,a,100_000_000)
        q=interpolate(truth,times,b,100_000_000)
        for k,keep in flags.items():
            if not keep:continue
            accepted[k]+=1
            if p is None or q is None:continue
            dt=(b-a)/1e9
            ref=delta(p,q)
            err=z-twist(ref,dt)
            err[2]=wrap(float(r["dyaw"])-ref[2])/dt
            modes[k].append(err)
    result={}
    for k,v in modes.items():
        e=np.asarray(v).reshape(-1,3)
        result[k]=dict(accepted=accepted[k],attempted=len(rows),
                       coverage=accepted[k]/len(rows),matched=len(e),
                       rmse=np.sqrt(np.mean(e**2,axis=0)).tolist() if len(e) else None,
                       median_abs=np.median(np.abs(e),axis=0).tolist() if len(e) else None,
                       p95_abs=np.quantile(np.abs(e),.95,axis=0).tolist() if len(e) else None)
    return dict(modes=result,thresholds=dict(max_speed=MAX_SPEED,max_yaw=MAX_YAW,min_points=MIN_POINTS,min_ratio=MIN_RATIO),
                fusion_admitted=False,scope="retrospective; new seeds required for acceptance")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--scans",type=Path,required=True);p.add_argument("--pairs",type=Path,required=True)
    p.add_argument("--truth",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    with a.pairs.open() as f:rows=list(csv.DictReader(f))
    if not rows:raise ValueError("no pairs")
    result=summarize(read_scans(a.scans),rows,load(a.truth))
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print("RF2O_QUALITY",json.dumps(result),flush=True)
