"""Evaluation only. GNSS errors are raw sensor-vs-base offsets, not calibration.
AHRS uses one initial alignment per explicitly discontinuous epoch; tilt compared directly.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from evaluator import load,validate,interpolate,yaw
from ahrs_probe import mul,conj,unit,rotate

def enu(lat,lon,h):
    a=6378137.;e2=.0066943799901413165
    def ecef(lat,lon,h):
        p,l=np.deg2rad([lat,lon]);s,c=np.sin(p),np.cos(p)
        n=a/math.sqrt(1-e2*s*s)
        return np.array([(n+h)*c*np.cos(l),(n+h)*c*np.sin(l),(n*(1-e2)+h)*s])
    p,l=np.deg2rad([45.,20.]);s,c=np.sin(p),np.cos(p);sl,cl=np.sin(l),np.cos(l)
    return np.array([[-sl,cl,0],[-s*cl,-s*sl,c],[c*cl,c*sl,s]])@(ecef(lat,lon,h)-ecef(45.,20.,100.))

def rmse(v):
    return np.sqrt(np.mean(np.asarray(v)**2,axis=0)).tolist() if len(v) else None

def evaluate(root,truth,include_gnss=True):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    def ref(t):return interpolate(truth,times,t,100_000_000)
    raw=[];processed=[];att=[];tilt_errors=[];epochs={};epoch_counts={};initial_stamp=None
    ahrs_rows=load(root/"ahrs.jsonl")
    origin=None
    if include_gnss:
        for line in (root/"fix.txt").read_text().splitlines():
            t,lat,lon,h,status,*_=line.split();p=ref(int(t))
            if p is None or int(status)<0:continue
            values=list(map(float,(lat,lon,h)))
            if not all(math.isfinite(x) for x in values):continue
            x=enu(*values);e=x-np.asarray(p["xyz"]);raw.append(e)
            if origin is None:origin=e
        for row in load(root/"gnss.jsonl"):
            if row["kind"]!="observation":continue
            p=ref(row["stamp_ns"])
            if p is not None:processed.append(np.asarray(row["xy"])-p["xyz"][:2])
    for row in ahrs_rows:
        if not row["valid"]:continue
        p=ref(row["stamp_ns"])
        if p is None:continue
        q=unit(np.asarray(row["quat_xyzw"])[[3,0,1,2]])
        b=unit(np.asarray(p["quat_xyzw"])[[3,0,1,2]])
        epoch=row.get("epoch",1)
        if epoch not in epochs:epochs[epoch]=(q,b);epoch_counts[epoch]=0
        q0,p0=epochs[epoch];epoch_counts[epoch]+=1
        if initial_stamp is None:initial_stamp=row["stamp_ns"]
        g1=rotate(conj(q),[0.,0.,1.]);g2=rotate(conj(b),[0.,0.,1.])
        tilt_errors.append(math.acos(float(np.clip(g1@g2,-1,1))))
        qrel=mul(conj(q0),q);brel=mul(conj(p0),b)
        error=mul(conj(brel),qrel)
        angle=2*math.acos(min(1.,abs(error[0])))
        yr=yaw(qrel[[1,2,3,0]])-yaw(brel[[1,2,3,0]])
        att.append([angle,math.atan2(math.sin(yr),math.cos(yr))])
    if (include_gnss and len(raw)<5) or len(att)<5:raise ValueError("too few matched actual observations")
    return dict(gnss_evaluated=include_gnss,raw_gnss_matches=len(raw),raw_gnss_vs_base_rmse_xyz_m=rmse(raw),
                raw_gnss_relative_displacement_rmse_xyz_m=rmse(np.asarray(raw)-origin) if raw else None,
                core_gnss_matches=len(processed),core_gnss_vs_base_rmse_xy_m=rmse(processed),
                ahrs_matches=len(att),ahrs_initial_stamp_ns=initial_stamp,
                ahrs_valid_fraction=sum(r["valid"] for r in ahrs_rows)/len(ahrs_rows),
                ahrs_gaps=sum(r.get("gap",False) for r in ahrs_rows),ahrs_epoch_matched_counts=epoch_counts,
                ahrs_tilt_rmse_rad=rmse(tilt_errors),
                ahrs_relative_rmse_rotation_yaw_rad=rmse(att),
                fusion_admitted=False,limitations=["antenna lever arm not removed","IMU mount assumed parallel for diagnostic comparison","relative AHRS yaw within epochs; no alignment across gaps","single pilot recording"])
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);p.add_argument("--ahrs-only",action="store_true");a=p.parse_args()
    result=evaluate(a.root,load(a.truth),include_gnss=not a.ahrs_only);(a.root/"metrics.json").write_text(json.dumps(result,indent=2)+"\n")
    print("GNSS_AHRS_EVALUATION",json.dumps(result),flush=True)
