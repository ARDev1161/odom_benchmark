"""Normalize actual X500 raw IMU + explicitly derived GNSS fixes for 6DoF replay.
No ground truth input. IMU intervals split at GNSS timestamps with trapezoidal
mean of piecewise-linear samples, offline only. No bridging gaps >50 ms.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import numpy as np
from ahrs_probe import tilt
from evaluator import load
from evaluate_gnss_ahrs import enu

def prepare(root,fix_path,out,recording=None):
    imu=load(root/"imu.jsonl")
    times=[r["stamp_ns"] for r in imu]
    if len(times)<50 or any(b<=a for a,b in zip(times,times[1:])):raise ValueError("IMU times")
    values=np.array([r["accel"]+r["gyro"] for r in imu],dtype=float)
    if not np.isfinite(values).all():raise ValueError("nonfinite IMU")
    # Use only contiguous preflight samples, require near-gravity low angular
    # motion for 200ms. Known nominal spawn position and yaw are declared priors.
    start=0;end=None;ready=None
    if recording is not None:
        integrity=json.loads((recording/"capture-integrity.json").read_text())
        if not integrity["continuous_imu_pass"]:raise ValueError("nominal capture integrity failed")
        ready=integrity["ready_imu_stamp_ns"]
        j=bisect.bisect_left(times,ready)
        if j==len(times) or times[j]!=ready:raise ValueError("readiness stamp absent from raw IMU")
        start=bisect.bisect_left(times,ready-300_000_000)
        end=j
        if times[end]-times[start]<200_000_000 or any(b-a>50_000_000 for a,b in zip(times[start:end],times[start+1:end+1])):
            raise ValueError("preflight continuity")
        window=values[start:end+1]
        if np.max(np.abs(np.linalg.norm(window[:,:3],axis=1)-9.8))>=.25 or np.max(np.linalg.norm(window[:,3:],axis=1))>=.08:
            raise ValueError("preflight stationarity")
    for i,t in enumerate(times) if ready is None else ():
        if t-times[0]>2_000_000_000:break
        good=abs(np.linalg.norm(values[i,:3])-9.8)<.25 and np.linalg.norm(values[i,3:])<.08
        if not good or i and t-times[i-1]>50_000_000:start=i+1;continue
        if t-times[start]>=200_000_000:end=i;break
    if end is None:raise ValueError("no preflight initialization")
    q=tilt(values[start:end+1,:3].mean(axis=0))[[1,2,3,0]]
    initial=times[end]
    fixes={}
    for line in fix_path.read_text().splitlines():
        t,lat,lon,h,status,n,*cov=line.split()
        t=int(t);n=int(n)
        if t<=initial or t>times[-1]:continue
        if t in fixes:raise ValueError("duplicate fix")
        if int(status)<0:fixes[t]=None;continue
        if n!=9:continue
        C=np.array(list(map(float,cov))).reshape(3,3)
        if not np.isfinite(C).all() or not np.allclose(C,C.T) or np.linalg.eigvalsh(C).min()<=0:raise ValueError("bad covariance")
        # The ENU tangent frame change over this <=100m site is tiny. Rotate
        # the covariance from fix-local ENU into declared datum ENU.
        def rot(p,l):
            p,l=np.deg2rad([p,l]);s,c=np.sin(p),np.cos(p);sl,cl=np.sin(l),np.cos(l)
            return np.array([[-sl,cl,0],[-s*cl,-s*sl,c],[c*cl,c*sl,s]])
        T=rot(45,20)@rot(float(lat),float(lon)).T
        fixes[t]=np.r_[enu(float(lat),float(lon),float(h)),(T@C@T.T).ravel()]
    out.mkdir(parents=True,exist_ok=True)
    (out/"initial.txt").write_text(" ".join(map(str,[initial,*q]))+"\n")
    events=sorted(set(times[end+1:])|set(fixes));prev=initial;gaps=0
    def interp(t):
        i=bisect.bisect_left(times,t)
        if times[i]==t:return values[i]
        alpha=(t-times[i-1])/(times[i]-times[i-1])
        return (1-alpha)*values[i-1]+alpha*values[i]
    with (out/"events.txt").open("w") as f:
        for t in events:
            i=bisect.bisect_right(times,prev)
            if i>=len(times):raise ValueError("end")
            # No interpolation or propagation over missing physical samples.
            if times[i]-times[i-1]>50_000_000:
                f.write(f"gap {t}\n");gaps+=1
            else:
                v=(interp(prev)+interp(t))/2
                f.write(" ".join(map(str,["imu",prev,t,*v]))+"\n")
            if t in fixes and fixes[t] is not None:
                f.write(" ".join(map(str,["gps",t,*fixes[t]]))+"\n")
            prev=t
    meta=dict(initial_stamp_ns=initial,recorder_ready_stamp_ns=ready,initial_quat_xyzw=q.tolist(),prior="nominal spawn [0,0,.24], yaw 0, gravity tilt",
              interval_model="offline piecewise-linear interpolation, no gap bridging",gap_events=gaps,
              gps_valid=sum(v is not None for v in fixes.values()),gps_no_fix=sum(v is None for v in fixes.values()),
              covariance="conditional injected GNSS, provisional IMU densities; not calibrated")
    (out/"normalization.json").write_text(json.dumps(meta,indent=2)+"\n")
    print("INERTIAL_NORMALIZED",json.dumps(meta),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--fix",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--recording",type=Path);a=p.parse_args()
    prepare(a.root,a.fix,a.output,a.recording)
