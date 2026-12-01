"""Gyro + accelerometer tilt observer, relative yaw only. No magnetometer or truth.
Quaternion maps sensor body to a locally level frame, yaw gauge initialized at zero.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np

def mul(a,b):
    w,x,y,z=a;v,i,j,k=b
    return np.array([w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v])

def conj(q):return q*np.array([1,-1,-1,-1])
def rotate(q,v):return mul(mul(q,np.r_[0.,v]),conj(q))[1:]
def unit(q):return q/np.linalg.norm(q)
def step(q,omega,dt):
    a=np.linalg.norm(omega)*dt
    if a<1e-12:return q
    return unit(mul(q,np.r_[math.cos(a/2),omega/np.linalg.norm(omega)*math.sin(a/2)]))
def tilt(a):
    u=a/np.linalg.norm(a);v=np.array([0.,0.,1.])
    if u@v<-.999:return np.array([0.,1.,0.,0.])
    return unit(np.r_[1+u@v,np.cross(u,v)])
def run(rows, *, planar_gravity_gate=False):
    # A missing interval cannot be repaired by accelerometer-only yaw.
    # Start a new relative orientation epoch after stable gravity evidence.
    # Never join epochs or claim continuous yaw across a gap.
    q=None;last=None;prev=None;epoch=0;stable_since=None
    acc_sum=np.zeros(3);acc_count=0
    for r in rows:
        t=r["stamp_ns"];a=np.array(r["accel"]);g=np.array(r["gyro"])
        if a.shape!=(3,) or g.shape!=(3,) or not np.isfinite(a).all() or not np.isfinite(g).all() or (last is not None and t<=last):raise ValueError("IMU data")
        norm=np.linalg.norm(a);usable=abs(norm-9.81)<.8
        dt=(t-last)/1e9 if last is not None else 0.
        gap=dt>.05
        if gap:
            q=None;stable_since=None;acc_sum.fill(0);acc_count=0
        correction=False;reinitialized=False
        if q is None:
            # 200 ms of low angular motion and near-gravity acceleration.
            # This is a heuristic, not proof of zero linear acceleration.
            if usable and np.linalg.norm(g)<.3:
                if stable_since is None:stable_since=t
                acc_sum+=a;acc_count+=1
                if t-stable_since>=200_000_000 and acc_count>=5:
                    q=tilt(acc_sum/acc_count);epoch+=1;reinitialized=True
            else:
                stable_since=None;acc_sum.fill(0);acc_count=0
        else:
            omega=(g+prev)/2
            if usable:
                expected=rotate(conj(q),np.array([0.,0.,1.]))
                # Norm alone cannot identify horizontal acceleration: it enters
                # the norm only at second order. For the planar ground pilot,
                # reject directional innovations above 0.10 m/s² and active
                # rotation rather than interpreting them as gravity.
                # This is conservative gating, not proof of stationarity.
                # General 3D AHRS behavior remains unchanged.
                direction_residual=np.linalg.norm(a-norm*expected)
                if (not planar_gravity_gate or
                        (direction_residual<=.10 and np.linalg.norm(g)<.3)):
                    omega+=1.0*np.cross(a/norm,expected);correction=True
            q=step(q,omega,dt)
        last=t;prev=g
        out=dict(stamp_ns=t,valid=q is not None,accel_norm=float(norm),
                 tilt_correction=correction,yaw_absolute=False,physical_source="imu",
                 epoch=epoch,gap=gap,reinitialized=reinitialized)
        if out["valid"]:out["quat_xyzw"]=q[[1,2,3,0]].tolist()
        yield out
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--imu",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    rows=[json.loads(l) for l in a.imu.read_text().splitlines()]
    out=list(run(rows))
    if not out or not any(r["valid"] for r in out):raise ValueError("no valid AHRS")
    a.output.write_text("".join(json.dumps(r)+"\n" for r in out))
    print("AHRS_RELATIVE",json.dumps(dict(samples=len(out),valid=sum(r["valid"] for r in out),tilt_corrections=sum(r["tilt_correction"] for r in out),yaw_absolute=False,epochs=sum(r["reinitialized"] for r in out),gaps=sum(r["gap"] for r in out),valid_fraction=sum(r["valid"] for r in out)/len(out))),flush=True)
