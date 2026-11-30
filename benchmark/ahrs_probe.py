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
def run(rows):
    q=None;last=None;prev=None;gap=False
    for r in rows:
        t=r["stamp_ns"];a=np.array(r["accel"]);g=np.array(r["gyro"])
        if not np.isfinite(a).all() or not np.isfinite(g).all() or (last is not None and t<=last):raise ValueError("IMU data")
        norm=np.linalg.norm(a);usable=abs(norm-9.81)<.8
        if q is None and usable:q=tilt(a)
        elif q is not None and last is not None:
            dt=(t-last)/1e9
            if dt>.05:gap=True
            if not gap:
                omega=(g+prev)/2
                if usable:
                    expected=rotate(conj(q),np.array([0.,0.,1.]))
                    omega+=1.0*np.cross(a/norm,expected)
                q=step(q,omega,dt)
        last=t;prev=g
        out=dict(stamp_ns=t,valid=q is not None and not gap,accel_norm=float(norm),
                 tilt_correction=bool(usable),yaw_absolute=False,physical_source="imu")
        if out["valid"]:out["quat_xyzw"]=q[[1,2,3,0]].tolist()
        yield out
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--imu",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    rows=[json.loads(l) for l in a.imu.read_text().splitlines()]
    out=list(run(rows))
    if not out or not any(r["valid"] for r in out):raise ValueError("no valid AHRS")
    a.output.write_text("".join(json.dumps(r)+"\n" for r in out))
    print("AHRS_RELATIVE",json.dumps(dict(samples=len(out),valid=sum(r["valid"] for r in out),tilt_corrections=sum(r["tilt_correction"] for r in out),yaw_absolute=False)),flush=True)
