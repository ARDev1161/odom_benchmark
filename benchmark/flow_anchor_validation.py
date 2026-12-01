"""Causal flow-anchor corrections for the planar pilot (experimental).

An image pair measures interval-average camera velocity, not endpoint
axle velocity. Correct the lever and endpoint using the observed IMU only.
No truth, wheel, commands or future IMU samples in this producer.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
from collections import Counter

GAP=20_000_000
END_AGE=10_000_000
YAW_GATE_RAD=.015
CONSISTENCY_M_S=.08
PREVIOUS_MAX_NS=250_000_000
CAMERA_X=.17

def rot(a,v):
    c,s=math.cos(a),math.sin(a)
    return c*v[0]-s*v[1],s*v[0]+c*v[1]

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def add(a,b):return tuple(x+y for x,y in zip(a,b))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def scale(a,k):return tuple(k*x for x in a)

def world_imu(r):
    q=[float(r[k]) for k in ("coast_w","coast_x","coast_y","coast_z")]
    f=[float(r[k]) for k in ("fx","fy","fz")]
    if not all(math.isfinite(x) for x in q+f):raise ValueError("nonfinite IMU")
    w,x,y,z=q
    if abs(sum(v*v for v in q)-1)>1e-5:raise ValueError("quaternion")
    # q maps IMU/body to locally level frame, coincident pinned IMU origin.
    ax=(1-2*(y*y+z*z))*f[0]+2*(x*y-w*z)*f[1]+2*(x*z+w*y)*f[2]
    ay=2*(x*y+w*z)*f[0]+(1-2*(x*x+z*z))*f[1]+2*(y*z-w*x)*f[2]
    yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    return yaw,(ax,ay)

class Imu:
    def __init__(self,rows):
        self.t=[];self.v=[]
        for r in rows:
            t=int(r["stamp_ns"])
            if self.t and t<=self.t[-1]:raise ValueError("IMU order")
            self.t.append(t)
            self.v.append((int(r["epoch"]),*world_imu(r)) if r["valid"]=="1" else None)
    def at(self,t,cutoff):
        # Endpoint hold is bounded, and the right bracket must have arrived
        # no later than the flow endpoint. No use of samples after cutoff.
        i=bisect.bisect_right(self.t,t)-1
        if i<0 or self.v[i] is None:return None
        if self.t[i]==t:return self.v[i]
        if i+1>=len(self.t) or self.t[i+1]>cutoff:
            return self.v[i] if t-self.t[i]<=END_AGE else None
        a,b=self.v[i],self.v[i+1];dt=self.t[i+1]-self.t[i]
        if b is None or a[0]!=b[0] or dt>GAP:return None
        u=(t-self.t[i])/dt
        return a[0],a[1]+u*wrap(b[1]-a[1]),add(scale(a[2],1-u),scale(b[2],u))
    def interval(self,lo,hi,weighted=False):
        if hi<=lo:return None
        grid=[lo,*self.t[bisect.bisect_right(self.t,lo):bisect.bisect_left(self.t,hi)],hi]
        vals=[self.at(t,hi) for t in grid]
        if any(v is None for v in vals) or len({v[0] for v in vals})!=1:return None
        if any(b-a>GAP for a,b in zip(grid,grid[1:])):return None
        total=(0.,0.)
        for a,b,u,v in zip(grid,grid[1:],vals,vals[1:]):
            # Exact integral for linearly interpolated acceleration times
            # a linearly increasing weight, with bounded endpoint hold.
            wa,wb=((a-lo)/(hi-lo),(b-lo)/(hi-lo)) if weighted else (1.,1.)
            weighted_sum=add(scale(u[2],2*wa+wb),scale(v[2],wa+2*wb))
            total=add(total,scale(weighted_sum,(b-a)*1e-9/6))
        return vals[0],vals[-1],total

def correct(r,imu):
    lo,t=r["start_ns"],r["stamp_ns"];dt=(t-lo)*1e-9
    if not .025<=dt<=.15:return None,"duration"
    k=imu.interval(lo,t,weighted=True)
    if k is None:return None,"imu_gap"
    a,b,correction=k
    dyaw=wrap(b[1]-a[1]);image_yaw=r["wz"]*dt
    # Flow midpoint axes are approximate; reconstruct world mean, then
    # subtract exact planar displacement of the camera lever over the pair.
    mid=a[1]+.5*dyaw
    camera=rot(mid,(r["vx"],r["vy"]))
    lever=scale(sub(rot(b[1],(CAMERA_X,0.)),rot(a[1],(CAMERA_X,0.))),1/dt)
    world=add(sub(camera,lever),correction)
    return dict(t=t,epoch=b[0],yaw=b[1],world=world,body=rot(-b[1],world),
                yaw_error=abs(wrap(image_yaw-dyaw)),
                correction_m_s=math.hypot(*correction)),"ok"

def produce(flow,imu,anchors):
    history=[];diagnostics={};by_t={}
    last=None
    for r in flow:
        t=r["stamp_ns"]
        if last is not None and t<=last:raise ValueError("flow order")
        last=t
        if r["reason"]!="ok":continue
        cur,reason=correct(r,imu)
        if cur is None:
            diagnostics[t]=dict(stamp_ns=t,reason=reason);continue
        trusted=cur["yaw_error"]<=YAW_GATE_RAD
        prior=None
        # Independent non-overlapping pairs. A previous endpoint is moved
        # to the current time using only intervening IMU, not wheel speeds.
        for old in reversed(history):
            if t-old["t"]>PREVIOUS_MAX_NS:break
            if old["t"]>r["start_ns"] or old["epoch"]!=cur["epoch"]:continue
            k=imu.interval(old["t"],t)
            if k is not None:
                prior=math.dist(add(old["world"],k[2]),cur["world"]);break
        verified=trusted and prior is not None and prior<=CONSISTENCY_M_S
        if trusted:history.append(cur)
        by_t[t]=(cur,verified)
        diagnostics[t]=dict(stamp_ns=t,start_ns=r["start_ns"],reason="ok" if verified else
            "yaw_disagree" if not trusted else "no_previous_pair" if prior is None else "velocity_disagree",
            yaw_error_rad=cur["yaw_error"],prior_disagreement_m_s=prior,
            correction_m_s=cur["correction_m_s"],corrected_vx=cur["body"][0],corrected_vy=cur["body"][1],
            fit_quality=r.get("quality"),fit_residual_px=r.get("residual_px"))
    corrected=[];verified=[];selected=[]
    for r in anchors:
        t=int(r["stamp_ns"]);d=diagnostics.get(t,dict(stamp_ns=t,reason="missing_pair"))
        selected.append(dict(d,kind=r["kind"],baseline_vx=float(r["vx"]),baseline_vy=float(r["vy"])))
        if t not in by_t:continue
        cur,valid=by_t[t]
        row=dict(r,vx=cur["body"][0],vy=cur["body"][1])
        corrected.append(row)
        if valid:verified.append(row)
    return corrected,verified,selected

def main():
    p=argparse.ArgumentParser()
    for k in ("flow","imu","anchors","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    flow=[json.loads(l) for l in a.flow.read_text().splitlines()]
    with a.imu.open() as f:imu=Imu(csv.DictReader(f))
    with a.anchors.open() as f:anchors=list(csv.DictReader(f))
    corrected,verified,diag=produce(flow,imu,anchors)
    for mode,rows in (("corrected",corrected),("verified",verified)):
        with (a.output/(mode+".anchors.csv")).open("w") as f:
            w=csv.DictWriter(f,fieldnames=("kind","stamp_ns","vx","vy","error_m_s"),lineterminator="\n")
            w.writeheader();w.writerows(rows)
    (a.output/"anchor-diagnostics.jsonl").write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in diag))
    print("FLOW_ANCHOR_ADMISSION",json.dumps(dict(requested=len(anchors),corrected=len(corrected),verified=len(verified),reasons=Counter(r["reason"] for r in diag))),flush=True)
if __name__=="__main__":main()
