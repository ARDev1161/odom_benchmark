"""Causal yaw integrity audit. No evaluator poses, commands or estimator input.
A disagreement between two families cannot identify the faulty one.
"""
import argparse
import csv
import json
import math
from collections import Counter,deque
from pathlib import Path
from camera_joint_covariance import sha
from evaluator import load
from replay_joint_camera import camera_pairs,derive,HEADER
from three_source_continuity import remove

NS=1_000_000_000
WINDOW=100_000_000
PERSIST=100_000_000
AGREE=.08
DISAGREE=.15
HOLD=10*NS

class History:
    def __init__(self):self.q=deque()
    def push(self,t,v):
        if not math.isfinite(v) or self.q and t<=self.q[-1][0]:raise ValueError("history order")
        self.q.append((t,v))
        while len(self.q)>1 and self.q[1][0]<t-500_000_000:self.q.popleft()
    def mean(self,a,b,age):
        if b<=a or not self.q or self.q[0][0]>a:return None
        t=a;total=0.;prev=None
        for stamp,value in self.q:
            if stamp<=a:prev=(stamp,value);continue
            if prev is None:return None
            end=min(stamp,b)
            if end-prev[0]>age:return None
            total+=(end-t)*prev[1];t=end
            if t==b:return total/(b-a)
            prev=(stamp,value)
        if prev is None or b-prev[0]>age:return None
        return (total+(b-t)*prev[1])/(b-a)

def classify(w,g,c):
    wg,wc,gc=abs(w-g),abs(w-c),abs(g-c)
    if wg<=AGREE and min(wc,gc)>=DISAGREE:return "flow"
    if wc<=AGREE and min(wg,gc)>=DISAGREE:return "imu"
    if gc<=AGREE and min(wg,wc)>=DISAGREE:return "wheel"
    return None

class Integrity:
    def __init__(self):
        self.wheel=History();self.imu=History()
        self.culprit=None;self.corroborated=None;self.good=0
        self.last_camera=None;self.disagree_since=None
    def camera(self,a,b,c):
        if self.last_camera is not None and b<=self.last_camera:raise ValueError("camera order")
        if self.last_camera is not None and b-self.last_camera>250_000_000:self.good=0
        self.last_camera=b
        w=self.wheel.mean(a,b,100_000_000);g=self.imu.mean(a,b,30_000_000)
        if w is None or g is None:self.good=0;return
        vote=classify(w,g,c)
        if vote:
            self.good=0
            if self.culprit and b-self.corroborated<=HOLD and self.culprit!=vote:
                self.culprit=None;self.corroborated=None
            else:self.culprit=vote;self.corroborated=b
        elif max(abs(w-g),abs(w-c),abs(g-c))<=AGREE:
            self.good+=1
            if self.good>=3:self.culprit=None;self.corroborated=None
        else:self.good=0
    def state(self,t):
        w=self.wheel.mean(t-WINDOW,t,100_000_000);g=self.imu.mean(t-WINDOW,t,30_000_000)
        if w is None or g is None:
            self.disagree_since=None;return "insufficient"
        d=abs(w-g)
        if d<=AGREE:
            self.disagree_since=None;return "consistent"
        if d<DISAGREE:
            self.disagree_since=None;return "uncertain"
        if self.disagree_since is None:self.disagree_since=t
        if t-self.disagree_since<PERSIST:return "pending"
        if self.culprit in ("wheel","imu") and self.corroborated is not None and 0<=t-self.corroborated<=HOLD:
            return "attributed_"+self.culprit
        return "ambiguous"

def audit(rows,lo,hi):
    policy=Integrity();counts={k:Counter() for k in ("before","during","after")}
    first={};n=0;last=None
    for row in rows:
        t=int(row["stamp_ns"]);k=row["source"]
        if last is not None and t<last:raise ValueError("event order")
        last=t
        if k=="wheel":policy.wheel.push(t,float(row["wz"]))
        elif k=="imu":policy.imu.push(t,float(row["wz"]))
        elif k=="flow":policy.camera(int(row["start_ns"]),t,float(row["wz"]))
        elif k=="clock":
            state=policy.state(t);phase="before" if t<lo else "during" if t<hi else "after"
            counts[phase][state]+=1;n+=1
            if phase=="during":first.setdefault(state,t-lo)
        else:raise ValueError("unexpected physical source")
    if n<10 or not all(counts.values()):raise ValueError("clock coverage")
    return dict(ticks=n,phase_counts=counts,first_during_ns=first)

def run(events,raw,out,world,route):
    m=json.loads((events/"events.json").read_text())
    if m["world"]!=world or m["route"]!=route or m["robot"]!="turtlebot3" or m["seed"]!=0:raise ValueError("fixture identity")
    if sha(events/"events.csv")!=m["events_sha256"] or sha(raw)!=m["flow_pairs_sha256"]:raise ValueError("fixture hashes")
    if m["window_policy"]!="capture_motion_ready_no_crossing_intervals":raise ValueError("readiness")
    floor=m["evaluation_window_start_ns"];lo=floor+30*NS;hi=lo+10*NS
    with (events/"events.csv").open() as f:
        rd=csv.DictReader(f)
        if rd.fieldnames!=HEADER:raise ValueError("schema")
        allrows=list(rd)
    if dict(Counter(r["source"] for r in allrows))!=m["counts"]:raise ValueError("counts")
    rows=[r for r in allrows if r["source"] in ("wheel","imu","flow","clock")]
    pairs=camera_pairs(load(raw),floor)
    scenarios=[("nominal","nominal",(),lo,hi),("gyro_bias","gyro_bias",(),lo,hi),
      ("wheel_bias","wheel_yaw_bias",(),lo,hi),("flow_bias","camera_yaw_bias",(),lo,hi),
      ("gyro_bias_no_flow","gyro_bias",("flow",),lo,hi),
      ("wheel_bias_no_flow","wheel_yaw_bias",("flow",),lo,hi),
      ("gyro_bias_then_flow_loss","gyro_bias",("flow",),lo+2*NS,hi-2*NS),
      ("wheel_bias_then_flow_loss","wheel_yaw_bias",("flow",),lo+2*NS,hi-2*NS),
      ("drop_imu","nominal",("imu",),lo,hi),("drop_wheel","nominal",("wheel",),lo,hi),
      ("drop_all","nominal",("wheel","imu","flow"),lo,hi)]
    results={}
    for name,fault,disabled,a,b in scenarios:
        data,changed=derive(rows,pairs,True,fault,lo,hi)
        data,removed=remove(data,disabled,a,b)
        results[name]=dict(**audit(data,lo,hi),corrupted=changed,removed=removed)
        if results[name]["ticks"]!=m["counts"]["clock"]:raise ValueError("changed clock support")
    out.mkdir(parents=True,exist_ok=True)
    report=dict(world=world,route=route,seed=m["seed"],scope="integrity diagnostic, not estimator validity or fault attribution guarantee",
                parameters=dict(window_ns=WINDOW,persistence_ns=PERSIST,agree_rad_s=AGREE,disagree_rad_s=DISAGREE,hold_ns=HOLD),
                events_sha256=m["events_sha256"],results=results)
    (out/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("YAW_INTEGRITY",json.dumps(report,allow_nan=False),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("events","raw","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.events,a.raw,a.output,a.world,a.route)
