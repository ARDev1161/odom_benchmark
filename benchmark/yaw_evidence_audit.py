"""Offline diagnosis of the frozen #67 yaw-consensus decision.

This is not a fusion policy. Uses the same causal ZOH history and thresholds
as #67, records independent per-LiDAR votes and family-level attribution.
Injected fault labels are used only for scoring, not attribution. No truth.
"""
import argparse
import bisect
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path

AGREE=.08
DISAGREE=.15
HISTORY=500_000_000
EXPIRY=300_000_000
HEADER=["stamp_ns","source","model","start_ns","vx","vy","wz"]

def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

class History:
    def __init__(self):
        self.t=[];self.v=[]
    def push(self,t,v):
        if t<=0 or (self.t and t<=self.t[-1]):raise ValueError("source order")
        self.t.append(t);self.v.append(v)
        while len(self.t)>1 and self.t[1]<t-HISTORY:
            self.t.pop(0);self.v.pop(0)
    def mean(self,a,b,age):
        i=bisect.bisect_right(self.t,a)-1
        if i<0 or b<=a:return None
        total=0.
        while a<b:
            end=min(b,self.t[i+1]) if i+1<len(self.t) else b
            if end-self.t[i]>age:return None
            total+=(end-a)*self.v[i]
            a=end;i+=1
        return total

def classify(w,g,l):
    wg,wl,gl=abs(w-g),abs(w-l),abs(g-l)
    if wg<=AGREE and wl>=DISAGREE and gl>=DISAGREE:return "lidar"
    if wl<=AGREE and wg>=DISAGREE and gl>=DISAGREE:return "gyro"
    if gl<=AGREE and wg>=DISAGREE and wl>=DISAGREE:return "wheel"
    return "ambiguous"

def family(votes,lidars,t):
    if any(k not in votes or t-votes[k][0]>EXPIRY for k in lidars):return "missing_lidar"
    v={votes[k][1] for k in lidars}
    return next(iter(v)) if len(v)==1 else "family_disagreement"

def audit(rows,lidars,start,end,fault):
    wheel,gyro=History(),History()
    votes={}
    phases={k:Counter() for k in ("before","during","after")}
    pair_counts={k:{l:Counter() for l in lidars} for k in phases}
    expected={"gyro_bias":"gyro","wheel_yaw_bias":"wheel"}.get(fault)
    # Score duration on the original clock grid, not count of LiDAR updates.
    last_clock=None;duration={k:Counter() for k in phases}
    for row in rows:
        t=int(row["stamp_ns"]);source=row["source"]
        phase="before" if t<start else "during" if t<end else "after"
        if source=="wheel":
            wheel.push(t,float(row["wz"])+(.25 if fault=="wheel_yaw_bias" and phase=="during" else 0.))
        elif source=="imu":
            gyro.push(t,float(row["wz"])+(.25 if fault=="gyro_bias" and phase=="during" else 0.))
        elif source in lidars:
            a=int(row["start_ns"]);w=wheel.mean(a,t,100_000_000);g=gyro.mean(a,t,30_000_000)
            if w is None or g is None:
                v="missing_wheel_and_gyro" if w is None and g is None else "missing_wheel" if w is None else "missing_gyro"
            else:v=classify(w/(t-a),g/(t-a),float(row["wz"]))
            votes[source]=(t,v);pair_counts[phase][source][v]+=1
        elif source=="clock":
            v=family(votes,lidars,t)
            phases[phase][v]+=1
            label=expected if phase=="during" else None
            key=("correct" if v==label else "wrong") if v in ("wheel","gyro","lidar") else "unattributed"
            # Count attribution, not actual accuracy; outside injected faults,
            # a LiDAR vote can reflect a real sensor failure, not a false alarm.
            phases[phase]["decision_"+key]+=1
            if last_clock is not None and t>last_clock:
                # Attribute elapsed interval to previous causal clock decision.
                prev_phase,prev_key=prev
                for p,lo,hi in (("before",last_clock,min(t,start)),("during",max(last_clock,start),min(t,end)),("after",max(last_clock,end),t)):
                    if hi>lo:duration[p][prev_key]+=hi-lo
            last_clock=t;prev=(phase,v)
    return dict(clock_decisions=phases,pair_decisions=pair_counts,duration_ns=duration)

def run(root,events,out,robot,world):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    if m["robot"]!=robot or sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"]:
        raise ValueError("source identity")
    if json.loads((root/"route-result.json").read_text())["world"]!=world:raise ValueError("world identity")
    start=rec["motion_start_ns"]+30_000_000_000;end=start+10_000_000_000
    lidars=sorted(k for k,v in m["sources"].items() if v["model"]=="lidar_twist_se2")
    if not lidars:raise ValueError("no physical lidar")
    reports={}
    for fault in ("nominal","wheel_yaw_bias","gyro_bias"):
        with (events/"events.csv").open(newline="") as f:
            reader=csv.DictReader(f)
            if reader.fieldnames!=HEADER:raise ValueError("header")
            reports[fault]=audit(reader,lidars,start,end,fault)
    result=dict(robot=robot,world=world,seed=rec["seed"],events_sha256=m["events_sha256"],fault_start_ns=start,
                fault_end_ns=end,scope="offline_attribution_diagnosis_not_accuracy_or_production",reports=reports)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+"\n")
    print("YAW_EVIDENCE_AUDIT",json.dumps(result),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("robot","world"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.recording,a.events,a.output,a.robot,a.world)
