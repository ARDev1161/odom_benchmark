"""Fixed fault injection schedule; no truth or sensor value affects timing.

Pick the last accepted camera pair before each predeclared cutoff. The
estimator receives only that anchor and IMU thereafter. This is an isolated
short-outage replay, not simultaneous faults in one continuous trajectory.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

OFFSETS_NS=(0,650_000_000)
MAX_AGE_NS=250_000_000
PHASES=("start","cruise","brake","turn_left","turn_right","spin","stop","reverse","reverse_to_forward","turn_brake","final_stop")

def select(flow,commands):
    accepted=[r for r in flow if r["reason"]=="ok"]
    times=[r["stamp_ns"] for r in accepted]
    if any(b<=a for a,b in zip(times,times[1:])):raise ValueError("flow order")
    ct={r["phase"]:r["stamp_ns"] for r in commands}
    if any(p not in ct for p in PHASES):raise ValueError("missing phase")
    anchors=[];plan=[];seen=set()
    for phase in PHASES:
        for offset in OFFSETS_NS:
            cutoff=ct[phase]+offset
            i=bisect.bisect_left(times,cutoff)-1
            row=dict(phase=phase,offset_ns=offset,cutoff_ns=cutoff,anchor_ns=None,status="missing")
            if i>=0 and cutoff-times[i]<=MAX_AGE_NS:
                r=accepted[i];t=r["stamp_ns"];dt=(t-r["start_ns"])*1e-9
                if not .025<=dt<=.15:raise ValueError("flow interval")
                if t in seen:raise ValueError("duplicate anchor across fault schedule")
                seen.add(t)
                x,y=r["vx"],r["vy"]-.17*r["wz"];angle=.5*r["wz"]*dt;c,s=math.cos(angle),math.sin(angle)
                anchors.append(dict(kind="dropout",stamp_ns=t,vx=c*x+s*y,vy=-s*x+c*y,error_m_s=.10))
                row.update(anchor_ns=t,anchor_age_ns=cutoff-t,status="available")
            plan.append(row)
    return anchors,plan

def main():
    p=argparse.ArgumentParser()
    for k in ("flow","commands","output","schedule"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();flow=[json.loads(l) for l in a.flow.read_text().splitlines()]
    anchors,plan=select(flow,json.loads(a.commands.read_text()))
    with a.output.open("w") as f:
        w=csv.DictWriter(f,fieldnames=("kind","stamp_ns","vx","vy","error_m_s"),lineterminator="\n");w.writeheader();w.writerows(anchors)
    a.schedule.write_text(json.dumps(plan,indent=2)+"\n")
    print("PHASE_BLACKOUT_SCHEDULE",json.dumps(dict(requested=len(plan),available=len(anchors))),flush=True)
    if not anchors:raise ValueError("no usable anchor")
if __name__=="__main__":main()
