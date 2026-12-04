"""Evaluator-only attitude/acceleration audit on exact original sensor times."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from evaluator import load,validate,interpolate
from diagnose_odometry import gravity_body,tilt_error
from flow_anchor_validation import world_imu
from diagnose_anchor_propagation import error_attribution,summarize
from evaluate_bridge_pose import scores

def audit(path,truth,times,lo,hi):
    groups={}
    with path.open() as f:
        for r in csv.DictReader(f):
            if r["valid"]!="1":continue
            t=int(r["stamp_ns"])
            ref=interpolate(truth,times,t,60_000_000)
            if ref is None:continue
            label="stationary" if lo<=t<hi else "other"
            d=groups.setdefault(label,[])
            q=[float(r[k]) for k in ("coast_x","coast_y","coast_z","coast_w")]
            g=gravity_body(q);actual=gravity_body(ref["quat_xyzw"])
            _,acc=world_imu(r)
            d.append((t,tilt_error(g,actual),acc))
    result={}
    for label,rows in groups.items():
        result[label]=dict(samples=len(rows),first_ns=rows[0][0],
            tilt_rmse_deg=math.sqrt(statistics.fmean(r[1]**2 for r in rows)),
            horizontal_accel_mean_m_s2=[statistics.fmean(r[2][i] for r in rows) for i in (0,1)])
    return result
def main():
    p=argparse.ArgumentParser()
    for k in ("recording","baseline","candidate","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();truth=load(a.recording/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    commands=json.loads((a.recording/"commands.json").read_text())
    lo=commands[0]["stamp_ns"]+500_000_000;hi=commands[1]["stamp_ns"]-100_000_000
    result=dict(orientation={m:audit(path,truth,times,lo,hi) for m,path in
        (("baseline",a.recording/"imu_full.csv"),("settled",a.candidate/"imu_full.csv"))})
    def idx(path):
        rows=load(path);d={(r["kind"],r["anchor_ns"],r["horizon_ns"]):r for r in rows}
        if len(d)!=len(rows):raise ValueError("duplicate")
        return d
    b=idx(a.baseline/"corrected.predictions.jsonl");c=idx(a.candidate/"settled.predictions.jsonl")
    if b.keys()!=c.keys():raise ValueError("changed anchors")
    pairs=[]
    for k,r in b.items():
        s=c[k]
        if any(r[f]!=s[f] for f in ("anchor_vx","anchor_vy")):raise ValueError("changed anchor velocity")
        x=error_attribution(r,truth,times);y=error_attribution(s,truth,times)
        if x is not None and y is not None:pairs.append((x,y))
    result.update(requested=len(b),valid_baseline=sum(r["valid"] for r in b.values()),
        valid_settled=sum(r["valid"] for r in c.values()),common=len(pairs),
        baseline=summarize([r[0] for r in pairs]),settled=summarize([r[1] for r in pairs]))
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("SETTLED_IMU_AB",json.dumps(result,allow_nan=False),flush=True)
if __name__=="__main__":main()
