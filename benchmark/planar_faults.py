"""Deterministic measurement-space faults on recorded normalized streams.
No ground truth input; this is NOT a physics simulation of wheel slip.
"""
import argparse
import csv
import json
import random
from pathlib import Path
PROFILES=("nominal","wheel_scale","imu_bias","flow_bias","wheel_outage","imu_outage","flow_outage","all_outage","wheel_noise","imu_noise","flow_noise")
def inject(rows,profile,seed=0):
    if profile not in PROFILES:raise ValueError("profile")
    if not rows:raise ValueError("empty")
    start,end=int(rows[0][0]),int(rows[-1][0])
    lo=start+(end-start)*25//100;hi=start+(end-start)*40//100
    counts={};out=[];rng=random.Random(seed)
    # Independent zero-mean added measurement noise. Keep configured R unchanged.
    noise={"wheel_noise":("wheel",.5,.5),"imu_noise":("imu",.01,0.),"flow_noise":("flow",.10,.10)}.get(profile)
    for t,k,a,b in rows:
        t=int(t);a=float(a);b=float(b)
        if lo<=t<hi and k!="clock":
            drop=profile=="all_outage" or profile==k+"_outage"
            change=drop or (profile,k) in (("wheel_scale","wheel"),("imu_bias","imu"),("flow_bias","flow"))
            if change:counts[k]=counts.get(k,0)+1
            if drop:continue
            if profile=="wheel_scale" and k=="wheel":a*=1.6;b*=1.6
            if profile=="imu_bias" and k=="imu":a+=.25
            if profile=="flow_bias" and k=="flow":a+=.25;b-=.15
            if noise and k==noise[0]:
                a+=rng.gauss(0.,noise[1]);b+=rng.gauss(0.,noise[2]) if noise[2] else 0.
                counts[k]=counts.get(k,0)+1
        out.append((t,k,a,b))
    if profile!="nominal" and not counts:raise ValueError("no affected data")
    return out,dict(profile=profile,start_ns=lo,end_ns=hi,affected=counts,source="normalized actual data",truth_input=False,seed=seed,added_noise_stddev=list(noise[1:]) if noise else None)
def main():
    p=argparse.ArgumentParser();p.add_argument("--input",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--profile",choices=PROFILES,required=True);p.add_argument("--seed",type=int,default=0);a=p.parse_args()
    with a.input.open() as f:
        r=csv.reader(f)
        if next(r)!=["stamp_ns","kind","v0","v1"]:raise ValueError("header")
        rows=list(r)
    out,meta=inject(rows,a.profile,a.seed)
    with a.output.open("w") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(["stamp_ns","kind","v0","v1"]);w.writerows(out)
    a.output.with_suffix(".fault.json").write_text(json.dumps(meta,indent=2)+"\n")
if __name__=="__main__":main()
