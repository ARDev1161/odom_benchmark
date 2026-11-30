"""Check actual libodom dispositions, covariance and recovery on injected fixes."""
import argparse
import json
import math
from pathlib import Path
from evaluator import load
def check(injection,processed,profile):
    if len(injection)!=len(processed):raise ValueError("sample count")
    counts={};invalid=0;post=0;biased=0;start=injection[0]["stamp_ns"]
    for d,p in zip(injection,processed):
        if d["stamp_ns"]!=p["stamp_ns"]:raise ValueError("stamp mismatch")
        kind=d["kind"];status=p["kind"]
        counts[status]=counts.get(status,0)+1
        if kind in ("original_no_fix","injected_no_fix"):
            if status!="no_fix":raise ValueError("no-fix admitted")
            if kind=="injected_no_fix":invalid+=1
        else:
            if status!="observation":raise ValueError("known conditional covariance rejected")
            if not all(math.isfinite(v) for v in p["xy"]+p["covariance"]):raise ValueError("nonfinite observation")
            if min(p["covariance"][0],p["covariance"][3])<=0:raise ValueError("invalid covariance")
            if p["stamp_ns"]-start>=6_000_000_000:post+=1
            if kind=="multipath":biased+=1
    if profile=="outage" and (invalid==0 or post==0):raise ValueError("missing actual outage/recovery")
    if profile=="multipath" and biased==0:raise ValueError("missing bias interval")
    return dict(profile=profile,counts=counts,injected_no_fix=invalid,post_interval_observations=post,
                unmodeled_multipath_admitted=biased,fusion_tested=False)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--injection",type=Path,required=True);p.add_argument("--processed",type=Path,required=True)
    p.add_argument("--profile",required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    r=check(load(a.injection),load(a.processed),a.profile);a.output.write_text(json.dumps(r,indent=2)+"\n")
    print("GNSS_NOISE_CHECK",json.dumps(r),flush=True)
