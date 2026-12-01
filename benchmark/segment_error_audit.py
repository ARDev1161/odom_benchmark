"""Evaluator-only phase/path-normalized audit of existing bridge results.

Separate stationary drift from moving segments. Never divide by a near-zero
reference path; report pooled error/path ratio, not mean of unstable ratios.
"""
import argparse
import bisect
import json
import math
import statistics
from pathlib import Path
from collections import defaultdict
from evaluator import load, validate, interpolate, yaw
from evaluate_bridge_pose import pair, MODES, wrap, scores

def quantile(x,p):
    if not x:return None
    s=sorted(x);i=(len(s)-1)*p;j=int(i);return s[j]+(i-j)*(s[min(j+1,len(s)-1)]-s[j])

def path_length(truth,times,lo,hi):
    a=interpolate(truth,times,lo,60_000_000);b=interpolate(truth,times,hi,60_000_000)
    if a is None or b is None:return None
    rows=[dict(a,stamp_ns=lo),*truth[bisect.bisect_right(times,lo):bisect.bisect_left(times,hi)],dict(b,stamp_ns=hi)]
    if any(y["stamp_ns"]-x["stamp_ns"]>60_000_000 for x,y in zip(rows,rows[1:])):return None
    return sum(math.dist(x["xyz"][:2],y["xyz"][:2]) for x,y in zip(rows,rows[1:]))

def summary(rows):
    common=[r for r in rows if r["truth"] is not None and r["path_m"] is not None and all(r[m] is not None for m in MODES)]
    paths=[r["path_m"] for r in common]
    result=dict(requested=len(rows),common=len(common),path_m_median=statistics.median(paths) if paths else None, modes={})
    for m in MODES:
        errors=[math.dist(r[m][:2],r["truth"][:2]) for r in common]
        angular=[math.degrees(abs(wrap(r[m][2]-r["truth"][2]))) for r in common]
        moving=[(e,r["path_m"]) for e,r in zip(errors,common) if r["path_m"]>=.01]
        stationary=[e/(r["horizon_ns"]*1e-9) for e,r in zip(errors,common) if r["path_m"]<.001]
        result["modes"][m]=dict(**scores(common,m),median_translation_m=quantile(errors,.5),p95_translation_m=quantile(errors,.95),
            yaw_rmse_deg=math.sqrt(statistics.fmean(x*x for x in angular)) if angular else None,
            moving_count=len(moving),path_normalized_rmse_pct=100*math.sqrt(sum(e*e for e,p in moving)/sum(p*p for e,p in moving)) if moving else None,
            stationary_count=len(stationary),stationary_drift_rmse_m_s=math.sqrt(statistics.fmean(x*x for x in stationary)) if stationary else None)
    return result

def audit(truth,commands,rows):
    validate(truth,True);times=[r["stamp_ns"] for r in truth];ct=[r["stamp_ns"] for r in commands]
    out=[]
    for r in rows:
        lo=r["anchor_ns"];hi=lo+r["horizon_ns"]
        i=bisect.bisect_right(ct,lo)-1;j=bisect.bisect_left(ct,hi)-1
        phase=commands[i]["phase"] if i>=0 and i==j else "transition_or_preflight"
        out.append(dict(r,path_m=path_length(truth,times,lo,hi),phase=phase))
    return out

def grouped(rows):
    d=defaultdict(list)
    for r in rows:
        d[(r["kind"],r["horizon_ns"],"all")].append(r)
        d[(r["kind"],r["horizon_ns"],r["phase"])].append(r)
    return {"/".join(map(str,k)):summary(v) for k,v in sorted(d.items())}

def main():
    p=argparse.ArgumentParser()
    for arg in ("truth","commands","results","root","output"):
        p.add_argument("--"+arg,type=Path,required=arg=="output")
    a=p.parse_args()
    if a.root:
        from aggregate_bridge import CAPTURES
        captures={n:load(a.root/f"bridge-{n}"/"segment-audit.jsonl") for n in CAPTURES}
        result=dict(captures={n:grouped(v) for n,v in captures.items()},
                    pooled=grouped([r for v in captures.values() for r in v]),
                    treatments={t:grouped([r for n,v in captures.items() if n.rsplit("-",1)[0]==t for r in v]) for t in ("dry","low","asymmetric")})
        print("SEGMENT_PATH_POOLED",json.dumps({k:v for k,v in result["pooled"].items() if k.endswith("/all")},allow_nan=False),flush=True)
    else:
        rows=audit(load(a.truth),json.loads(a.commands.read_text()),pair(load(a.results/"ahrs.pose.jsonl"),load(a.results/"gyro_coast.pose.jsonl")))
        a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in rows))
        result=grouped(rows)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
