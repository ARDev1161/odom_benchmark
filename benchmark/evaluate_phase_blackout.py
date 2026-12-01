"""Evaluate phase-specific camera failures at fixed age from outage onset.

Existing bridge reports at anchor-relative horizons. To avoid understating
outage duration, this audit reports both anchor horizon and actual duration
since cutoff. No results at a horizon before the cutoff count as an outage.
"""
import argparse
import json
import math
from pathlib import Path
from evaluator import load
from evaluate_bridge_pose import pair, MODES, scores
from segment_error_audit import path_length
from evaluator import validate

def enrich(plan,rows,truth):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    by={r["anchor_ns"]:r for r in plan if r["status"]=="available"}
    if len(by)!=sum(r["status"]=="available" for r in plan):raise ValueError("duplicate planned anchor")
    out=[]
    for r in rows:
        p=by[r["anchor_ns"]];age=p["anchor_age_ns"]
        if r["horizon_ns"]<=age:continue
        hi=r["anchor_ns"]+r["horizon_ns"]
        out.append(dict(r,phase=p["phase"],offset_ns=p["offset_ns"],anchor_age_ns=age,
            actual_outage_ns=r["horizon_ns"]-age,path_m=path_length(truth,times,r["anchor_ns"],hi)))
    return out

def summary(plan,rows):
    from evaluate_bridge import HORIZONS
    result={}
    for phase in ("all",*sorted({r["phase"] for r in plan})):
        selected=[p for p in plan if phase=="all" or p["phase"]==phase]
        report={}
        for h in HORIZONS:
            chosen=[r for r in rows if r["horizon_ns"]==h and (phase=="all" or r["phase"]==phase)]
            common=[r for r in chosen if r["truth"] is not None and all(r[m] is not None for m in MODES)]
            report[str(h)]=dict(scheduled=len(selected),anchor_available=sum(p["status"]=="available" for p in selected),
                after_cutoff=len(chosen),common=len(common),
                mean_actual_outage_s=sum(r["actual_outage_ns"]*1e-9 for r in common)/len(common) if common else None,
                all_support={m:scores(chosen,m) for m in MODES},common_support={m:scores(common,m) for m in MODES})
        result[phase]=report
    return result

def main():
    p=argparse.ArgumentParser()
    for k in ("recording","results","root","output"):p.add_argument("--"+k,type=Path,required=k=="output")
    a=p.parse_args()
    if a.root:
        from aggregate_bridge import CAPTURES
        plans={n:json.loads((a.root/f"blackout-{n}"/"schedule.json").read_text()) for n in CAPTURES}
        rows={n:load(a.root/f"blackout-{n}"/"phase-results.jsonl") for n in CAPTURES}
        result=dict(pooled=summary([p for v in plans.values() for p in v],[r for v in rows.values() for r in v]),
            captures={n:summary(plans[n],rows[n]) for n in CAPTURES},
            treatments={t:summary([p for n,v in plans.items() if n.rsplit("-",1)[0]==t for p in v],
                                  [r for n,v in rows.items() if n.rsplit("-",1)[0]==t for r in v]) for t in ("dry","low","asymmetric")})
        print("PHASE_BLACKOUT_POOLED",json.dumps(result["pooled"],allow_nan=False),flush=True)
    else:
        plan=json.loads((a.results/"schedule.json").read_text())
        rows=enrich(plan,pair(load(a.results/"ahrs.pose.jsonl"),load(a.results/"gyro_coast.pose.jsonl")),load(a.recording/"truth.jsonl"))
        (a.results/"phase-results.jsonl").write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in rows))
        result=summary(plan,rows)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
