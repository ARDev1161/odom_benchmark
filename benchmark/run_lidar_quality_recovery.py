"""Four-policy comparison on identical immutable captures.
Only the evaluator sees truth. No tuning from holdout results.
"""
import argparse
import bisect
import itertools
import json
import math
import subprocess
from pathlib import Path
from evaluator import load,validate,interpolate
from clearpath_rf2o_pairs import truth_delta,wrap
from run_clearpath_replay_matrix import score
from lidar_quality_recovery import filter_events
from export_clearpath_scans import sha


def interval_errors(truth,est,horizon=1_000_000_000):
    validate(est);tt=[r["stamp_ns"] for r in truth];et=[r["stamp_ns"] for r in est]
    # Common, non-overlapping truth time grid; no bridging invalid/gap rows.
    results={};total=0
    for a in range(tt[0],tt[-1]-horizon+1,horizon):
        b=a+horizon
        x=interpolate(truth,tt,a,100_000_000);y=interpolate(truth,tt,b,100_000_000)
        if x is None or y is None:continue
        total+=1
        i=bisect.bisect_right(et,a)-1;j=bisect.bisect_right(et,b)-1
        if i<0 or j<=i or a-et[i]>100_000_000 or b-et[j]>100_000_000:continue
        if any(not e["valid"] or e.get("trajectory_gap",False) for e in est[i:j+1]):continue
        if any(et[k]-et[k-1]>100_000_000 for k in range(i+1,j+1)):continue
        # Compare at the exact publication stamps rather than holding motion.
        X=interpolate(truth,tt,et[i],100_000_000);Y=interpolate(truth,tt,et[j],100_000_000)
        if X is None or Y is None:continue
        d=truth_delta(est[i],est[j]);ref=truth_delta(X,Y)
        results[a]=(math.hypot(d[0]-ref[0],d[1]-ref[1]),abs(wrap(d[2]-ref[2])))
    return total,results


def rms(values,idx):
    return math.sqrt(sum(v[idx]**2 for v in values)/len(values)) if values else None


def run(root,events,quality,exe,out,expected_seed):
    raw=json.loads((events/"events.json").read_text());rec=json.loads((root/"recording.json").read_text())
    if raw["seed"]!=expected_seed or rec["seed"]!=expected_seed or raw["recording_sha256"]!=sha(root/"recording.json"):
        raise ValueError("capture/seed identity")
    if sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash")
    out.mkdir(parents=True,exist_ok=True)
    gated=filter_events(events,quality,out/"filtered")
    truth=load(root/"truth.jsonl");validate(truth,True)
    ids=sorted(raw["sources"])
    lidar=[x for x in ids if x.startswith("lidar")]
    masks=[tuple(lidar),tuple(ids)]+[(k,) for k in lidar] if len(lidar)>1 else [tuple(lidar),tuple(ids)]
    if len(lidar)>1:masks += [tuple(sorted((k,"wheel"))) for k in lidar]
    results=[]
    for backend in ("mherb.ekf","mherb.ukf"):
        for selected in masks:
            mask=",".join(selected);cases=[];windows={}
            for tag,src,profile,meta in (
                ("raw",events,"ungated",raw),("nis",events,"lidar_nis",raw),
                ("quality",out/"filtered","ungated",gated),("quality_nis",out/"filtered","lidar_nis",gated)):
                case=dict(policy=tag)
                # Explicit no-observation status, not invented zeros.
                available=[k for k in selected if meta["counts"].get(k,0)>0]
                stem=backend+"_"+mask.replace(",","+")+"_"+tag
                est=out/(stem+".jsonl");summ=out/(stem+".summary.json")
                subprocess.run([str(exe.resolve()),str(src/"events.csv"),",".join(available) or "none",backend,profile,str(est),str(summ)],check=True)
                s=json.loads(summ.read_text())
                if set(s["sources"])!=set(available) or s["ticks"]!=raw["counts"]["clock"]:
                    raise ValueError("mask or clock changed")
                if any(v["attempted"]!=meta["counts"][k] for k,v in s["sources"].items()):raise ValueError("source count")
                rows=load(est);metrics=score(truth,rows,s["initial_stamp_ns"])
                total,w=interval_errors(truth,rows);windows[tag]=w
                case.update(summary=s,metrics=metrics,requested_sources=list(selected),
                            zero_admitted_sources=sorted(set(selected)-set(available)),rpe_windows=len(w),
                            rpe_total_windows=total,rpe_1s_rmse_m=rms(list(w.values()),0),
                            rpe_1s_yaw_rmse_rad=rms(list(w.values()),1))
                cases.append(case)
            common=set.intersection(*(set(w) for w in windows.values()))
            for case in cases:
                w=windows[case["policy"]];v=[w[k] for k in sorted(common)]
                case.update(common_windows=len(common),common_rpe_1s_rmse_m=rms(v,0),
                            common_rpe_1s_yaw_rmse_rad=rms(v,1))
            results.append(dict(backend=backend,mask=mask,cases=cases))
    report=dict(robot=raw["robot"],seed=raw["seed"],policy=gated["policy"],gate_reports=gated["gate_reports"],
                comparisons=results,production_admitted=False,calibrated=False,
                dataset_role="exploratory" if expected_seed==0 else "independent_seed_holdout")
    (out/"recovery-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("LIDAR_RECOVERY_SURVEY",json.dumps(dict(robot=raw["robot"],seed=raw["seed"],
        gates={k:dict(counts=v["counts"],recoveries=sum(t["state"]=="recovered" for t in v["transitions"]),
                      terminal_quarantined=v["terminal_quarantined"]) for k,v in gated["gate_reports"].items()},
        comparisons=[dict(backend=r["backend"],mask=r["mask"],cases=[dict(policy=c["policy"],
            valid_fraction=c["metrics"]["valid_fraction"],ate_rmse_m=c["metrics"]["ate_rmse_m"],
            rpe_windows=c["rpe_windows"],common_windows=c["common_windows"],common_rpe_1s_rmse_m=c["common_rpe_1s_rmse_m"],
            outliers=sum(x["outliers"] for x in c["summary"]["sources"].values())) for c in r["cases"]]) for r in results]),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for a in ("recording","events","quality","executable","output"):p.add_argument("--"+a,type=Path,required=True)
    p.add_argument("--seed",type=int,required=True)
    a=p.parse_args();run(a.recording,a.events,a.quality,a.executable,a.output,a.seed)
