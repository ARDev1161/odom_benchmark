"""Execute actual libodom replay for every available source subset.
No truth is passed to the executable. Evaluator aligns only the initial gauge,
using first accepted acquisition stamp, never a trajectory fit.
"""
import argparse
import itertools
import json
import math
import subprocess
from pathlib import Path
from evaluator import load,validate,interpolate,yaw,evaluate
from export_clearpath_scans import sha


def masks(sources):
    ordered=sorted(sources)
    return [c for n in range(len(ordered)+1) for c in itertools.combinations(ordered,n)]


def aligned_truth(truth,stamp):
    if not stamp:return truth
    ref=interpolate(truth,[r["stamp_ns"] for r in truth],stamp,100_000_000)
    if ref is None:raise ValueError("initial reference unavailable")
    h=yaw(ref["quat_xyzw"]);x,y,z=ref["xyz"]
    C,S=math.cos(h),math.sin(h)
    result=[]
    for r in truth:
        a,b,c=r["xyz"]
        angle=yaw(r["quat_xyzw"])-h
        result.append(dict(stamp_ns=r["stamp_ns"],xyz=[C*(a-x)+S*(b-y),-S*(a-x)+C*(b-y),c-z],
                           quat_xyzw=[0,0,math.sin(angle/2),math.cos(angle/2)]))
    return result


def run(root,events,exe,out):
    manifest=json.loads((events/"events.json").read_text())
    rec=json.loads((root/"recording.json").read_text())
    if sha(events/"events.csv")!=manifest["events_sha256"] or sha(root/"recording.json")!=manifest["recording_sha256"]:
        raise ValueError("event provenance")
    truth_path=root/"truth.jsonl"
    if sha(truth_path)!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash mismatch")
    truth=load(truth_path);validate(truth,True)
    out.mkdir(parents=True,exist_ok=True)
    results=[]
    for backend in ("mherb.ekf","mherb.ukf"):
        for selected in masks(manifest["sources"]):
            mask=",".join(selected) or "none"
            # NIS comparison is meaningful only for a mask containing LiDAR.
            profiles=("ungated","lidar_nis") if any(k.startswith("lidar") for k in selected) else ("ungated",)
            for profile in profiles:
                stem=backend+"_"+mask.replace(",","+")+"_"+profile
                est=out/(stem+".jsonl");summary=out/(stem+".summary.json")
                subprocess.run([str(exe.resolve()),str(events/"events.csv"),mask,backend,profile,str(est),str(summary)],check=True)
                s=json.loads(summary.read_text())
                if set(s["sources"])!=set(selected) or any(s["sources"][k]["attempted"]!=manifest["counts"][k] for k in selected):
                    raise ValueError("mask did not consume identical source events")
                if s["ticks"]!=manifest["counts"]["clock"]:raise ValueError("clock grid changed")
                metrics=evaluate(aligned_truth(truth,s["initial_stamp_ns"]),load(est))
                metrics["initial_gauge_stamp_ns"]=s["initial_stamp_ns"]
                metrics["truth_reference"]="Gazebo model pose; model/base identity not independently verified"
                (out/(stem+".metrics.json")).write_text(json.dumps(metrics,indent=2,allow_nan=False)+"\n")
                results.append(dict(summary=s,metrics=metrics))
    report=dict(robot=manifest["robot"],seed=manifest["seed"],source_count=len(manifest["sources"]),
                mask_count=2**len(manifest["sources"]),case_count=len(results),results=results,
                events_sha256=manifest["events_sha256"],covariance_status="uncalibrated_pilot",
                calibration_status="not_assessed",production_admitted=False)
    (out/"matrix-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_MULTISOURCE_REPLAY",json.dumps(dict(robot=report["robot"],seed=report["seed"],
        mask_count=report["mask_count"],case_count=report["case_count"],
        cases=[dict(mask=r["summary"]["mask"],backend=r["summary"]["backend"],profile=r["summary"]["profile"],
                    valid_fraction=r["metrics"]["valid_fraction"],ate_rmse_m=r["metrics"]["ate_rmse_m"],
                    sources=r["summary"]["sources"]) for r in results]),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","executable","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();run(a.recording,a.events,a.executable,a.output)
