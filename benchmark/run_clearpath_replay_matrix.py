"""Execute actual libodom replay for every available source subset.
No truth is passed to the executable. Evaluator aligns only the initial gauge,
using first accepted acquisition stamp, never a trajectory fit.
"""
import argparse
import bisect
import itertools
import json
import math
import subprocess
from pathlib import Path
from evaluator import load,validate,interpolate,yaw,evaluate
from export_clearpath_scans import sha
from replay_window import trajectory_integrity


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


def score(truth,estimates,stamp,window_start_ns=None):
    # The first accepted observation can precede the first evaluator truth
    # message. Never move the estimator origin to a later pose or fit a gauge.
    times=[r["stamp_ns"] for r in truth]
    floor=bisect.bisect_left(times,window_start_ns) if window_start_ns is not None else 0
    if floor>=len(truth):raise ValueError("empty reference evaluation window")
    if not stamp or interpolate(truth,times,stamp,100_000_000) is not None:
        result=evaluate(aligned_truth(truth,stamp)[floor:],estimates)
        result["absolute_gauge_status"]="available" if stamp else "no_observation"
        return result
    validate(estimates)
    etimes=[r["stamp_ns"] for r in estimates]
    counts=dict(fresh=0,invalid=0,missing=0)
    for t in times[floor:]:
        i=bisect.bisect_right(etimes,t)-1
        key="missing" if i<0 or t-etimes[i]>100_000_000 else ("fresh" if estimates[i]["valid"] else "invalid")
        counts[key]+=1
    return dict(space="se2",estimate_samples=len(estimates),matched_valid_samples=0,
                valid_samples_without_truth=sum(r["valid"] and interpolate(truth,times,r["stamp_ns"],100_000_000) is None for r in estimates),
                truth_samples=len(truth)-floor,valid_fraction=counts["fresh"]/(len(truth)-floor),
                invalid_fraction=counts["invalid"]/(len(truth)-floor),missing_fraction=counts["missing"]/(len(truth)-floor),
                ate_rmse_m=None,orientation_rmse_rad=None,max_error_m=None,
                absolute_gauge_status="initial_truth_unavailable")


def run(root,events,exe,out):
    manifest=json.loads((events/"events.json").read_text())
    rec=json.loads((root/"recording.json").read_text())
    if sha(events/"events.csv")!=manifest["events_sha256"] or sha(root/"recording.json")!=manifest["recording_sha256"]:
        raise ValueError("event provenance")
    truth_path=root/"truth.jsonl"
    if sha(truth_path)!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash mismatch")
    truth=load(truth_path);validate(truth,True)
    out.mkdir(parents=True,exist_ok=True)
    floor=manifest.get("evaluation_window_start_ns")
    if floor is not None and (floor!=rec.get("motion_start_ns") or manifest.get("window_policy")!="capture_motion_ready_no_crossing_intervals"):
        raise ValueError("unrecognized or unbound evaluation window")
    results=[]
    mount_args=[]
    if "flow" in manifest["sources"]:
        source=manifest["sources"]["flow"]
        xyz=source["virtual_mount_xyz"]
        if source["model"]!="floor_flow_xy" or source["virtual_axes"]!="base_aligned" or len(xyz)!=3 or not all(math.isfinite(x) for x in xyz):
            raise ValueError("invalid explicit flow mount")
        mount_args=list(map(str,xyz))
    for backend in ("mherb.ekf","mherb.ukf"):
        for selected in masks(manifest["sources"]):
            mask=",".join(selected) or "none"
            # NIS comparison is meaningful only for a mask containing LiDAR.
            profiles=("ungated","lidar_nis") if any(k.startswith("lidar") for k in selected) else ("ungated",)
            for profile in profiles:
                stem=backend+"_"+mask.replace(",","+")+"_"+profile
                est=out/(stem+".jsonl");summary=out/(stem+".summary.json")
                subprocess.run([str(exe.resolve()),str(events/"events.csv"),mask,backend,profile,str(est),str(summary),*mount_args],check=True)
                s=json.loads(summary.read_text())
                if set(s["sources"])!=set(selected) or any(s["sources"][k]["attempted"]!=manifest["counts"][k] for k in selected):
                    raise ValueError("mask did not consume identical source events")
                if s["ticks"]!=manifest["counts"]["clock"]:raise ValueError("clock grid changed")
                rows=load(est)
                metrics=score(truth,rows,s["initial_stamp_ns"],floor)
                metrics.update(trajectory_integrity(rows))
                metrics["initial_gauge_stamp_ns"]=s["initial_stamp_ns"]
                metrics["truth_reference"]="Gazebo model pose; model/base identity not independently verified"
                (out/(stem+".metrics.json")).write_text(json.dumps(metrics,indent=2,allow_nan=False)+"\n")
                results.append(dict(summary=s,metrics=metrics))
    report=dict(robot=manifest["robot"],seed=manifest["seed"],source_count=len(manifest["sources"]),
                mask_count=2**len(manifest["sources"]),case_count=len(results),results=results,
                events_sha256=manifest["events_sha256"],absolute_gauge_unavailable_cases=sum(r["metrics"]["absolute_gauge_status"]=="initial_truth_unavailable" for r in results),
                evaluation_window_start_ns=floor,window_policy=manifest.get("window_policy","full_capture"),
                covariance_status="uncalibrated_pilot",
                calibration_status="not_assessed",production_admitted=False)
    (out/"matrix-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_MULTISOURCE_REPLAY",json.dumps(dict(robot=report["robot"],seed=report["seed"],
        mask_count=report["mask_count"],case_count=report["case_count"],
        cases=[dict(mask=r["summary"]["mask"],backend=r["summary"]["backend"],profile=r["summary"]["profile"],
                    valid_fraction=r["metrics"]["valid_fraction"],ate_rmse_m=r["metrics"]["ate_rmse_m"],
                    absolute_gauge_status=r["metrics"]["absolute_gauge_status"],
                    first_trajectory_gap_ns=r["metrics"]["first_trajectory_gap_ns"],
                    trajectory_gap_ticks=r["metrics"]["trajectory_gap_ticks"],
                    last_valid_stamp_ns=r["metrics"]["last_valid_stamp_ns"],
                    sources=r["summary"]["sources"]) for r in results]),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","executable","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();run(a.recording,a.events,a.executable,a.output)
