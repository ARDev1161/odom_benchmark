"""Matched, offline symmetric yaw-consensus trial. No truth in estimator input.

Synthetic wheel and gyro corruption are separate, explicitly derived event
streams, not new simulator runs. Never accept one source as ground truth.
"""
import argparse
import bisect
import csv
import json
import math
import subprocess
from pathlib import Path
from evaluator import load, validate, interpolate, errors
from export_clearpath_scans import sha
from run_clearpath_replay_matrix import aligned_truth, score
from replay_window import trajectory_integrity

PROFILES=("ungated","lidar_nis","yaw_consensus","yaw_consensus_nis")
FAULTS=("nominal","wheel_bias","wheel_yaw_bias","gyro_bias")
HEADER=["stamp_ns","source","model","start_ns","vx","vy","wz"]


def corrupt(src,dst,scenario,start,end):
    if scenario not in FAULTS or not 0<start<end:raise ValueError("fault arguments")
    count=0
    with src.open(newline="") as inp,dst.open("w",newline="") as out:
        reader=csv.DictReader(inp)
        if reader.fieldnames!=HEADER:raise ValueError("event header")
        writer=csv.DictWriter(out,fieldnames=HEADER,lineterminator="\n");writer.writeheader()
        for row in reader:
            t=int(row["stamp_ns"])
            if start<=t<end:
                if scenario=="wheel_bias" and row["source"]=="wheel":
                    # Measurement corruption only, not physical slip simulation.
                    row["vx"]=format(float(row["vx"])+.30,".17g");count+=1
                if scenario=="wheel_yaw_bias" and row["source"]=="wheel":
                    row["wz"]=format(float(row["wz"])+.25,".17g");count+=1
                if scenario=="gyro_bias" and row["source"]=="imu":
                    row["wz"]=format(float(row["wz"])+.25,".17g");count+=1
            writer.writerow(row)
    if scenario!="nominal" and not count:raise ValueError("fault did not exercise source")
    return count


def common(truth,a,b,sa,sb,floor):
    # Each estimate has its own fixed initial gauge. Compare only simultaneous
    # valid output with bounded truth support; separately report coverage.
    validate(a);validate(b)
    if not sa or not sb:return dict(ticks=0,baseline_rmse_m=None,candidate_rmse_m=None)
    times=[r["stamp_ns"] for r in truth]
    if any(interpolate(truth,times,s,100_000_000) is None for s in (sa,sb)):
        return dict(ticks=0,baseline_rmse_m=None,candidate_rmse_m=None)
    ta,tb=aligned_truth(truth,sa),aligned_truth(truth,sb)
    if len(a)!=len(b):raise ValueError("clock grids differ")
    ea,eb=[],[]
    for x,y in zip(a,b):
        t=x["stamp_ns"]
        if t!=y["stamp_ns"]:raise ValueError("clock grids differ")
        if (floor is not None and t<floor) or not x["valid"] or not y["valid"]:continue
        p=interpolate(ta,times,t,100_000_000)
        q=interpolate(tb,times,t,100_000_000)
        if p is None or q is None:continue
        ea.append(errors(x,p,"se2")[0]);eb.append(errors(y,q,"se2")[0])
    rmse=lambda v: math.sqrt(math.fsum(x*x for x in v)/len(v)) if v else None
    return dict(ticks=len(ea),baseline_rmse_m=rmse(ea),candidate_rmse_m=rmse(eb))


def run(root,events,exe,out,robot,world,route):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if m["robot"]!=robot or rr["world"]!=world or rr["route"]!=route or rr["success"] is not True or rec["pass"] is not True:
        raise ValueError("route/capture identity")
    if m["seed"]!=rec["seed"] or (robot!="turtlebot3" and rec["robot"]!=robot):raise ValueError("robot/seed identity")
    if sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"] or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:
        raise ValueError("capture/event provenance")
    truth=load(root/"truth.jsonl");validate(truth,True)
    floor=m.get("evaluation_window_start_ns")
    if floor is not None and (floor!=rec.get("motion_start_ns") or m.get("window_policy")!="capture_motion_ready_no_crossing_intervals"):
        raise ValueError("unbound readiness window")
    sources=sorted(m["sources"])
    lidars=[x for x in sources if x.startswith("lidar")]
    nonlidar=[x for x in sources if x not in lidars]
    if not lidars or not {"wheel","imu"}<=set(nonlidar):raise ValueError("missing sources")
    mount_args=[]
    if "flow" in sources:
        f=m["sources"]["flow"];xyz=f["virtual_mount_xyz"]
        if f["model"]!="floor_flow_xy" or f["virtual_axes"]!="base_aligned" or len(xyz)!=3 or not all(math.isfinite(x) for x in xyz):
            raise ValueError("flow geometry")
        mount_args=list(map(str,xyz))
    start=rec["motion_start_ns"]+30_000_000_000
    end=start+10_000_000_000
    if truth[-1]["stamp_ns"]<=end:raise ValueError("fault window unsupported")
    out.mkdir(parents=True,exist_ok=True)
    results=[];comparisons=[]
    for scenario in FAULTS:
        path=events/"events.csv"
        count=0
        if scenario!="nominal":
            derived=out/(scenario+".csv")
            count=corrupt(path,derived,scenario,start,end)
            path=derived
        digest=sha(path)
        for backend in ("mherb.ekf","mherb.ukf"):
            masks=[("all",sources,PROFILES),("reference_only",nonlidar,("ungated",))]
            if scenario=="nominal":masks.append(("lidar_only",lidars,("ungated","yaw_consensus")))
            for tag,selected,profiles in masks:
                cache={}
                for profile in profiles:
                    name="_".join((scenario,backend,tag,profile))
                    est=out/(name+".jsonl");summary=out/(name+".summary.json")
                    mask=",".join(selected)
                    subprocess.run([str(exe.resolve()),str(path),mask,backend,profile,str(est),str(summary),*mount_args],check=True)
                    s=json.loads(summary.read_text())
                    if set(s["sources"])!=set(selected) or s["ticks"]!=m["counts"]["clock"] or any(s["sources"][k]["attempted"]!=m["counts"][k] for k in selected):
                        raise ValueError("source/clock support changed")
                    rows=load(est)
                    met=score(truth,rows,s["initial_stamp_ns"],floor);met.update(trajectory_integrity(rows))
                    if met["absolute_gauge_status"]!="available":raise ValueError("missing initial gauge")
                    cache[profile]=(rows,s["initial_stamp_ns"])
                    row=dict(scenario=scenario,backend=backend,mask=tag,profile=profile,input_sha256=digest,
                             corrupted_events=count,metrics=met,sources=s["sources"])
                    results.append(row)
                    if profile in ("yaw_consensus","yaw_consensus_nis"):
                        previous="lidar_nis" if profile=="yaw_consensus_nis" else "ungated"
                        old,stamp=cache[previous]
                        if tag=="lidar_only" and rows!=old:raise ValueError("LiDAR-only policy changed without independent evidence")
                        # Zero attribution is legitimate for ambiguous or missing evidence.
                        comparisons.append(dict(scenario=scenario,backend=backend,mask=tag,profile=profile,
                            **common(truth,old,rows,stamp,s["initial_stamp_ns"],floor)))
    report=dict(robot=robot,world=world,route=route,seed=rec["seed"],events_sha256=m["events_sha256"],
                recording_sha256=m["recording_sha256"],fault_start_ns=start,fault_end_ns=end,case_count=len(results),
                scope="experimental_no_production_admission",results=results,paired_common_valid=comparisons)
    (out/"yaw-consensus-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("YAW_CONSENSUS_TRIAL",json.dumps(dict(robot=robot,world=world,route=route,seed=rec["seed"],case_count=len(results),
        cases=[dict(scenario=x["scenario"],backend=x["backend"],mask=x["mask"],profile=x["profile"],
                    ate_rmse_m=x["metrics"]["ate_rmse_m"],valid_fraction=x["metrics"]["valid_fraction"],
                    gap=x["metrics"]["first_trajectory_gap_ns"],sources=x["sources"]) for x in results],
        paired_common_valid=comparisons),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","executable","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("robot","world","route"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.recording,a.events,a.executable,a.output,a.robot,a.world,a.route)
