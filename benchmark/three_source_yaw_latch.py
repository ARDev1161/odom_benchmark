"""Differential fallback and causal yaw attribution, wheel/IMU/flow only.
Truth is evaluator-only. Arrival support is not accepted-measurement support.
Outages remove events, never synthesize zero measurements or reset the gauge.
"""
import argparse
import csv
import itertools
import json
import math
import subprocess
from collections import Counter
from pathlib import Path
from camera_joint_covariance import sha
from evaluator import load, validate
from replay_joint_camera import camera_pairs, derive, HEADER
from run_clearpath_replay_matrix import score
from replay_window import trajectory_integrity

from three_source_continuity import SOURCES, NS, COV, remove, audit

def run(root,events,raw,exe,out,world,route):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if rec["pass"] is not True or rr["success"] is not True or rr["world"]!=world or rr["route"]!=route or m["robot"]!="turtlebot3" or m["seed"]!=rec["seed"]:raise ValueError("capture identity")
    if sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"] or sha(raw)!=m["flow_pairs_sha256"] or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("provenance")
    floor=rec["motion_start_ns"]
    if m["evaluation_window_start_ns"]!=floor or m["window_policy"]!="capture_motion_ready_no_crossing_intervals":raise ValueError("readiness")
    f=m["sources"]["flow"];mount=f["virtual_mount_xyz"]
    if f["model"]!="floor_flow_xy" or f["virtual_axes"]!="base_aligned" or len(mount)!=3 or not all(math.isfinite(x) for x in mount):raise ValueError("mount")
    with (events/"events.csv").open() as file:
        rd=csv.DictReader(file)
        if rd.fieldnames!=HEADER:raise ValueError("header")
        allrows=list(rd)
    if dict(Counter(r["source"] for r in allrows))!=m["counts"]:raise ValueError("original source counts")
    rows=[r for r in allrows if r["source"] in (*SOURCES,"clock")]
    pairs=camera_pairs(load(raw),floor)
    if len(pairs)!=m["counts"]["flow"]:raise ValueError("flow count")
    truth=load(root/"truth.jsonl");validate(truth,True)
    start=floor+30*NS;end=start+10*NS
    if int(rows[-1]["stamp_ns"])<=end+NS:raise ValueError("outage window unsupported")
    out.mkdir(parents=True,exist_ok=True);results=[]
    outages={"nominal":(),"drop_wheel":("wheel",),"drop_imu":("imu",),"drop_flow":("flow",),"drop_all":SOURCES,
             "drop_wheel_imu":("wheel","imu"),"drop_wheel_flow":("wheel","flow"),"drop_imu_flow":("imu","flow"),
             "gyro_bias":(),"wheel_yaw_bias":(),"camera_yaw_bias":(),
             "gyro_bias_then_flow_loss":("flow",),"wheel_yaw_bias_then_flow_loss":("flow",),
             "camera_yaw_bias_then_imu_loss":("imu",),"gyro_bias_no_flow":("flow",)}
    for joint in (True,):
        mode="joint" if joint else "xy"
        for scenario,disabled in outages.items():
            fault=scenario.split("_then_")[0] if "_then_" in scenario else "gyro_bias" if scenario=="gyro_bias_no_flow" else scenario if scenario.endswith("_bias") else "nominal"
            data,changed=derive(rows,pairs,joint,fault,start,end)
            lo,hi=(start+2*NS,end-2*NS) if "_then_" in scenario else (start,end)
            events_rows,removed=remove(data,disabled,lo,hi)
            counts=Counter(r["source"] for r in events_rows)
            path=out/(mode+"-"+scenario+".csv")
            with path.open("w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=HEADER,lineterminator="\n");w.writeheader();w.writerows(events_rows)
            selected_masks=[SOURCES]
            for selected in selected_masks:
                mask=",".join(selected) or "none"
                for backend,profile in itertools.product(("mherb.ekf","mherb.ukf"),("ground_combined","ground_latch3","ground_latch10")):
                    name="_".join((mode,scenario,mask.replace(",","+"),backend,profile))
                    est=out/(name+".jsonl");summary=out/(name+".summary.json")
                    subprocess.run([str(exe.resolve()),str(path),mask,backend,profile,str(est),str(summary),*map(str,mount),*map(str,COV if joint else [])],check=True)
                    s=json.loads(summary.read_text());e=load(est)
                    if set(s["sources"])!=set(selected) or s["ticks"]!=counts["clock"] or len(e)!=counts["clock"] or any(s["sources"][k]["attempted"]!=counts[k] for k in selected):raise ValueError("source/clock support changed")
                    expected_clock=[int(r["stamp_ns"]) for r in events_rows if r["source"]=="clock"]
                    if [r["stamp_ns"] for r in e]!=expected_clock:raise ValueError("clock grid")
                    met=score(truth,e,s["initial_stamp_ns"],floor);met.update(trajectory_integrity(e))
                    if met["absolute_gauge_status"]!=("available" if selected else "no_observation"):raise ValueError("gauge")
                    a=audit(events_rows,e,selected,start,end)
                    if not selected and any(r["valid"] for r in e):raise ValueError("empty mask valid")
                    if scenario=="drop_all" and any(r["valid"] for r in e if start+NS<r["stamp_ns"]<end):raise ValueError("valid during total outage beyond coast")
                    if any(r.get("modeled_vy") and r["valid"] and (not r.get("wheel_fresh") or r.get("flow_fresh")) for r in e):raise ValueError("fallback support")
                    results.append(dict(mode=mode,scenario=scenario,mask=mask,backend=backend,profile=profile,removed=removed,corrupted_events=changed,metrics=met,
                                        prior_updates=s["prior_updates"],modeled_valid_ticks=s["modeled_valid_ticks"],
                                        continuity=a,sources=s["sources"],events_sha256=sha(path)))
    report=dict(world=world,route=route,seed=rec["seed"],case_count=len(results),input_sha256=m["events_sha256"],
                scope="bounded_yaw_latch_not_release_acceptance",outage_start_ns=start,outage_end_ns=end,results=results)
    (out/"three-source-yaw-latch-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("THREE_SOURCE_YAW_LATCH",json.dumps(dict(world=world,case_count=len(results),cases=[
        dict(mode=r["mode"],scenario=r["scenario"],mask=r["mask"],backend=r["backend"],profile=r["profile"],modeled_valid_ticks=r["modeled_valid_ticks"],prior_updates=r["prior_updates"],
             valid=r["metrics"]["valid_fraction"],ate=r["metrics"]["ate_rmse_m"],continuity=r["continuity"])
        for r in results]),allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","raw","executable","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.recording,a.events,a.raw,a.executable,a.output,a.world,a.route)
