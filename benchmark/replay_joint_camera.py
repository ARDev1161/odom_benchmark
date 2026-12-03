"""One physical camera event, XY baseline versus joint XY/yaw fusion.

Fixed earlier capture and holdout artifacts. Training truth from other maps
is used only through frozen covariances; test truth never enters the replay.
Endpoint approximation remains explicit. Faults are synthetic event biases.
"""
import argparse
import csv
import json
import math
import subprocess
from pathlib import Path
from camera_joint_covariance import sha, AXES, cholesky, WORLDS
from evaluator import load, validate, interpolate, errors
from run_clearpath_replay_matrix import score, aligned_truth
from replay_window import trajectory_integrity

HEADER=["stamp_ns","source","model","start_ns","vx","vy","wz"]
PROFILES=("xy","joint_pilot","joint_diagonal","joint_full")
FAULTS={"nominal":None,"gyro_bias":("imu","wz",.25),"wheel_yaw_bias":("wheel","wz",.25),
        "camera_yaw_bias":("flow","wz",.25)}
MASKS=("flow","flow,imu","flow,wheel","flow,imu,wheel","flow,imu,lidar_base_scan,wheel",
       "imu,lidar_base_scan,wheel")

def camera_pairs(raw,floor):
    out={};last=0
    for d in raw:
        a,t=d["start_ns"],d["stamp_ns"]
        if type(a) is not int or type(t) is not int or not last<a<t:raise ValueError("pair order")
        last=t
        if d["reason"]!="ok" or a<floor:continue
        if not 25_000_000<=t-a<=150_000_000 or not all(math.isfinite(d[k]) for k in ("vx","vy","wz")):raise ValueError("camera pair")
        out[t]=d
    return out

def derive(rows,pairs,joint,fault,start,end):
    remaining=dict(pairs);out=[];changed=0
    for r in rows:
        e=dict(r);t=int(e["stamp_ns"])
        if e["source"]=="flow":
            d=remaining.pop(t)
            if e["model"]!="floor_flow_xy" or e["wz"] or int(e["start_ns"])!=d["start_ns"] or [float(e[k]) for k in ("vx","vy")]!=[d["vx"],d["vy"]]:
                raise ValueError("camera pair identity")
            if joint:e.update(model="camera_twist_se2",wz=format(d["wz"],".17g"))
        f=FAULTS[fault]
        if f and e["source"]==f[0] and start<=t<end and e[f[1]]!="":
            e[f[1]]=format(float(e[f[1]])+f[2],".17g");changed+=1
        out.append(e)
    if remaining:raise ValueError("camera support mismatch")
    if fault!="nominal" and not changed and not (fault=="camera_yaw_bias" and not joint):
        raise ValueError("fault window unexercised")
    return out,changed

def covariance(report,world):
    if report["axes"]!=AXES or set(report["held_out"])!=WORLDS or report["scope"]!="leave_one_route_out_same_seed_same_camera_not_independent_platform":
        raise ValueError("holdout artifact identity")
    models=report["held_out"][world]["models"]
    out={}
    for name,key in (("joint_pilot","pilot_diagonal"),("joint_diagonal","learned_diagonal"),("joint_full","learned_full")):
        c=models[key]["covariance"]
        if len(c)!=3 or any(len(row)!=3 or not all(math.isfinite(x) for x in row) for row in c) or any(c[i][j]!=c[j][i] for i in range(3) for j in range(3)):
            raise ValueError("covariance shape/symmetry")
        cholesky(c)
        out[name]=[x for row in c for x in row]
    if any(out["joint_full"][i]!=out["joint_diagonal"][i] for i in (0,4,8)):
        raise ValueError("comparison diagonals differ")
    return out

def common(truth,a,b,sa,sb):
    if not sa or not sb:return dict(ticks=0,baseline_rmse_m=None,candidate_rmse_m=None)
    ta,tb=aligned_truth(truth,sa),aligned_truth(truth,sb)
    times=[r["stamp_ns"] for r in truth]
    if len(a)!=len(b):raise ValueError("clock length")
    ea,eb=[],[]
    for x,y in zip(a,b):
        t=x["stamp_ns"]
        if t!=y["stamp_ns"]:raise ValueError("clock mismatch")
        if not x["valid"] or not y["valid"]:continue
        p=interpolate(ta,times,t,100_000_000);q=interpolate(tb,times,t,100_000_000)
        if p is None or q is None:continue
        ea.append(errors(x,p,"se2")[0]);eb.append(errors(y,q,"se2")[0])
    rms=lambda v: math.sqrt(math.fsum(x*x for x in v)/len(v)) if v else None
    return dict(ticks=len(ea),baseline_rmse_m=rms(ea),candidate_rmse_m=rms(eb))

def run(root,events,raw,holdout,exe,out,world,route):
    rec=json.loads((root/"recording.json").read_text());m=json.loads((events/"events.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if rec["pass"] is not True or rr["success"] is not True or rr["world"]!=world or rr["route"]!=route or m["robot"]!="turtlebot3" or m["seed"]!=rec["seed"]:raise ValueError("capture identity")
    if sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"] or sha(raw)!=m["flow_pairs_sha256"] or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("input provenance")
    floor=rec["motion_start_ns"]
    if m["evaluation_window_start_ns"]!=floor or m["window_policy"]!="capture_motion_ready_no_crossing_intervals":raise ValueError("readiness")
    f=m["sources"]["flow"];mount=f["virtual_mount_xyz"]
    if f["model"]!="floor_flow_xy" or f["virtual_axes"]!="base_aligned" or len(mount)!=3 or not all(math.isfinite(x) for x in mount):raise ValueError("mount")
    with (events/"events.csv").open() as file:
        rd=csv.DictReader(file)
        if rd.fieldnames!=HEADER:raise ValueError("header")
        rows=list(rd)
    pairs=camera_pairs(load(raw),floor)
    if len(pairs)!=m["counts"]["flow"]:raise ValueError("flow count")
    cov=covariance(json.loads(holdout.read_text()),world)
    truth=load(root/"truth.jsonl");validate(truth,True)
    start=floor+30_000_000_000;end=start+10_000_000_000
    out.mkdir(parents=True,exist_ok=True);results=[];comparisons=[]
    for fault in FAULTS:
        paths={}
        for joint in (False,True):
            data,changed=derive(rows,pairs,joint,fault,start,end)
            path=out/(fault+("_joint" if joint else "_xy")+".csv")
            with path.open("w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=HEADER,lineterminator="\n");w.writeheader();w.writerows(data)
            paths[joint]=(path,changed)
        masks=MASKS if fault=="nominal" else MASKS[3:5]
        for backend in ("mherb.ekf","mherb.ukf"):
            for mask in masks:
                cache={}
                for profile in PROFILES:
                    joint=profile!="xy";path,changed=paths[joint]
                    name="_".join((fault,backend,mask.replace(",","+"),profile))
                    est=out/(name+".jsonl");summary=out/(name+".summary.json")
                    subprocess.run([str(exe.resolve()),str(path),mask,backend,"ungated",str(est),str(summary),*map(str,mount),*map(str,cov.get(profile,[]))],check=True)
                    s=json.loads(summary.read_text());selected=mask.split(",")
                    if set(s["sources"])!=set(selected) or s["ticks"]!=m["counts"]["clock"] or any(s["sources"][k]["attempted"]!=m["counts"][k] for k in selected):
                        raise ValueError("source/clock support changed")
                    e=load(est);met=score(truth,e,s["initial_stamp_ns"],floor);met.update(trajectory_integrity(e))
                    if met["absolute_gauge_status"]!="available":raise ValueError("initial gauge")
                    cache[profile]=(e,s["initial_stamp_ns"])
                    results.append(dict(fault=fault,backend=backend,mask=mask,profile=profile,metrics=met,
                                        sources=s["sources"],input_sha256=sha(path),corrupted_events=changed))
                    if joint:
                        old,stamp=cache["xy"]
                        if "flow" not in selected and old!=e:raise ValueError("disabled camera changed output")
                        comparisons.append(dict(fault=fault,backend=backend,mask=mask,profile=profile,**common(truth,old,e,stamp,s["initial_stamp_ns"])))
    report=dict(world=world,route=route,seed=rec["seed"],case_count=len(results),holdout_sha256=sha(holdout),
                events_sha256=m["events_sha256"],scope="experimental_endpoint_camera_twist_no_production",
                covariance=cov,results=results,paired_common_valid=comparisons)
    (out/"joint-camera-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("JOINT_CAMERA_FUSION",json.dumps(dict(world=world,case_count=len(results),cases=[
        dict(fault=r["fault"],backend=r["backend"],mask=r["mask"],profile=r["profile"],
             ate=r["metrics"]["ate_rmse_m"],valid=r["metrics"]["valid_fraction"],
             orientation=r["metrics"]["orientation_rmse_rad"],gap=r["metrics"]["first_trajectory_gap_ns"]) for r in results],
        paired_common_valid=comparisons),allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","raw","holdout","executable","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.recording,a.events,a.raw,a.holdout,a.executable,a.output,a.world,a.route)
