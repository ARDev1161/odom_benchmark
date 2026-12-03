"""Causal longitudinal covariance experiment on physical slip captures.

Wheel-preferred fault hypothesis versus symmetric uncertainty inflation.
Only one observation per physical family; no camera-derived extra measurement.
Do not use truth to select policy or tune thresholds.
"""
import argparse
import csv
import json
import math
import subprocess
from collections import Counter
from pathlib import Path
from camera_joint_covariance import sha
from evaluator import load,validate
from replay_joint_camera import HEADER,common
from run_clearpath_replay_matrix import score
from tb3_four_source_events import geometry,wheel
from replay_window import trajectory_integrity,slice_rows
from linear_inertial_trust import generate

NS=1_000_000_000
COV=(.0025,0,0,0,.0025,0,0,0,.01)
def normalize(root):
    g=geometry(root/"world.sdf","calibration_arena")
    pairs=load(root/"raw.flow.jsonl");last=0;by_t={}
    for p in pairs:
        a,t=p["start_ns"],p["stamp_ns"]
        if not last<a<t:raise ValueError("pair order")
        last=t
        if p["reason"]=="ok":by_t[t]=p
    events=[]
    with (root/"raw.csv").open() as f:
        for r in csv.DictReader(f):
            t,k=int(r["stamp_ns"]),r["kind"]
            a,b=float(r["v0"]),float(r["v1"])
            if not all(map(math.isfinite,(a,b))) or t<=0:raise ValueError("sample")
            if k=="wheel":
                v,w=wheel(a,b,g["radius_m"],g["track_m"])
                row=(t,k,"wheel_twist",0,v,"",w)
            elif k=="imu":row=(t,k,"gyro_z",0,"","",a)
            elif k=="clock":row=(t,k,"clock",0,0,0,0)
            elif k=="flow":
                p=by_t.pop(t)
                if (a,b)!=(p["vx"],p["vy"]):raise ValueError("pair identity")
                row=(t,k,"camera_twist_se2",p["start_ns"],a,b,p["wz"])
            else:raise ValueError("source")
            events.append(dict(zip(HEADER,map(str,row))))
    if by_t:raise ValueError("unmatched camera")
    events.sort(key=lambda r:(int(r["stamp_ns"]),r["source"]=="clock",r["source"]))
    return events,g

def scenario(rows,name,start,end):
    out=[];removed=changed=0
    for r in rows:
        r=dict(r);t=int(r["stamp_ns"]);a=int(r["start_ns"])
        if r["source"]=="flow":
            if name=="flow_dropout" and t>=start and a<end:
                removed+=1;continue
            if name=="camera_bias" and start<=t<end:
                r["vx"]=str(float(r["vx"])+.12);changed+=1
        out.append(r)
    if name=="flow_dropout" and not removed or name=="camera_bias" and not changed:raise ValueError("unexercised")
    return out,removed,changed

def run(root,out,exe,profile,seed):
    rec=json.loads((root/"recording.json").read_text())
    treatment=json.loads((root/"slip_treatment.json").read_text())
    if not rec["pass"] or rec["seed"]!=seed or treatment["seed"]!=seed or treatment["profile"]!=profile:raise ValueError("capture identity")
    required={"raw.csv","imu_full.csv","truth.jsonl","world.sdf"};seen=set()
    for l in (root/"inputs.sha256").read_text().splitlines():
        digest,name=l.split(maxsplit=1);name=Path(name).name
        if name not in required or name in seen or sha(root/name)!=digest:raise ValueError("hash")
        seen.add(name)
    if seen!=required or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("capture hash")
    imu_meta=json.loads((root/"imu_full.json").read_text())
    if imu_meta.get("truth_input") is not False or imu_meta.get("orientation_msg_used") is not False or imu_meta.get("lever_arm_m")!=treatment["imu_mount_m"]:raise ValueError("historical IMU metadata")
    rows,g=normalize(root);floor=rec["motion_start_ns"]
    rows=list(slice_rows(rows,floor))
    truth=load(root/"truth.jsonl");validate(truth,True)
    out.mkdir(parents=True,exist_ok=True)
    results=[]
    for name in ("nominal","flow_dropout","camera_bias"):
        data,removed,changed=scenario(rows,name,floor+4*NS,floor+8*NS)
        counts=Counter(r["source"] for r in data)
        if set(counts)!={"wheel","imu","flow","clock"}:raise ValueError("physical mask")
        path=out/(name+".csv")
        with path.open("w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=HEADER,lineterminator="\n");w.writeheader();w.writerows(data)
        evidence=out/(name+".evidence.csv")
        evidence_info=generate(root,data,g["flow_xyz"][:2],evidence)
        interval_evidence=out/(name+".interval.evidence.csv")
        interval_info=generate(root,data,g["flow_xyz"][:2],interval_evidence,interval=True)
        for backend in ("mherb.ekf","mherb.ukf"):
            baseline=None
            for policy in ("ungated","linear_wheel","linear_symmetric","linear_inertial","linear_interval"):
                stem="_".join((name,backend,policy));est=out/(stem+".jsonl");summary=out/(stem+".summary.json")
                ev=interval_evidence if policy=="linear_interval" else evidence
                info=interval_info if policy=="linear_interval" else evidence_info
                actual_policy="linear_inertial" if policy=="linear_interval" else policy
                subprocess.run([str(exe.resolve()),str(path),"flow,imu,wheel",backend,actual_policy,str(est),str(summary),*map(str,g["flow_xyz"]),*map(str,COV),*([str(ev)] if actual_policy=="linear_inertial" else [])],check=True)
                s=json.loads(summary.read_text());e=load(est)
                if set(s["sources"])!={"flow","imu","wheel"} or s["ticks"]!=counts["clock"] or any(s["sources"][k]["attempted"]!=counts[k] for k in s["sources"]):raise ValueError("support")
                met=score(truth,e,s["initial_stamp_ns"],floor);met.update(trajectory_integrity(e))
                if baseline is None:baseline=(e,s["initial_stamp_ns"])
                paired=common(truth,*[baseline[0],e,baseline[1],s["initial_stamp_ns"]]) if met["absolute_gauge_status"]=="available" else None
                results.append(dict(scenario=name,backend=backend,policy=policy,metrics=met,paired=paired,sources=s["sources"],removed=removed,changed=changed,events_sha256=sha(path),evidence_sha256=sha(ev),evidence=info))
    report=dict(profile=profile,seed=seed,case_count=len(results),scope="pilot hypothesis only, two-family speed disagreement is not attribution",flow_pair_sha256=sha(root/"raw.flow.jsonl"),results=results)
    (out/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("LINEAR_INTERVAL",json.dumps(report,allow_nan=False),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","output","executable"):p.add_argument("--"+k,type=Path,required=True)
    p.add_argument("--profile",required=True);p.add_argument("--seed",type=int,required=True)
    a=p.parse_args();run(a.recording,a.output,a.executable,a.profile,a.seed)
