"""Accepted seed-one X500 captures, exact original lineage, no truth-fed estimation.

Raw GNSS admission is assessed separately with the real libodom processor.
Conditional synthetic noise, outage and multipath are not receiver calibration.
Fault schedule is anchored only to acquisition readiness, never truth.
"""
import argparse
import json
import subprocess
import sys
from collections import Counter
from pathlib import Path
from capture_acceptance import audit_capture,sha
from route_matrix import build
from routes import catalog
from evaluator import load,evaluate

SOURCE_REVISION="f7d4fe52b03417a244e94e225349b4b52b693ed2"
CAPTURE_RUN="46703858419"
ROUTES=("calibration_arena/perimeter","calibration_arena/cross_loop","calibration_arena/asymmetric",
        "warehouse/aisle_loop","warehouse/serpentine","warehouse/cross_aisles","office/rooms",
        "office/lower_loop","office/upper_loop","outdoor_course/open_loop","outdoor_course/terrain_loop","outdoor_course/cross_course")


def script(name,*args):
    subprocess.run([sys.executable,str(Path(__file__).with_name(name)),*map(str,args)],check=True)


def run(root,index,exe,gnss,out):
    world,route=ROUTES[index].split("/")
    expected={tuple(c[k] for k in ("robot","profile","world","route","seed")):c
              for c in build(catalog(),2)["recordings"]
              if c["robot"]=="x500" and c["seed"]==1 and c["world"]==world and c["route"]==route}
    accepted=audit_capture(root,expected,sha(Path(__file__).with_name("routes.json")))
    if accepted["source_commit"]!=SOURCE_REVISION or accepted["github_run_id"]!=CAPTURE_RUN:
        raise ValueError("capture source revision/run mismatch")
    out.mkdir(parents=True,exist_ok=True)
    (out/"accepted-capture.json").write_text(json.dumps(accepted,indent=2)+"\n")
    rec=json.loads((root/"recording.json").read_text())
    transport=json.loads((root/"capture-integrity.json").read_text())
    if transport!=rec["transport"] or not transport["continuous_imu_pass"]:
        raise ValueError("unbound readiness or continuity")
    ready=transport["ready_imu_stamp_ns"]
    raw=out/"raw"
    script("export_gnss_ahrs.py","--root",root,"--robot","x500","--output",raw)
    src=json.loads((raw/"sources.json").read_text())
    if src["topics"]!={"gps":["/x500/gps"],"imu":["/x500/imu"]} or src["frames"]!={"imu":["x500_0/base_link/imu_sensor"],"gps":["x500_0/base_link/navsat_sensor"]}:
        raise ValueError("pinned physical sensor frame/topic mismatch")
    if src["counts"].get("imu_unavailable",0):raise ValueError("raw inertial sample unavailable")
    subprocess.run([str(gnss.resolve()),str(raw/"fix.txt"),str(raw/"gnss.jsonl")],check=True)
    raw_counts=Counter(d["kind"] for d in load(raw/"gnss.jsonl"))
    fix_lines=(raw/"fix.txt").read_text().splitlines()
    first,last=int(fix_lines[0].split()[0]),int(fix_lines[-1].split()[0])
    fault_start=ready+30_000_000_000
    fault_end=fault_start+10_000_000_000
    if not first<fault_start<fault_end<last:raise ValueError("fault schedule outside acquisition")
    start_s=(fault_start-first)/1e9
    results=[]
    # Truth is read only by the evaluator below, never passed to subprocesses
    # that normalize observations or execute libodom.
    for profile in ("gaussian","outage","multipath"):
        d=out/profile;d.mkdir()
        fix=d/"fix.txt"
        script("gnss_noise.py","--input",raw/"fix.txt","--output",fix,"--profile",profile,
               "--seed",1000+index,"--fault-start-s",start_s,"--fault-duration-s",10)
        script("export_inertial.py","--root",raw,"--fix",fix,"--output",d,"--recording",root)
        n=json.loads((d/"normalization.json").read_text())
        if n["gap_events"]!=0 or n["recorder_ready_stamp_ns"]!=ready or n["gps_valid"]<5:
            raise ValueError("accepted flight did not produce contiguous inertial intervals and conditional fixes")
        masks=("all","all_ungated","imu","gps","none","imu_dropout") if profile=="gaussian" else ("all","all_ungated")
        for mask in masks:
            est=d/(mask+".jsonl")
            p=subprocess.run([str(exe.resolve()),str(d/"initial.txt"),str(d/"events.txt"),mask,str(est)],
                             check=True,capture_output=True,text=True)
            (d/(mask+".summary.txt")).write_text(p.stdout)
            line=next(l for l in p.stdout.splitlines() if l.startswith("INERTIAL_REPLAY "))
            s=json.loads(line.split(" ",1)[1])
            if s["mask"]!=mask:raise ValueError("mask mismatch")
            results.append(dict(profile=profile,mask=mask,summary=s,estimate=str(est.relative_to(out))))
    truth=load(root/"truth.jsonl")
    if sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("evaluator reference changed")
    # Check the fault was airborne after the fact; do not select its time by truth.
    window=[t for t in truth if fault_start<=t["stamp_ns"]<fault_end]
    if not window:raise ValueError("fault window truth unsupported")
    airborne_fraction=sum(t["xyz"][2]>=truth[0]["xyz"][2]+.95 for t in window)/len(window)
    for row in results:
        row["metrics"]=evaluate(truth,load(out/row["estimate"]),space="se3")
        p=out/row["profile"]/(row["mask"]+".metrics.json")
        p.write_text(json.dumps(row["metrics"],indent=2,allow_nan=False)+"\n")
    report=dict(robot="x500",seed=1,world=world,route=route,case_count=len(results),results=results,
                capture_id=accepted["capture_id"],source_commit=accepted["source_commit"],
                raw_gnss_admission=dict(raw_counts),raw_covariance_types=src["covariance_types"],
                fault_start_ns=fault_start,fault_end_ns=fault_end,airborne_truth_fraction=airborne_fraction,
                noise_seed=1000+index,conditional_injection=True,production_admitted=False)
    (out/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("X500_SEED1_REPLAY",json.dumps(dict(world=world,route=route,case_count=len(results),raw_gnss_admission=dict(raw_counts),
          airborne_truth_fraction=airborne_fraction,cases=[dict(profile=r["profile"],mask=r["mask"],
          valid_fraction=r["metrics"]["valid_fraction"],ate_rmse_m=r["metrics"]["ate_rmse_m"],
          orientation_rmse_rad=r["metrics"]["orientation_rmse_rad"],gps_accepted=r["summary"]["gps_accepted"],
          gps_outliers=r["summary"]["gps_outliers"]) for r in results]),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","executable","gnss","output"):p.add_argument("--"+k,type=Path,required=True)
    p.add_argument("--index",type=int,choices=range(len(ROUTES)),required=True)
    a=p.parse_args();run(a.recording,a.index,a.executable,a.gnss,a.output)
