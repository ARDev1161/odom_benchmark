"""RF2O sensor-pair to base-pair conversion and separate evaluator.
One file per physical lidar; no covariance calibration or independent-noise claim.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from fixed_sensor_geometry import scan_delta_to_base
from export_clearpath_scans import sha


def wrap(a):return math.atan2(math.sin(a),math.cos(a))


def convert(rows,mount):
    last=0
    for row in rows:
        a,b=int(row["start_ns"]),int(row["end_ns"])
        if a<=last or b<=a:raise ValueError("invalid/overlapping RF2O pair")
        last=b
        status=row["status"]
        if status not in ("ok","gap","rejected","nonfinite"):raise ValueError("unknown RF2O pair status")
        if status=="ok":
            if not 50_000_000<=b-a<=200_000_000:raise ValueError("accepted pair outside RF2O cadence")
            d=tuple(float(row[k]) for k in ("dx","dy","dyaw"))
            if not all(math.isfinite(v) for v in d):raise ValueError("nonfinite accepted pair")
            base=scan_delta_to_base(mount,d)
        else:
            base=(None,None,None)
        yield a,b,status,*base


def produce(scans,out):
    manifest=json.loads((scans/"scan-sources.json").read_text())
    reports={}
    for frame,s in manifest["sources"].items():
        if s["frame"]!=frame or sha(scans/s["file"])!=s["sha256"]:raise ValueError("scan source mismatch")
        pairs=out/(frame+"-sensor-pairs.csv")
        result=out/(frame+"-base-pairs.csv")
        counts={}
        with pairs.open() as src,result.open("w",newline="") as dst:
            writer=csv.writer(dst,lineterminator="\n")
            writer.writerow(["start_ns","end_ns","status","dx","dy","dyaw"])
            for row in convert(csv.DictReader(src),s["mount"]["planar_mount"]):
                counts[row[2]]=counts.get(row[2],0)+1
                writer.writerow(row)
        if sum(counts.values())!=s["kept_count"]//2:raise ValueError("RF2O pair count mismatch")
        reports[frame]=dict(physical_id=s["physical_id"],mount=s["mount"],counts=counts,
                            scan_sha256=s["sha256"],sensor_pairs_sha256=sha(pairs),
                            base_pairs_file=result.name,base_pairs_sha256=sha(result))
    result=dict(robot=manifest["robot"],seed=manifest["seed"],
                scan_manifest_sha256=sha(scans/"scan-sources.json"),sources=reports,
                covariance_status="not_calibrated",fusion_admitted=False)
    (out/"base-pairs.json").write_text(json.dumps(result,indent=2)+"\n")


def truth_delta(a,b):
    from evaluator import yaw
    x,y=a["xyz"][:2];u,v=b["xyz"][:2];h=yaw(a["quat_xyzw"])
    return math.cos(h)*(u-x)+math.sin(h)*(v-y),-math.sin(h)*(u-x)+math.cos(h)*(v-y),wrap(yaw(b["quat_xyzw"])-h)


def evaluate(root,scans,out):
    from evaluator import load,validate,interpolate
    from collections import Counter
    rec=json.loads((root/"recording.json").read_text())
    manifest=json.loads((scans/"scan-sources.json").read_text())
    prod=json.loads((out/"base-pairs.json").read_text())
    if sha(root/"recording.json")!=manifest["recording_sha256"] or sha(scans/"scan-sources.json")!=prod["scan_manifest_sha256"]:
        raise ValueError("capture/producer provenance")
    if sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash mismatch")
    truth=load(root/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    results={};valid_pairs={}
    for frame,s in prod["sources"].items():
        file=out/s["base_pairs_file"]
        if sha(file)!=s["base_pairs_sha256"]:raise ValueError("base pairs hash mismatch")
        counts=Counter();errors=[];valid={}
        with file.open() as f:
            for row in csv.DictReader(f):
                status=row["status"];counts[status]+=1
                if status!="ok":continue
                a,b=int(row["start_ns"]),int(row["end_ns"])
                d=tuple(float(row[k]) for k in ("dx","dy","dyaw"))
                valid[a,b]=d
                A=interpolate(truth,times,a,100_000_000);B=interpolate(truth,times,b,100_000_000)
                if A is None or B is None:counts["missing_truth"]+=1;continue
                t=truth_delta(A,B);errors.append((d[0]-t[0],d[1]-t[1],wrap(d[2]-t[2])))
        total=sum(v for k,v in counts.items() if k!="missing_truth")
        rmse=[math.sqrt(sum(e[i]**2 for e in errors)/len(errors)) for i in range(3)] if errors else None
        results[frame]=dict(attempted=total,counts=dict(counts),accepted_fraction=counts["ok"]/total if total else 0,
                            matched_truth=len(errors),base_pair_rmse_xy_m_yaw_rad=rmse)
        valid_pairs[frame]=valid
    agreement=None
    if len(valid_pairs)==2:
        a,b=valid_pairs.values();common=sorted(a.keys() & b.keys())
        error=[(a[k][0]-b[k][0],a[k][1]-b[k][1],wrap(a[k][2]-b[k][2])) for k in common]
        agreement=dict(exact_common_intervals=len(common),accepted_a=len(a),accepted_b=len(b),
                       disagreement_rmse=[math.sqrt(sum(e[i]**2 for e in error)/len(error)) for i in range(3)] if error else None)
    report=dict(robot=prod["robot"],seed=prod["seed"],sources=results,inter_lidar=agreement,
                truth_reference="Gazebo model pose treated as base (controller convention; model/base identity not independently verified)",
                calibration_status="NOT_CALIBRATED",fusion_admitted=False)
    (out/"rf2o-evaluation.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_RF2O_EVALUATION",json.dumps(report),flush=True)
    # An all-rejected or unsupported stream is not a passing real producer.
    if any(v["matched_truth"]==0 for v in results.values()):raise ValueError("no matched accepted RF2O pairs")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("stage",choices=("produce","evaluate"))
    p.add_argument("--recording",type=Path)
    p.add_argument("--scans",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    if a.stage=="produce":produce(a.scans,a.output)
    else:
        if a.recording is None:p.error("evaluate requires --recording")
        evaluate(a.recording,a.scans,a.output)
