"""Score Ridgeback LiDAR masks at the same valid timestamps, offline only."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean
from evaluator import errors, interpolate, load, validate, yaw

GAP_NS = 100_000_000

def compare(truth, floor, arms, until=None):
    validate(truth, True)
    times = [r["stamp_ns"] for r in truth]
    grid = None
    errors_by_arm={}
    coverage={}
    for name,(rows,origin) in arms.items():
        validate(rows)
        stamps = [r["stamp_ns"] for r in rows]
        if grid is None:
            grid = stamps
        elif stamps != grid:
            raise ValueError("different estimate clock grids")
        start = interpolate(truth, times, origin, GAP_NS)
        if start is None:
            raise ValueError("declared origin is unsupported by truth")
        heading = yaw(start["quat_xyzw"])
        c,s=math.cos(heading),math.sin(heading)
        x,y,z=start["xyz"]
        errors_by_arm[name] = err={}
        counts = [0,0]
        for r in rows:
            t=r["stamp_ns"]
            if t<floor or until is not None and t>=until:
                continue
            counts[0]+=1
            if not r["valid"]:
                continue
            counts[1]+=1
            ref=interpolate(truth,times,t,GAP_NS)
            if ref is None:
                continue
            dx,dy,dz=(a-b for a,b in zip(ref["xyz"],(x,y,z)))
            phi=(yaw(ref["quat_xyzw"])-heading)*0.5
            err[t]=errors(r,dict(xyz=[c*dx+s*dy,-s*dx+c*dy,dz],
                                 quat_xyzw=[0.,0.,math.sin(phi),math.cos(phi)]),"se2")
        coverage[name]={"ticks":counts[0],"valid_ticks":counts[1],"valid_with_truth":len(err),
                        "declared_origin_ns":origin}
    common=sorted(set.intersection(*(set(e) for e in errors_by_arm.values())))
    for name,err in errors_by_arm.items():
        coverage[name].update(ate_rmse_m=math.sqrt(fmean(err[t][0]**2 for t in common)) if common else None,
                               yaw_rmse_rad=math.sqrt(fmean(err[t][1]**2 for t in common)) if common else None)
    return dict(common=len(common),evaluation_floor_ns=floor,arms=coverage,
                origin_policy="each declared first observation, no trajectory fit")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture",type=Path)
    p.add_argument("replay_archive",type=Path)
    a=p.parse_args()
    truthfile,=a.capture.rglob("truth.jsonl")
    recording=truthfile.with_name("recording.json")
    rec=json.loads(recording.read_text())
    events_file,=a.replay_archive.rglob("events.json")
    events=json.loads(events_file.read_text())
    digest=lambda q:hashlib.sha256(q.read_bytes()).hexdigest()
    if rec["file_sha256"]["truth.jsonl"]!=digest(truthfile) or events["recording_sha256"]!=digest(recording):
        raise ValueError("replay and reference provenance mismatch")
    actual_floor=events.get("evaluation_window_start_ns")
    if events["robot"]!="ridgeback" or actual_floor is not None and actual_floor!=rec.get("motion_start_ns"):
        raise ValueError("unexpected robot or time window")
    truth=load(truthfile)
    for backend in ("mherb.ekf","mherb.ukf"):
        arms={}
        for tag,sources in {"wheel_imu":[], "lidar0":["lidar2d_0_laser"],
                            "lidar1":["lidar2d_1_laser"],"both":["lidar2d_0_laser","lidar2d_1_laser"]}.items():
            stem=backend+"_imu+"+"".join(x+"+" for x in sources)+"wheel_ungated"
            file,=a.replay_archive.rglob(stem+".summary.json")
            origin=json.loads(file.read_text())["initial_stamp_ns"]
            arms[tag]=(load(file.with_name(stem+".jsonl")),origin)
        result=compare(truth,actual_floor if actual_floor is not None else truth[0]["stamp_ns"],arms)
        if result["common"]==0:
            raise ValueError("no common valid timestamps")
        print("RIDGEBACK_PAIRED_LIDAR",backend,json.dumps(result,allow_nan=False))

if __name__=="__main__":
    main()
