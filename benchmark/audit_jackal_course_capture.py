"""Acceptance of the scenario only (truth never consumed by sensor witness)."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

from jackal_longitudinal_course import ARMS, DURATION, PROFILE, SEED

def sha(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()

def pitch(row):
    x,y,z,w=row["quat_xyzw"]
    return math.degrees(math.asin(max(-1.,min(1.,2*(w*y-z*x)))))

def accepts_pitch(arm, settled, later):
    delta=later-settled
    if abs(settled)>1.5:
        return False
    if arm=="flat":
        return abs(delta)<=1.5
    if arm=="incline":
        return -8.5<=delta<=-3.5
    if arm=="downhill":
        return 3.5<=delta<=8.5
    return False

def accepts_stop(arm, settled, truth, t0):
    def rows(a,b):
        result=[r for r in truth if a<=(r["stamp_ns"]-t0)/1e9<b]
        if len(result)<int((b-a)*30) or any(
                not 0<y["stamp_ns"]-x["stamp_ns"]<=60_000_000
                for x,y in zip(result,result[1:])):
            raise ValueError("missing or discontinuous truth around stop/restart")
        return result

    def vx(a,b):
        data=rows(a,b)
        return (data[-1]["xyz"][0]-data[0]["xyz"][0])*1e9/(data[-1]["stamp_ns"]-data[0]["stamp_ns"])

    stop=rows(7.9,11.8)
    origin=stop[0]["xyz"]
    span=max(math.dist(r["xyz"],origin) for r in stop)
    angles=[pitch(r) for r in stop]
    early,late=vx(12.02,12.23),vx(12.9,13.5)
    metrics=dict(stop_displacement_m=span,stop_pitch_min_deg=min(angles),
                 stop_pitch_max_deg=max(angles),restart_early_vx=early,restart_late_vx=late)
    return (span<=.02 and all(accepts_pitch(arm,settled,v) for v in angles)
            and late>=.18 and late-early>=.12),metrics

def run(root,arm):
    rp=root/"recording.json"
    rec=json.loads(rp.read_text())
    if arm not in ARMS or rec.get("longitudinal_course")!=arm or rec["robot"]!="jackal" or rec["seed"]!=SEED or rec["route_mode"] or not rec["pass"]:
        raise ValueError("wrong or incomplete capture")
    paths=rec["file_sha256"]
    for rel in ("sensors/metadata.yaml","sensors/sensors_0.mcap","truth.jsonl","static-mounts.jsonl"):
        if rel not in paths:
            raise ValueError("missing recorded input "+rel)
    for rel,h in paths.items():
        f=(root/rel).resolve()
        if not f.is_relative_to(root.resolve()) or sha(f)!=h:
            raise ValueError("recording digest mismatch "+rel)
    t0=rec["motion_start_ns"]
    t=[row for row in map(json.loads,(root/"truth.jsonl").read_text().splitlines())
       if row["stamp_ns"]>=t0]
    if (rec["motion_end_ns"]-t0)/1e9<DURATION or len(t)<400:
        raise ValueError("short simulated route")
    def select(x,y):
        a=[row for row in t if x<=(row["stamp_ns"]-t0)/1e9<y]
        if len(a)<int((y-x)*30):
            raise ValueError("truth coverage gap")
        return a
    settled=statistics.median(pitch(r) for r in select(.8,1.45))
    later=statistics.median(pitch(r) for r in select(5.3,6.5))
    if not accepts_pitch(arm,settled,later):
        raise ValueError(f"physical incline mismatch: {arm} {settled=} {later=}")
    def vx(a,b):
        rows=select(a,b)
        return (rows[-1]["xyz"][0]-rows[0]["xyz"][0])*1e9/(rows[-1]["stamp_ns"]-rows[0]["stamp_ns"])
    v_drive,v_brake,v_restart,v_end=[vx(a,b) for a,b in [(5.3,6.5),(7.9,8.4),(13.1,13.9),(15.1,15.9)]]
    if v_drive<.18 or abs(v_brake)>.095 or v_restart<.12 or abs(v_end)>.095:
        raise ValueError(f"missing physical acceleration/braking: {v_drive=} {v_brake=} {v_restart=} {v_end=}")
    stop_ok,stop=accepts_stop(arm,settled,t,t0)
    if not stop_ok:
        raise ValueError(f"missing physical slope stop or restart acceleration: {stop}")
    extra=[root/"worlds/calibration_arena.sdf",root/"setup/robot.urdf.xacro",root/"setup/platform/config/control.yaml"]
    out=dict(profile=arm,seed=SEED,source_commit=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
             github_run_id=os.environ.get("GITHUB_RUN_ID"),
             recording_report_sha256=sha(rp),asset_sha256={str(p.relative_to(root)):sha(p) for p in extra},
             settled_pitch_deg=settled,steady_pitch_deg=later,vx_drive=v_drive,vx_braked=v_brake,
             vx_restart=v_restart,vx_end=v_end,profile_seconds_and_m_s=PROFILE,**stop)
    print(json.dumps(out,sort_keys=True,indent=2))
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("root",type=Path);p.add_argument("arm",choices=ARMS)
    a=p.parse_args();run(a.root,a.arm)
