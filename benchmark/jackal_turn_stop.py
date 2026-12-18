"""Fresh Gazebo fixture: standstill vs rotation with no translation."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

from audit_jackal_course_capture import accepts_pitch, pitch, sha
from jackal_longitudinal_course import approach

SEED=93
DURATION=18.
FAST=(8.2,9.45,.16)
SLOW=(9.65,10.95,-.014)
PHASES={"fast":(8.4,9.37),"slow":(9.88,10.88),"stop":(11.35,13.80),
        "start_drive":(5.3,6.5),"restart":(15.10,15.90)}

def command(elapsed):
    for start,end,omega in (FAST,SLOW):
        if start<=elapsed<end:
            return 0.,omega
    if elapsed>=14.:
        return approach(elapsed-2.),0.
    return (approach(elapsed),0.) if elapsed<12. else (0.,0.)

def heading(row):
    x,y,z,w=row["quat_xyzw"]
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def relative(angle,origin):
    return math.remainder(angle-origin,2*math.pi)

def metrics(rows, ns, window):
    a,b=window
    points=[r for r in rows if a<=(r["stamp_ns"]-ns)/1e9<b]
    if len(points)<int((b-a)*25) or any(not 0<q["stamp_ns"]-p["stamp_ns"]<=60_000_000
                                         for p,q in zip(points,points[1:])):
        raise ValueError("missing truth in physical audit")
    first,last=points[0],points[-1]
    yaw=[relative(heading(r),heading(first)) for r in points]
    return dict(samples=len(points), yaw_deg=math.degrees(yaw[-1]),
                yaw_span_deg=math.degrees(max(yaw)-min(yaw)),
                displacement_m=max(math.dist(r["xyz"],first["xyz"]) for r in points),
                vx=(last["xyz"][0]-first["xyz"][0])*1e9/(last["stamp_ns"]-first["stamp_ns"]),
                pitch_deg=statistics.median(pitch(r) for r in points))

def accept_fixture(rows,t0):
    m={n:metrics(rows,t0,w) for n,w in PHASES.items()}
    fast,slow,stop=(m[k] for k in ("fast","slow","stop"))
    m["slow_motion_observed"]=slow["yaw_deg"]<=-.35 and slow["displacement_m"]<=.03
    return (fast["yaw_deg"]>=6. and fast["displacement_m"]<=.06
            and stop["displacement_m"]<=.02 and stop["yaw_span_deg"]<=.8),m

def run(root,arm):
    root=root.resolve()
    rp=root/"recording.json"
    rec=json.loads(rp.read_text())
    if (arm not in ("flat","downhill") or rec.get("longitudinal_course")!=arm
            or rec.get("turn_stop_holdout") is not True or rec["seed"]!=SEED
            or rec["robot"]!="jackal" or rec["route_mode"] or not rec["pass"]):
        raise ValueError("unexpected or incomplete independent motion capture")
    required=("sensors/metadata.yaml","sensors/sensors_0.mcap","truth.jsonl","static-mounts.jsonl")
    if any(p not in rec["file_sha256"] for p in required):
        raise ValueError("missing recorded sensor or evaluator stream")
    for name,h in rec["file_sha256"].items():
        path=(root/name).resolve()
        if not path.is_relative_to(root) or sha(path)!=h:
            raise ValueError("recording digest mismatch")
    t0=rec["motion_start_ns"]
    if not rec["motion_end_ns"]-t0>=DURATION*1e9:
        raise ValueError("short route")
    rows=[json.loads(l) for l in (root/"truth.jsonl").read_text().splitlines()]
    ok,m=accept_fixture(rows,t0)
    settled=metrics(rows,t0,(.80,1.46))["pitch_deg"]
    if (not ok or m["start_drive"]["vx"]<.18 or m["restart"]["vx"]<.12
            or not accepts_pitch(arm,settled,m["start_drive"]["pitch_deg"])
            or not accepts_pitch(arm,settled,m["stop"]["pitch_deg"])):
        raise ValueError(f"physical fixture did not qualify: {m}")
    assets=("worlds/calibration_arena.sdf","setup/robot.urdf.xacro","setup/platform/config/control.yaml")
    return dict(profile=arm,seed=SEED,motion_start_ns=t0,windows_s=PHASES,metrics=m,
                recording_report_sha256=sha(rp),asset_sha256={p:sha(root/p) for p in assets},
                source_commit=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                github_run_id=os.environ.get("GITHUB_RUN_ID"))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("arm",choices=("flat","downhill"))
    a=p.parse_args()
    print(json.dumps(run(a.root,a.arm),sort_keys=True,indent=2,allow_nan=False))
