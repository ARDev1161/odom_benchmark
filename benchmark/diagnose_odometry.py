"""Evaluator-only root-cause audit of recorded wheel, IMU and truth streams.
No truth-derived calibration, lag compensation, or estimator input.
"""
import argparse
import bisect
import csv
import json
import math
import statistics
from pathlib import Path
from collections import defaultdict
from evaluator import load, validate, interpolate, yaw
from evaluate_slip import reference
from evaluate_bridge_pose import Stream, raw_streams, integrate, reference as pose_reference

def rmse(x):
    return math.sqrt(statistics.fmean(v*v for v in x)) if x else None

def stats(x):
    return dict(n=len(x), mean=statistics.fmean(x) if x else None,
                rmse=rmse(x), max_abs=max(map(abs,x)) if x else None)

def wrap(x):
    return math.atan2(math.sin(x),math.cos(x))

def gravity_body(q):
    x,y,z,w=q
    return (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y))

def tilt_error(a,b):
    return math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(a,b))))))

def phase_at(commands,t):
    i=bisect.bisect_right([r["stamp_ns"] for r in commands],t)-1
    return commands[i]["phase"] if i>=0 else "preflight"

def audit(recording):
    truth=load(recording/"truth.jsonl");validate(truth,True)
    times=[r["stamp_ns"] for r in truth]
    commands=json.loads((recording/"commands.json").read_text())
    wheel,gyro=raw_streams(recording/"raw.csv")
    phases={}
    for i,c in enumerate(commands):
        lo=c["stamp_ns"]
        hi=commands[i+1]["stamp_ns"] if i+1<len(commands) else times[-1]
        # Interior excludes switching transients. Full phase retained separately.
        phase={}
        for label,a,b in (("full",lo,hi),("interior",lo+500_000_000,hi-100_000_000)):
            if b<=a:continue
            ref=reference(truth,times,a,b)
            pose=pose_reference(truth,times,a,b)
            enc=integrate(wheel,None,a,b);wg=integrate(wheel,gyro,a,b)
            if ref is None or pose is None or enc is None or wg is None:continue
            grid=[a,*wheel.interior(a,b),b]
            ds=sum(.5*(wheel.at(x)[0]+wheel.at(y)[0])*(y-x)*1e-9 for x,y in zip(grid,grid[1:]))
            phase[label]=dict(duration_s=(b-a)*1e-9,truth_ds_m=ref[0],truth_lateral_m=ref[1],
                truth_yaw_rad=ref[2],encoder_ds_m=ds,encoder_yaw_rad=enc[2],gyro_yaw_rad=wg[2],
                wheel_translation_error_m=math.dist(enc[:2],pose[:2]),
                wheel_gyro_translation_error_m=math.dist(wg[:2],pose[:2]),
                encoder_yaw_error_rad=wrap(enc[2]-pose[2]),gyro_yaw_error_rad=wrap(wg[2]-pose[2]))
        phases[c["phase"]]=phase
    tilts=defaultdict(lambda:defaultdict(list))
    with (recording/"imu_full.csv").open() as f:
        for r in csv.DictReader(f):
            if r["valid"]!="1":continue
            t=int(r["stamp_ns"]);ref=interpolate(truth,times,t,60_000_000)
            if ref is None:continue
            target=gravity_body(ref["quat_xyzw"])
            a=[float(r[k]) for k in ("fx","fy","fz")]
            norm=math.sqrt(sum(v*v for v in a))
            p=tilts[phase_at(commands,t)]
            p["acc_norm_minus_g"].append(norm-9.81)
            p["norm_gate_accept"].append(float(abs(norm-9.81)<.8))
            for name,keys in (("ahrs",("qx","qy","qz","qw")),("coast",("coast_x","coast_y","coast_z","coast_w"))):
                actual=gravity_body([float(r[k]) for k in keys])
                p[name+"_tilt_deg"].append(tilt_error(actual,target))
                p[name+"_gravity_error_m_s2"].append(9.81*math.dist(actual,target))
    result=dict(phases=phases,tilt={k:{n:stats(v) for n,v in p.items()} for k,p in tilts.items()},
        recording=json.loads((recording/"recording.json").read_text()))
    print("ROOT_CAUSE_PHASES",json.dumps(phases,allow_nan=False),flush=True)
    print("ROOT_CAUSE_TILT",json.dumps(result["tilt"],allow_nan=False),flush=True)
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument("--recording",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();a.output.write_text(json.dumps(audit(a.recording),indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
