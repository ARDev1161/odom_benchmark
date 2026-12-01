"""Evaluator-only attribution of bridge error and camera-scale diagnostics.

Truth-derived quantities never leave the evaluator as estimator inputs.
No parameter fitting or truth-based calibration of tested captures.
"""
import argparse
import bisect
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path
from evaluator import load, validate, interpolate, yaw
from evaluate_bridge import ref_velocity
from evaluate_bridge_pose import reference, rot, wrap
from flow_world import MOUNT_X,MOUNT_Z,FLOOR_DISTANCE

def rotate3(q,v):
    x,y,z,w=q
    return (
        (1-2*(y*y+z*z))*v[0]+2*(x*y-w*z)*v[1]+2*(x*z+w*y)*v[2],
        2*(x*y+w*z)*v[0]+(1-2*(x*x+z*z))*v[1]+2*(y*z-w*x)*v[2],
        2*(x*z-w*y)*v[0]+2*(y*z+w*x)*v[1]+(1-2*(x*x+y*y))*v[2])

def camera_height(p,plane_z=.002):
    return p["xyz"][2]+rotate3(p["quat_xyzw"],(MOUNT_X,0.,MOUNT_Z))[2]-plane_z

def error_attribution(p,truth,times):
    if not p["valid"]:return None
    lo,hi=p["anchor_ns"],p["stamp_ns"]
    start=ref_velocity(truth,times,lo);end=ref_velocity(truth,times,hi)
    pose=reference(truth,times,lo,hi)
    if start is None or end is None or pose is None:return None
    t=(hi-lo)*1e-9
    initial=(p["anchor_vx"]-start[0],p["anchor_vy"]-start[1])
    # Initial velocity error propagates as a constant vector in anchor
    # axes under unconstrained inertial integration. No oracle estimator.
    translation=(p["dx_m"]-pose[0],p["dy_m"]-pose[1])
    initial_displacement=tuple(x*t for x in initial)
    residual=tuple(x-y for x,y in zip(translation,initial_displacement))
    final=rot(p["dyaw_rad"],(p["vx"],p["vy"]))
    ref_final=rot(pose[2],end)
    velocity_residual=tuple(x-y-z for x,y,z in zip(final,ref_final,initial))
    return dict(kind=p["kind"],anchor_ns=lo,horizon_ns=hi-lo,
        anchor_error_m_s=math.hypot(*initial),initial_displacement_error_m=math.hypot(*initial_displacement),
        translation_error_m=math.hypot(*translation),propagation_residual_m=math.hypot(*residual),
        velocity_propagation_residual_m_s=math.hypot(*velocity_residual),
        initial_displacement_xy=initial_displacement,propagation_residual_xy=residual,
        yaw_error_rad=wrap(p["dyaw_rad"]-pose[2]))

def flow_scale(flow,truth,times,commands):
    ct=[r["stamp_ns"] for r in commands]
    out=[]
    for r in flow:
        if r["reason"]!="ok":continue
        lo,hi=r["start_ns"],r["stamp_ns"];dt=(hi-lo)*1e-9
        a,b=(interpolate(truth,times,t,60_000_000) for t in (lo,hi))
        if a is None or b is None:continue
        pa,pb=(rotate3(p["quat_xyzw"],(MOUNT_X,0.,MOUNT_Z)) for p in (a,b))
        delta=tuple(b["xyz"][i]+pb[i]-a["xyz"][i]-pa[i] for i in (0,1))
        yaw_a=yaw(a["quat_xyzw"]);dyaw=wrap(yaw(b["quat_xyzw"])-yaw_a)
        ref=rot(-yaw_a-.5*dyaw,tuple(x/dt for x in delta))
        measured=(r["vx"],r["vy"])
        h=(camera_height(a)+camera_height(b))/2
        # Near pure translation: compare velocity scale, not ratio of
        # tiny vectors or turning geometry. These criteria are evaluator-only.
        speed=math.hypot(*ref)
        scale_ratio=sum(x*y for x,y in zip(measured,ref))/(speed*speed) if speed>=.10 and abs(dyaw)<.003 else None
        j=bisect.bisect_right(ct,lo)-1
        phase=commands[j]["phase"] if j>=0 and bisect.bisect_left(ct,hi)-1==j else "transition_or_preflight"
        out.append(dict(stamp_ns=hi,phase=phase,height_m=h,nominal_height_m=FLOOR_DISTANCE,
            expected_height_scale=FLOOR_DISTANCE/h if h>0 else None,observed_scale=scale_ratio,
            reference_speed_m_s=speed,flow_speed_m_s=math.hypot(*measured)))
    return out

def rms(v):return math.sqrt(statistics.fmean(x*x for x in v)) if v else None
def summarize(rows):
    by=defaultdict(list)
    for r in rows:by[(r["kind"],r["horizon_ns"])].append(r)
    return {"/".join(map(str,k)):dict(n=len(v),**{f:rms([r[f] for r in v]) for f in (
        "anchor_error_m_s","initial_displacement_error_m","translation_error_m","propagation_residual_m","velocity_propagation_residual_m_s")})
        for k,v in sorted(by.items())}
def main():
    p=argparse.ArgumentParser()
    for k in ("recording","baseline","candidate","output"):p.add_argument("--"+k,type=Path,required=True)
    a=p.parse_args();truth=load(a.recording/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    commands=json.loads((a.recording/"commands.json").read_text())
    flow=flow_scale(load(a.recording/"raw.flow.jsonl"),truth,times,commands)
    by_phase=defaultdict(list)
    for r in flow:by_phase[r["phase"]].append(r)
    scale={}
    for phase,v in by_phase.items():
        h=[r["height_m"] for r in v]
        ratios=[r["observed_scale"] for r in v if r["observed_scale"] is not None]
        scale[phase]=dict(n=len(v),height_m_median=statistics.median(h),height_m_min=min(h),height_m_max=max(h),
            scale_n=len(ratios),observed_scale_median=statistics.median(ratios) if ratios else None,
            expected_height_scale_median=statistics.median([r["expected_height_scale"] for r in v]))
    # Check the known stationary interval independently of accepted flow.
    stationary=[camera_height(r) for r in truth if commands[0]["stamp_ns"]+500_000_000<=r["stamp_ns"]<commands[1]["stamp_ns"]-100_000_000]
    result=dict(scale=scale,stationary_height_m_median=statistics.median(stationary),
                nominal_height_m=FLOOR_DISTANCE,scope="evaluator-only; no truth-derived estimator parameters")
    for name,path in (("baseline",a.baseline/"gyro_coast.predictions.jsonl"),("corrected",a.candidate/"corrected.predictions.jsonl")):
        rows=[v for p in load(path) if (v:=error_attribution(p,truth,times)) is not None]
        result[name]=summarize(rows)
        worst=sorted([r for r in rows if r["kind"]=="rolling" and r["horizon_ns"]==2_000_000_000],key=lambda r:r["translation_error_m"],reverse=True)[:3]
        result[name+"_worst"]=worst
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("M11_ERROR_ATTRIBUTION",json.dumps(result,allow_nan=False),flush=True)
if __name__=="__main__":main()
