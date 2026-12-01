"""Cross-platform AHRS audit: use recorded raw IMU, truth only in evaluator.

No parameter tuning on these captures. Compare all policies on the same
timestamps. Absolute tilt is meaningful only with verified IMU rotation.
For an unknown fixed mount report relative rotation ANGLE, invariant to
conjugation by the mount; it is not a full rotation-error metric.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import statistics
import numpy as np
from evaluator import load,validate,interpolate
from ahrs_probe import mul,conj,unit,rotate

MODES={"legacy":{}, "planar":{"planar_gravity_gate":True},
       "settled":{"settled_initialization":True},
       "settled_planar":{"settled_initialization":True,"planar_gravity_gate":True}}

def extract(root,robot):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    meta=json.loads((root/"recording.json").read_text())
    if not meta["pass"] or (robot!="x500" and meta.get("robot")!=robot):raise ValueError("wrong or failed recording")
    hashes=meta.get("file_sha256",{})
    if not hashes or not any(n.endswith(".mcap") for n in hashes):raise ValueError("missing bag hashes")
    for n,h in hashes.items():
        p=(root/n).resolve()
        if not p.is_relative_to(root.resolve()):raise ValueError("unsafe path")
        with p.open("rb") as f:
            if hashlib.file_digest(f,"sha256").hexdigest()!=h:raise ValueError("capture hash")
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    topics=[t.name for t in reader.get_all_topics_and_types() if t.type=="sensor_msgs/msg/Imu"]
    if len(topics)!=1 or (robot=="x500" and topics[0]!="/x500/imu") or (robot!="x500" and not topics[0].endswith("/data_raw")):raise ValueError("raw IMU identity")
    rows=[];frames=set();invalid=0;duplicate=0
    while reader.has_next():
        topic,data,stamp=reader.read_next()
        if topic!=topics[0]:continue
        m=deserialize_message(data,Imu)
        t=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if t!=stamp or t<=0:raise ValueError("timestamp mismatch")
        if rows and t<=rows[-1]["stamp_ns"]:duplicate+=1;continue
        if m.angular_velocity_covariance[0]==-1 or m.linear_acceleration_covariance[0]==-1:invalid+=1;continue
        g=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]
        a=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]
        if not all(math.isfinite(x) for x in g+a):raise ValueError("nonfinite")
        rows.append(dict(stamp_ns=t,gyro=g,accel=a));frames.add(m.header.frame_id)
    if len(rows)<100 or len(frames)!=1:raise ValueError("insufficient IMU or frame changed")
    return rows,dict(topic=topics[0],frame=next(iter(frames)),samples=len(rows),invalid=invalid,nonmonotonic=duplicate,
        truth_hash=hashes.get("truth.jsonl"),transport=meta.get("transport"),source_hashes=hashes)

def angle(q):
    return 2*math.acos(min(1.,abs(float(unit(q)[0]))))
def rmse(values):
    return math.sqrt(statistics.fmean(v*v for v in values)) if values else None
def compare(raw,truth,parallel_verified,observer):
    validate(truth,True);times=[r["stamp_ns"] for r in truth]
    # No evaluator data used when generating attitude.
    outputs={m:list(observer(raw,**kw)) for m,kw in MODES.items()}
    matched={r["stamp_ns"]:interpolate(truth,times,r["stamp_ns"],100_000_000) for r in raw}
    report={};paired={};all_indices={}
    for mode,rows in outputs.items():
        valid=[r for r in rows if r["valid"]]
        indices={r["stamp_ns"]:r for r in valid if matched[r["stamp_ns"]] is not None}
        all_indices[mode]=indices
        report[mode]=dict(samples=len(rows),valid=len(valid),valid_fraction=len(valid)/len(rows),matched=len(indices),
            first_valid_ns=valid[0]["stamp_ns"] if valid else None,epochs=sum(r["reinitialized"] for r in rows),
            gap_count=sum(r["gap"] for r in rows),corrections=sum(r["tilt_correction"] for r in rows))
    common=set.intersection(*(set(v) for v in all_indices.values()))
    # A full common support may be empty if one policy never initializes.
    # Report each comparison against its own baseline common support as well.
    def errors(mode,ts):
        rows=all_indices[mode]
        tilt=[];relative=[];prev=None
        for t in sorted(ts):
            r=rows[t];q=unit(np.array(r["quat_xyzw"])[[3,0,1,2]])
            b=unit(np.array(matched[t]["quat_xyzw"])[[3,0,1,2]])
            if parallel_verified:
                tilt.append(math.degrees(math.acos(float(np.clip(rotate(conj(q),[0,0,1])@rotate(conj(b),[0,0,1]),-1,1)))))
            # Non-overlapping 0.5–0.6 s comparisons within an epoch.
            if prev is None or r["epoch"]!=prev[3] or t-prev[0]>600_000_000:prev=(t,q,b,r["epoch"])
            elif t-prev[0]>=500_000_000:
                relative.append(math.degrees(angle(mul(conj(prev[1]),q))-angle(mul(conj(prev[2]),b))))
                prev=(t,q,b,r["epoch"])
        return dict(tilt_rmse_deg=rmse(tilt),relative_rotation_angle_rmse_deg=rmse(relative),relative_windows=len(relative))
    for m,indices in all_indices.items():
        report[m].update(errors(m,indices.keys()))
        if m!="legacy":
            ts=indices.keys()&all_indices["legacy"].keys()
            paired[m]=dict(common=len(ts),baseline=errors("legacy",ts),candidate=errors(m,ts))
    return dict(policies=report,paired=paired,all_common=len(common),
        tilt_reference="verified parallel X500 mount" if parallel_verified else "not evaluated: mount rotation not verified",
        relative_metric="rotation angle magnitude difference only; not full orientation error")

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--recording",type=Path,required=True);p.add_argument("--robot",choices=("jackal","ridgeback","x500"),required=True)
    p.add_argument("--candidate",type=Path,required=True,help="exact external candidate ahrs_probe.py")
    p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    spec=importlib.util.spec_from_file_location("m11_candidate_ahrs",a.candidate)
    if spec is None or spec.loader is None:raise ValueError("candidate module")
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    raw,source=extract(a.recording,a.robot)
    truth=load(a.recording/"truth.jsonl")
    result=dict(robot=a.robot,source=source,candidate_sha256=hashlib.sha256(a.candidate.read_bytes()).hexdigest(),**compare(raw,truth,a.robot=="x500",module.run))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("CROSS_PLATFORM_AHRS",json.dumps({k:v for k,v in result.items() if k!="source"},allow_nan=False),flush=True)
if __name__=="__main__":main()
