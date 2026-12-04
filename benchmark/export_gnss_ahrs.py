"""Extract actual fix and inertial samples; never read truth or simulator attitude."""
import argparse
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu,NavSatFix

def run(root,robot,out,include_gnss=True):
    report=json.loads((root/"recording.json").read_text())
    if not report["pass"]:raise ValueError("failed source recording")
    for name,expected in report.get("file_sha256",{}).items():
        if name=="truth.jsonl":continue  # evaluator verifies truth independently
        path=(root/name).resolve()
        if not path.is_relative_to(root.resolve()):raise ValueError("unsafe path")
        with path.open("rb") as f:
            if hashlib.file_digest(f,"sha256").hexdigest()!=expected:raise ValueError("recording hash")
    if robot=="jackal" and report["robot"]!="jackal":raise ValueError("wrong robot")
    if robot=="x500" and not report["flight"]["success"]:raise ValueError("wrong flight")
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    types={t.name:t.type for t in r.get_all_topics_and_types()}
    requested={"imu":"sensor_msgs/msg/Imu"}
    if include_gnss:requested["gps"]="sensor_msgs/msg/NavSatFix"
    sources={kind:[n for n,t in types.items() if t==typ] for kind,typ in requested.items()}
    if any(len(v)!=1 for v in sources.values()):raise ValueError("ambiguous physical source")
    names={v[0]:k for k,v in sources.items()}
    if robot=="jackal" and not sources["imu"][0].endswith("/data_raw"):raise ValueError("not raw IMU")
    out.mkdir(parents=True,exist_ok=True)
    counts=Counter();covtypes=Counter();last={};frames={}
    with (out/"fix.txt").open("w") as fix,(out/"imu.jsonl").open("w") as imu:
        while r.has_next():
            topic,data,stamp=r.read_next()
            if topic not in names:continue
            kind=names[topic]
            m=deserialize_message(data,NavSatFix if kind=="gps" else Imu)
            t=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            if stamp!=t or t<=0:raise ValueError("stamp mismatch")
            if t<=last.get(kind,0):
                counts[kind+"_nonmonotonic"]+=1;continue
            last[kind]=t;counts[kind]+=1
            frames.setdefault(kind,set()).add(m.header.frame_id)
            if kind=="gps":
                covtype=int(m.position_covariance_type);covtypes[covtype]+=1
                # Known approximated/diagonal/full covariance: retain actual values.
                # Unknown covariance is empty, not replaced with a guessed matrix.
                c=list(m.position_covariance) if covtype in (1,2,3) else []
                fix.write(" ".join(map(str,[t,m.latitude,m.longitude,m.altitude,m.status.status,len(c),*c]))+"\n")
            else:
                if m.angular_velocity_covariance[0]==-1 or m.linear_acceleration_covariance[0]==-1:
                    counts["imu_unavailable"]+=1;continue
                g=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]
                a=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]
                if not all(math.isfinite(v) for v in g+a):raise ValueError("nonfinite IMU")
                imu.write(json.dumps(dict(stamp_ns=t,gyro=g,accel=a))+"\n")
    if any(counts[k]<5 or len(frames.get(k,()))!=1 for k in requested):raise ValueError("missing or changing source")
    meta=dict(robot=robot,topics=sources,counts=counts,covariance_types=covtypes,gnss_exported=include_gnss,
              frames={k:sorted(v) for k,v in frames.items()},recording_hashes=report.get("file_sha256",{}))
    (out/"sources.json").write_text(json.dumps(meta,indent=2)+"\n")
    print("ACTUAL_GNSS_IMU",json.dumps(meta),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True)
    p.add_argument("--robot",choices=["jackal","x500"],required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--ahrs-only",action="store_true",help="Require and deserialize only the raw IMU stream")
    a=p.parse_args();run(a.root,a.robot,a.output,include_gnss=not a.ahrs_only)
