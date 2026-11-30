"""Extract actual raw wheel rates, gyro and clock from an MCAP recording.
No truth, odom, cmd_vel or synthesized lateral-speed measurement is read.
Output is stable by acquisition timestamp; sample selection is explicit.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState, Imu
from rosgraph_msgs.msg import Clock

def ns(t):return t.sec*10**9+t.nanosec
def extract(path,output):
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr","cdr"))
    classes={"/joint_states":JointState,"/imu":Imu,"/clock":Clock}
    rows=[];frames={};last={}
    counts={"wheel":0,"imu":0,"clock":0}
    while r.has_next():
        topic,data,stamp=r.read_next()
        if topic not in classes:continue
        msg=deserialize_message(data,classes[topic])
        t=ns(msg.clock if topic=="/clock" else msg.header.stamp)
        if t!=stamp or t<=0:raise ValueError("bag/header stamp mismatch")
        if topic=="/clock":
            # Evaluation cadence depends on simulation clock only.
            if t-last.get("clock",-10**12)<20_000_000:continue
            kind="clock";v0=v1=0.
        elif topic=="/joint_states":
            frames.setdefault(topic,set()).add(msg.header.frame_id)
            if len(msg.name)!=len(set(msg.name)) or len(msg.velocity)!=len(msg.name):
                raise ValueError("invalid raw JointState velocity")
            v=dict(zip(msg.name,msg.velocity))
            v0,v1=v["wheel_left_joint"],v["wheel_right_joint"]
            kind="wheel"
            if t-last.get(kind,-10**12)<20_000_000:continue
        else:
            frames.setdefault(topic,set()).add(msg.header.frame_id)
            # Fixed, identity-rotation imu mount in pinned upstream model.
            # Accept the scoped names emitted by the simulator bridge.
            frame=msg.header.frame_id.replace("::","/").rstrip("/")
            if not frame or frame.split("/")[-1] not in ("imu_link","tb3_imu"):
                raise ValueError(f"unrecognized IMU frame {frame!r}")
            if msg.angular_velocity_covariance[0]==-1:
                raise ValueError("gyro unavailable")
            kind="imu";v0=msg.angular_velocity.z;v1=0.
        if not math.isfinite(v0) or not math.isfinite(v1):raise ValueError("nonfinite input")
        if t<=last.get(kind,0):raise ValueError("nonmonotonic or duplicate source stamp")
        last[kind]=t;counts[kind]+=1
        rows.append((t,kind,v0,v1))
    if min(counts.values())<5:raise ValueError("missing source")
    priority={"wheel":0,"imu":1,"clock":2}
    rows.sort(key=lambda row:(row[0],priority[row[1]]))
    with output.open("w",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerow(("stamp_ns","kind","v0","v1"));writer.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps({
        "counts":counts,"frames":{k:sorted(v) for k,v in frames.items()},
        "wheel_min_period_ns":20_000_000,"clock_min_period_ns":20_000_000,
        "gyro_variance_rad2_s2":4e-8,"gyro_variance_source":"pinned upstream SDF noise stddev 2e-4",
        "wheel_variance_rad2_s2":0.01,"wheel_variance_source":"pilot assumed model noise; not calibrated"
    },indent=2)+"\n")
    print("RAW_MCAP_EXPORT",counts,flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();extract(a.bag,a.output)
