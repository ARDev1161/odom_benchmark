"""Raw IMU -> two relative tilt estimates, without simulator orientation or truth.
First policy is the existing AHRS probe. Second coasts gyro after the same
stationary tilt initialization, to expose gravity correction under acceleration.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from export_inputs import ns
from ahrs_probe import run,step

def export(bag,out):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    raw=[]
    while reader.has_next():
        topic,data,stamp=reader.read_next()
        if topic!="/imu":continue
        msg=deserialize_message(data,Imu)
        t=ns(msg.header.stamp)
        if t!=stamp or (raw and t<=raw[-1]["stamp_ns"]):raise ValueError("IMU timestamps")
        frame=msg.header.frame_id.replace("::","/").rstrip("/").split("/")[-1]
        if frame not in ("imu_link","tb3_imu"):raise ValueError("unknown IMU frame")
        if msg.angular_velocity_covariance[0]==-1 or msg.linear_acceleration_covariance[0]==-1:raise ValueError("unavailable raw IMU")
        raw.append(dict(stamp_ns=t,gyro=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
            accel=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z]))
    if len(raw)<20:raise ValueError("insufficient actual raw IMU")
    valid_count=0;coast=None;prev=None;epoch=None
    with out.open("w") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow(["stamp_ns","valid","epoch","fx","fy","fz","wx","wy","wz","alphax","alphay","alphaz",
                    "qw","qx","qy","qz","coast_w","coast_x","coast_y","coast_z"])
        for row,att in zip(raw,run(raw,planar_gravity_gate=True)):
            t=row["stamp_ns"];g=np.array(row["gyro"]);a=np.array(row["accel"])
            dt=(t-prev["stamp_ns"])/1e9 if prev is not None else 0.
            q=np.array(att["quat_xyzw"])[[3,0,1,2]] if att["valid"] else np.zeros(4)
            continuous=prev is not None and 0<dt<=.02 and epoch==att["epoch"]
            if not att["valid"]:coast=None
            elif not continuous or coast is None:coast=q.copy()
            else:coast=step(coast,.5*(g+np.array(prev["gyro"])),dt)
            alpha=(g-np.array(prev["gyro"]))/dt if continuous else np.zeros(3)
            valid=bool(att["valid"] and continuous and coast is not None)
            w.writerow([t,int(valid),att["epoch"],*a,*g,*alpha,*q,*(coast if coast is not None else np.zeros(4))])
            valid_count+=valid;prev=row;epoch=att["epoch"]
    meta=dict(samples=len(raw),valid=valid_count,orientation_msg_used=False,truth_input=False,
              lever_arm_m=[0.,0.,0.],angular_acceleration="causal backward difference; noise-sensitive",
              attitude="relative yaw, raw gyro and accel; coast comparison resets at gaps",
              planar_gravity_gate=dict(direction_residual_max_m_s2=.10,gyro_norm_max_rad_s=.3,heuristic=True))
    out.with_suffix(".json").write_text(json.dumps(meta,indent=2)+"\n")
    print("SLIP_IMU_EXPORT",json.dumps(meta),flush=True)
    if valid_count<20:raise ValueError("no usable raw IMU intervals")
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    export(a.bag,a.output)
