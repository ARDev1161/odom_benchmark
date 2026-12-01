"""Audit a fresh capture against its fixed mounts and normalize raw IMU axes.
Scans stay in their native geometry; export mount separately for relative-pose
conjugation. No raw scan projection, moving TF, truth or command input.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from fixed_sensor_geometry import rotate,covariance,planar_mount
from capture_clearpath_mounts import required


def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()


def imu_row(stamp,frame,g,a,gcov,acov,mount):
    q=mount["quat_xyzw"]
    if gcov[0]==-1 or acov[0]==-1:
        raise ValueError("unavailable IMU component")
    return dict(stamp_ns=stamp,source_frame=frame,axes_frame="base_link",
                measurement_point_xyz_base=mount["xyz"],gyro=rotate(q,g),
                accel_at_sensor=rotate(q,a),gyro_covariance=covariance(q,gcov),
                accel_covariance=covariance(q,acov),accel_at_base_origin=False)


def run(root,robot,out):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu,LaserScan,NavSatFix
    m=json.loads((root/"recording.json").read_text())
    if m.get("robot")!=robot or m.get("pass") is not True:
        raise ValueError("capture not passed")
    hashes=m["file_sha256"]
    if "static-mounts.jsonl" not in hashes or not any(k.endswith(".mcap") for k in hashes):
        raise ValueError("missing mount/bag hash")
    # The producer verifies the sensor artifacts only, not evaluator truth.
    for name,digest in hashes.items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=digest:
            raise ValueError("capture hash mismatch: "+name)
    mounts={}
    for line in (root/"static-mounts.jsonl").read_text().splitlines():
        v=json.loads(line)
        f=v["frame"]
        if f in mounts or v["base"]!="base_link" or v["robot"]!=robot or v["kind"]!=required(robot).get(f):
            raise ValueError("mount identity")
        if v["kind"]=="scan":
            if math.dist(planar_mount(v["xyz"],v["quat_xyzw"]),v["planar_mount"])>1e-8:
                raise ValueError("planar mount mismatch")
        mounts[f]=v
    if set(mounts)!=set(required(robot)):raise ValueError("mount coverage")
    classes={"sensor_msgs/msg/Imu":(Imu,"imu"),"sensor_msgs/msg/LaserScan":(LaserScan,"scan"),
             "sensor_msgs/msg/NavSatFix":(NavSatFix,"gnss")}
    selected={k:classes[t] for k,t in m["selected"].items() if t in classes}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    actual={t.name:t.type for t in reader.get_all_topics_and_types()}
    if any(actual.get(k)!=m["selected"][k] for k in selected):
        raise ValueError("bag topic identity")
    out.mkdir(parents=True,exist_ok=True)
    counts={k:0 for k in selected};last={};frames={};geometries={};duplicates={k:0 for k in selected}
    def xyz(v):return v.x,v.y,v.z
    with (out/"imu_base_axes.jsonl").open("w") as dst:
        while reader.has_next():
            topic,data,stamp=reader.read_next()
            if topic not in selected:continue
            cls,kind=selected[topic];msg=deserialize_message(data,cls)
            t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec;f=msg.header.frame_id
            if t!=stamp or t<=0 or f not in mounts or mounts[f]["kind"]!=kind:
                raise ValueError("sensor stamp/frame mismatch")
            if frames.setdefault(topic,f)!=f:raise ValueError("changing sensor frame")
            if t<=last.get(topic,0):
                duplicates[topic]+=1
                continue
            last[topic]=t;counts[topic]+=1
            if kind=="imu":
                row=imu_row(t,f,xyz(msg.angular_velocity),xyz(msg.linear_acceleration),
                            msg.angular_velocity_covariance,msg.linear_acceleration_covariance,mounts[f])
                dst.write(json.dumps(row,allow_nan=False)+"\n")
            elif kind=="scan":
                geo=[len(msg.ranges),msg.angle_min,msg.angle_increment,msg.angle_max,
                     msg.range_min,msg.range_max,msg.time_increment]
                if not all(math.isfinite(x) for x in geo) or geo[0]<2 or geo[2]<=0 or geo[6]!=0:
                    raise ValueError("unsupported scan geometry")
                if geometries.setdefault(topic,geo)!=geo:raise ValueError("changing scan geometry")
    if set(frames.values())!=set(mounts) or len(frames)!=len(mounts) or min(counts.values())<5:
        raise ValueError("missing physical frame or samples")
    report=dict(robot=robot,seed=m["seed"],mounts=mounts,topic_frames=frames,counts=counts,
                duplicates=duplicates,scan_geometries=geometries,
                source_mount_sha256=hashes["static-mounts.jsonl"],
                imu_output_sha256=sha(out/"imu_base_axes.jsonl"),
                acceleration_point="sensor origin in base axes; lever-arm correction pending",
                scan_relative_pose_frame_conversion="available; RF2O replay not assessed",
                covariance_status="rotated raw values; no calibration claim",replay_ready=False)
    (out/"mount-audit.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_MOUNT_AUDIT",json.dumps(report),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--recording",type=Path,required=True)
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();run(a.recording,a.robot,a.output)
