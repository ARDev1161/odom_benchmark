"""Fresh Clearpath physical-source event stream; no truth read.

LiDAR pair log(SE2)/dt is an interval-average approximation at the end stamp,
not an instantaneous measurement. Retain start stamp and producer rejection counts.
No GNSS fusion or acceleration integration is claimed by this planar pilot.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from collections import Counter
from export_clearpath_scans import sha
from fixed_sensor_geometry import rotate,covariance


def average_twist(dx,dy,h,dt):
    if not all(math.isfinite(x) for x in (dx,dy,h,dt)) or not .05<=dt<=.2 or abs(h)>math.pi:
        raise ValueError("unsupported interval")
    if abs(h)<1e-7:
        a=1-h*h/6
        b=h/2-h**3/24
    else:
        a=math.sin(h)/h
        b=(1-math.cos(h))/h
    k=(a*a+b*b)*dt
    return (a*dx+b*dy)/k,(-b*dx+a*dy)/k,h/dt


def load_pairs(path,source,events):
    counts=Counter()
    end=0
    with path.open() as f:
        for r in csv.DictReader(f):
            a,b=int(r["start_ns"]),int(r["end_ns"])
            if a<=end or b<=a:raise ValueError("pair interval overlap")
            end=b
            counts[r["status"]]+=1
            if r["status"]!="ok":continue
            v=average_twist(*(float(r[k]) for k in ("dx","dy","dyaw")),(b-a)*1e-9)
            events.append((b,source,"lidar_twist_se2",a,*v))
    return dict(counts)


def run(root,scans,pairs,out,robot):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState,Imu
    from rosgraph_msgs.msg import Clock
    from clearpath_wheel_kinematics import discover,twist
    rec=json.loads((root/"recording.json").read_text())
    if rec.get("robot")!=robot or rec.get("pass") is not True:raise ValueError("capture identity")
    h=rec["file_sha256"]
    if "static-mounts.jsonl" not in h or not any(k.endswith(".mcap") for k in h):
        raise ValueError("capture-bound mount and bag required")
    for name,digest in h.items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=digest:raise ValueError("capture hash mismatch")
    mount_rows=[json.loads(x) for x in (root/"static-mounts.jsonl").read_text().splitlines()]
    imu=[v for v in mount_rows if v["kind"]=="imu"]
    if len(imu)!=1 or imu[0]["robot"]!=robot or imu[0]["base"]!="base_link":raise ValueError("IMU mount")
    mount=imu[0]
    manifest=json.loads((scans/"scan-sources.json").read_text())
    pair_manifest=json.loads((pairs/"base-pairs.json").read_text())
    if manifest["recording_sha256"]!=sha(root/"recording.json") or manifest["mount_snapshot_sha256"]!=h["static-mounts.jsonl"] or pair_manifest["scan_manifest_sha256"]!=sha(scans/"scan-sources.json"):
        raise ValueError("pair lineage")
    if manifest["robot"]!=robot or pair_manifest["robot"]!=robot or set(manifest["sources"])!=set(pair_manifest["sources"]):
        raise ValueError("pair source identity")
    events=[];sources={};rejected={}
    for f,v in pair_manifest["sources"].items():
        s=manifest["sources"][f]
        if v["physical_id"]!=s["physical_id"] or v["scan_sha256"]!=s["sha256"]:raise ValueError("source lineage")
        p=(pairs/v["base_pairs_file"]).resolve()
        if not p.is_relative_to(pairs.resolve()) or sha(p)!=v["base_pairs_sha256"]:raise ValueError("base pairs hash")
        if f not in ("lidar2d_0_laser","lidar2d_1_laser"):raise ValueError("unknown lidar ID")
        rejected[f]=load_pairs(p,f,events)
        sources[f]=dict(model="lidar_twist_se2",physical_id=s["physical_id"],covariance="uncalibrated pilot only",interval_approximation=True)
    types={"sensor_msgs/msg/JointState":(JointState,"wheel"),"sensor_msgs/msg/Imu":(Imu,"imu")}
    topics={k:types[v] for k,v in rec["selected"].items() if v in types}
    if sorted(v[1] for v in topics.values())!=["imu","wheel"]:raise ValueError("sensor cardinality")
    topics["/clock"]=(Clock,"clock")
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    actual={t.name:t.type for t in reader.get_all_topics_and_types()}
    if any(actual.get(k)!=rec["selected"][k] for k in topics if k!="/clock") or actual.get("/clock")!="rosgraph_msgs/msg/Clock":
        raise ValueError("bag source identity")
    inventory={"generated_description_hashes":{str(p.relative_to(root)):sha(p) for p in (root/"setup").rglob("*.yaml") if p.is_file()}}
    g=None;last={};duplicates=Counter();gyro_var=[]
    while reader.has_next():
        topic,data,t=reader.read_next()
        if topic not in topics:continue
        cls,kind=topics[topic];msg=deserialize_message(data,cls)
        stamp=msg.clock if kind=="clock" else msg.header.stamp
        if t!=stamp.sec*10**9+stamp.nanosec or t<=0:raise ValueError("time mismatch")
        if t<=last.get(kind,0):duplicates[kind]+=1;continue
        if kind=="clock" and t-last.get(kind,0)<20_000_000:continue
        last[kind]=t
        if kind=="clock":
            events.append((t,"clock","clock",0,0.,0.,0.));continue
        if kind=="wheel":
            if msg.header.frame_id!="base_link" or len(msg.name)!=len(msg.velocity) or len(set(msg.name))!=len(msg.name):raise ValueError("joint identity")
            values={n:v for n,v in zip(msg.name,msg.velocity) if "wheel" in n}
            if g is None:g,used,controller=discover(root,inventory,robot,sorted(values))
            if set(values)!=set(g["joints"]):raise ValueError("wheel names changed")
            x,y,z=twist(g,values)
            model="wheel_twist" if y is None else "wheel_planar_twist"
            # Blank lateral payload is retained on differential drive.
            events.append((t,"wheel",model,0,x,y,z))
            sources["wheel"]=dict(model=model,physical_id=topic,geometry=g,parameter_sources=used,covariance="uncalibrated pilot only")
        else:
            if msg.header.frame_id!=mount["frame"] or msg.angular_velocity_covariance[0]==-1:
                raise ValueError("raw gyro identity")
            v=msg.angular_velocity
            z=rotate(mount["quat_xyzw"],(v.x,v.y,v.z))[2]
            cov=covariance(mount["quat_xyzw"],msg.angular_velocity_covariance)
            gyro_var.append(cov[8])
            events.append((t,"imu","gyro_z",0,None,None,z))
            sources["imu"]=dict(model="gyro_z",physical_id=topic,mount=mount,covariance="uncalibrated pilot only")
    if g is None or not gyro_var:raise ValueError("missing wheel/IMU")
    sources["imu"]["raw_rotated_z_variance_range"]=[min(gyro_var),max(gyro_var)]
    if len({s["physical_id"] for s in sources.values()})!=len(sources):raise ValueError("duplicate physical source")
    events.sort(key=lambda r:(r[0],r[1]=="clock",r[1]))
    counts=Counter(r[1] for r in events)
    if any(counts[k]<5 for k in [*sources,"clock"]):raise ValueError("source without enough events")
    out.mkdir(parents=True,exist_ok=True)
    with (out/"events.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(["stamp_ns","source","model","start_ns","vx","vy","wz"]);w.writerows(events)
    report=dict(robot=robot,seed=rec["seed"],sources=sources,counts=dict(counts),duplicates=dict(duplicates),
                lidar_pair_status=rejected,recording_sha256=sha(root/"recording.json"),events_sha256=sha(out/"events.csv"),
                pair_manifest_sha256=sha(pairs/"base-pairs.json"),covariance_status="not_calibrated",production_admitted=False)
    (out/"events.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_REPLAY_EVENTS",json.dumps(report),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for a in ("recording","scans","pairs","output"):p.add_argument("--"+a,type=Path,required=True)
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    a=p.parse_args();run(a.recording,a.scans,a.pairs,a.output,a.robot)
