"""Replay historical routes with wheel and LiDAR only.
No assumed historical IMU extrinsic, no truth/commands, no synthetic clock.
Verify source lineage across the immutable raw, wheel and RF2O products.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from collections import Counter
from export_clearpath_scans import sha
from clearpath_replay_events import load_pairs


def run(root,wheel,pairs,out):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosgraph_msgs.msg import Clock
    rec=json.loads((root/"recording.json").read_text())
    if rec["pass"] is not True or rec["route_mode"] is not True:raise ValueError("historical route identity")
    hashes=rec["file_sha256"]
    for name,digest in hashes.items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=digest:raise ValueError("sensor capture hash")
    w=json.loads((wheel/"wheel_kinematics.json").read_text())
    s=json.loads((pairs/"scan-sources.json").read_text())
    p=json.loads((pairs/"base-pairs.json").read_text())
    robot=rec["robot"]
    if any(x["robot"]!=robot for x in (w,s,p)) or s["seed"]!=rec["seed"] or p["seed"]!=rec["seed"]:
        raise ValueError("robot or seed mismatch")
    if w["source_hashes"]!=hashes or s["recording_sha256"]!=sha(root/"recording.json") or p["scan_manifest_sha256"]!=sha(pairs/"scan-sources.json"):
        raise ValueError("producer lineage")
    if sha(root/"controller-mounts.json")!=s["mount_snapshot_sha256"]:raise ValueError("historical mount hash")
    if set(s["sources"])!=set(p["sources"]):raise ValueError("LiDAR source mismatch")
    if sha(wheel/"wheel_twist.csv")!=w["output_sha256"]:raise ValueError("wheel hash")
    for source in w["parameter_sources"]:
        f=(root/source["path"]).resolve()
        if not f.is_relative_to(root.resolve()) or sha(f)!=source["sha256"]:raise ValueError("wheel geometry hash")
    events=[];sources={};statuses={}
    model="wheel_twist" if robot=="jackal" else "wheel_planar_twist"
    joint=[k for k,v in rec["selected"].items() if v=="sensor_msgs/msg/JointState"]
    if len(joint)!=1:raise ValueError("joint identity")
    sources["wheel"]=dict(model=model,physical_id=joint[0],geometry=w["geometry"])
    last=0
    with (wheel/"wheel_twist.csv").open() as f:
        for row in csv.DictReader(f):
            t=int(row["stamp_ns"])
            if t<=last:raise ValueError("wheel order")
            last=t
            x=float(row["vx_m_s"]);z=float(row["wz_rad_s"])
            y=float(row["vy_m_s"]) if row["vy_m_s"] else None
            if (y is None)!=(robot=="jackal") or not all(math.isfinite(v) for v in (x,y,z) if v is not None):
                raise ValueError("wheel payload")
            events.append((t,"wheel",model,0,x,y,z))
    if len(events)!=w["samples"]:raise ValueError("wheel count")
    for frame,v in p["sources"].items():
        src=s["sources"][frame]
        f=(pairs/v["base_pairs_file"]).resolve()
        if not f.is_relative_to(pairs.resolve()) or sha(f)!=v["base_pairs_sha256"] or v["physical_id"]!=src["physical_id"] or v["scan_sha256"]!=src["sha256"]:
            raise ValueError("LiDAR product identity")
        statuses[frame]=load_pairs(f,frame,events)
        sources[frame]=dict(model="lidar_twist_se2",physical_id=src["physical_id"],interval_approximation=True)
    rd=rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    if {x.name:x.type for x in rd.get_all_topics_and_types()}.get("/clock")!="rosgraph_msgs/msg/Clock":
        raise ValueError("clock source")
    last=0
    while rd.has_next():
        topic,data,t=rd.read_next()
        if topic!="/clock":continue
        m=deserialize_message(data,Clock).clock
        if t!=m.sec*10**9+m.nanosec or t<=0:raise ValueError("clock stamp")
        if t-last<20_000_000:continue
        last=t;events.append((t,"clock","clock",0,0.,0.,0.))
    events.sort(key=lambda r:(r[0],r[1]=="clock",r[1]))
    counts=Counter(r[1] for r in events)
    if any(counts[k]<5 for k in [*sources,"clock"]):raise ValueError("missing stream")
    out.mkdir(parents=True,exist_ok=True)
    with (out/"events.csv").open("w",newline="") as f:
        wr=csv.writer(f,lineterminator="\n");wr.writerow(["stamp_ns","source","model","start_ns","vx","vy","wz"]);wr.writerows(events)
    report=dict(robot=robot,seed=rec["seed"],sources=sources,counts=dict(counts),
                recording_sha256=sha(root/"recording.json"),events_sha256=sha(out/"events.csv"),
                wheel_product_sha256=sha(wheel/"wheel_kinematics.json"),pair_manifest_sha256=sha(pairs/"base-pairs.json"),
                lidar_pair_status=statuses,omitted_sources={"imu":"historical mount not capture-bound","gnss":"not implemented in local replay"},
                covariance_status="uncalibrated_pilot",production_admitted=False)
    (out/"events.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("HISTORICAL_CLEARPATH_EVENTS",json.dumps(report),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for arg in ("recording","wheel","pairs","output"):p.add_argument("--"+arg,type=Path,required=True)
    a=p.parse_args();run(a.recording,a.wheel,a.pairs,a.output)
