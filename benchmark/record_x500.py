"""Capture real Gazebo X500 raw IMU/GNSS and separate model truth."""
import argparse
import hashlib
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from collections import Counter
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu,NavSatFix
from tf2_msgs.msg import TFMessage
import rosbag2_py
from x500_route_metrics import evaluate
TOPICS={"/clock":(Clock,"rosgraph_msgs/msg/Clock"),"/x500/imu":(Imu,"sensor_msgs/msg/Imu"),"/x500/gps":(NavSatFix,"sensor_msgs/msg/NavSatFix")}
def ns(t):return t.sec*10**9+t.nanosec
def main():
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,required=True);p.add_argument("--route-mode",action="store_true");a=p.parse_args();out=a.output
    writer=rosbag2_py.SequentialWriter();writer.open(rosbag2_py.StorageOptions(uri=str(out/"sensors"),storage_id="mcap",storage_preset_profile="zstd_fast" if a.route_mode else ""),rosbag2_py.ConverterOptions("cdr","cdr"))
    rclpy.init();node=rclpy.create_node("x500_capture")
    counts={k:0 for k in TOPICS};frames={};last={};truth=[];subs=[]
    first={};duplicates=Counter();gaps={k:[] for k in TOPICS};ready_stamp=None;continuous_start=None
    # Deep DDS queues protect the recorder from scheduling bursts. IMU and
    # GNSS must negotiate reliable transport; clock/truth use best effort.
    reliable=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE,history=HistoryPolicy.KEEP_LAST)
    best_effort=QoSProfile(depth=4096,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE,history=HistoryPolicy.KEEP_LAST)
    for i,(name,(_,kind)) in enumerate(TOPICS.items(),1):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i,name=name,type=kind,serialization_format="cdr"))
    def sensor(name,m):
        t=ns(m.clock if name=="/clock" else m.header.stamp)
        nonlocal continuous_start
        if t<=last.get(name,0):duplicates[name]+=1;return
        previous=last.get(name)
        if previous is None:first[name]=t
        if previous is not None and t-previous>50_000_000:gaps[name].append([previous,t])
        if name=="/x500/imu":
            if previous is None or t-previous>50_000_000:continuous_start=t
        last[name]=t;counts[name]+=1;writer.write(name,serialize_message(m),t)
        if name!="/clock":frames.setdefault(name,set()).add(m.header.frame_id)
    def on_truth(m):
        for t in m.transforms:
            if t.child_frame_id.split("/")[-1].split("::")[-1]!="x500_0":continue
            s=ns(t.header.stamp)
            if s<=0 or truth and s<=truth[-1]["stamp_ns"]:continue
            x=t.transform.translation;q=t.transform.rotation
            truth.append(dict(stamp_ns=s,xyz=[x.x,x.y,x.z],quat_xyzw=[q.x,q.y,q.z,q.w]))
    for name,(cls,_) in TOPICS.items():subs.append(node.create_subscription(cls,name,lambda m,n=name:sensor(n,m),best_effort if name=="/clock" else reliable))
    subs.append(node.create_subscription(TFMessage,"/benchmark/truth",on_truth,best_effort))
    ready=False;start=time.monotonic();flight={}
    try:
        while time.monotonic()-start<(1800 if a.route_mode else 400):
            rclpy.spin_once(node,timeout_sec=.05)
            if not ready and min(counts.values())>=5 and len(truth)>=5 and continuous_start is not None and last["/x500/imu"]-continuous_start>=1_000_000_000:
                ready_stamp=last["/x500/imu"]
                (out/"flight-ready").write_text(str(ready_stamp)+"\n");ready=True
                print("X500_CAPTURE_READY",ready_stamp,flush=True)
            if (out/"flight-result.json").exists():
                flight=json.loads((out/"flight-result.json").read_text());break
    finally:
        node.destroy_node();rclpy.shutdown();del writer
        (out/"truth.jsonl").write_text("".join(json.dumps(r)+"\n" for r in truth))
    z=[r["xyz"][2] for r in truth]
    horizontal=max((math.dist(r["xyz"][:2],truth[0]["xyz"][:2]) for r in truth),default=0)
    height=max(z)-min(z) if z else 0
    report={"flight":flight,"counts":counts,"frames":{k:sorted(v) for k,v in frames.items()},"truth_samples":len(truth),"altitude_span_m":height,"max_horizontal_displacement_m":horizontal}
    report["pass"]=bool(flight.get("success")) and height>1.0 and horizontal>1.0 and len(truth)>50 and min(counts.values())>20
    if a.route_mode:
        result=evaluate(truth,flight) if report["pass"] else dict(pass_route=False,reason="flight failed")
        report["route_metrics"]=result
        report["pass"]=report["pass"] and result["pass_route"]
        (out/"route-metrics.json").write_text(json.dumps(result,indent=2)+"\n")
    transport=dict(first_stamp_ns=first,last_stamp_ns=last,nonincreasing_samples=dict(duplicates),gaps_over_50ms=gaps,
                   ready_imu_stamp_ns=ready_stamp,qos="reliable IMU/GNSS depth 4096, best effort clock/truth depth 4096")
    post_ready=[g for g in gaps["/x500/imu"] if ready_stamp is not None and g[1]>ready_stamp]
    transport["post_ready_imu_gaps"]=post_ready
    transport["continuous_imu_pass"]=ready_stamp is not None and not post_ready and last.get("/x500/imu",0)>=truth[-1]["stamp_ns"]-100_000_000 if truth else False
    report["transport"]=transport
    (out/"capture-integrity.json").write_text(json.dumps(transport,indent=2)+"\n")
    print("X500_CAPTURE_INTEGRITY",json.dumps(transport),flush=True)
    if a.route_mode:report["pass"]=report["pass"] and transport["continuous_imu_pass"]
    report["file_sha256"]={}
    for f in sorted(out.rglob("*")):
        if f.is_file() and (f.suffix in (".mcap",".jsonl") or f.name=="metadata.yaml"):
            with f.open("rb") as stream:report["file_sha256"][str(f.relative_to(out))]=hashlib.file_digest(stream,"sha256").hexdigest()
    (out/"recording.json").write_text(json.dumps(report,indent=2)+"\n");print(json.dumps(report),flush=True)
    if not report["pass"]:raise RuntimeError("X500 actual flight/recording incomplete")
    print("X500_ACTUAL_FLIGHT_RECORDING_PASS",flush=True)
if __name__=="__main__":main()
