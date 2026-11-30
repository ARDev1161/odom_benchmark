"""Capture real Gazebo X500 raw IMU/GNSS and separate model truth."""
import argparse
import hashlib
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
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
    for i,(name,(_,kind)) in enumerate(TOPICS.items(),1):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i,name=name,type=kind,serialization_format="cdr"))
    def sensor(name,m):
        t=ns(m.clock if name=="/clock" else m.header.stamp)
        if t<=last.get(name,0):return
        last[name]=t;counts[name]+=1;writer.write(name,serialize_message(m),t)
        if name!="/clock":frames.setdefault(name,set()).add(m.header.frame_id)
    def on_truth(m):
        for t in m.transforms:
            if t.child_frame_id.split("/")[-1].split("::")[-1]!="x500_0":continue
            s=ns(t.header.stamp)
            if s<=0 or truth and s<=truth[-1]["stamp_ns"]:continue
            x=t.transform.translation;q=t.transform.rotation
            truth.append(dict(stamp_ns=s,xyz=[x.x,x.y,x.z],quat_xyzw=[q.x,q.y,q.z,q.w]))
    for name,(cls,_) in TOPICS.items():subs.append(node.create_subscription(cls,name,lambda m,n=name:sensor(n,m),qos_profile_sensor_data))
    subs.append(node.create_subscription(TFMessage,"/benchmark/truth",on_truth,qos_profile_sensor_data))
    ready=False;start=time.monotonic();flight={}
    try:
        while time.monotonic()-start<(1800 if a.route_mode else 400):
            rclpy.spin_once(node,timeout_sec=.05)
            if not ready and min(counts.values())>=5 and len(truth)>=5:
                (out/"flight-ready").touch();ready=True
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
    report["file_sha256"]={}
    for f in sorted(out.rglob("*")):
        if f.is_file() and (f.suffix in (".mcap",".jsonl") or f.name=="metadata.yaml"):
            with f.open("rb") as stream:report["file_sha256"][str(f.relative_to(out))]=hashlib.file_digest(stream,"sha256").hexdigest()
    (out/"recording.json").write_text(json.dumps(report,indent=2)+"\n");print(json.dumps(report),flush=True)
    if not report["pass"]:raise RuntimeError("X500 actual flight/recording incomplete")
    print("X500_ACTUAL_FLIGHT_RECORDING_PASS",flush=True)
if __name__=="__main__":main()
