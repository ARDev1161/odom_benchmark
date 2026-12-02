"""Bring-up recording for actual official Clearpath simulator models.

Discover only namespaced raw sensor topic types. Do not record platform odom,
commands or filtered AHRS as independent observations. Truth separate.
"""
import argparse
import hashlib
import json
import math
import os
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState,Imu,LaserScan,NavSatFix
from geometry_msgs.msg import TwistStamped
from tf2_msgs.msg import TFMessage
import rosbag2_py
from capture_reference import reference_report, InitialSupport
NS=10**9
TYPES={"sensor_msgs/msg/JointState":JointState,"sensor_msgs/msg/Imu":Imu,
       "sensor_msgs/msg/LaserScan":LaserScan,"sensor_msgs/msg/NavSatFix":NavSatFix}
def ns(t):return t.sec*NS+t.nanosec
def select(topics,namespace,robot):
    expected={"sensor_msgs/msg/JointState":1,"sensor_msgs/msg/Imu":1,
              "sensor_msgs/msg/LaserScan":1 if robot=="jackal" else 2,
              "sensor_msgs/msg/NavSatFix":1 if robot=="jackal" else 0}
    found={t:[] for t in expected}
    for name,types in topics:
        if not name.startswith("/"+namespace+"/"):continue
        for t in types:
            if t not in expected:continue
            if t=="sensor_msgs/msg/Imu" and not name.endswith("/data_raw"):continue
            found[t].append(name)
    if any(len(found[t])!=n for t,n in expected.items()):return None
    return {name:t for t,names in found.items() for name in names}
def main():
    p=argparse.ArgumentParser();p.add_argument("--robot",choices=["jackal","ridgeback"],required=True)
    p.add_argument("--output",type=Path,required=True);p.add_argument("--seconds",type=float,default=10.)
    p.add_argument("--route-mode",action="store_true");p.add_argument("--seed",type=int,default=0)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    lateral_sign=int(os.environ.get("M11_RIDGEBACK_LATERAL_SIGN","1"))
    if lateral_sign not in (-1,1) or (lateral_sign==-1 and (a.robot!="ridgeback" or a.route_mode)):
        raise ValueError("lateral sign only for short Ridgeback simulation")
    namespace="j100_0000" if a.robot=="jackal" else "r100_0000"
    model=namespace+"/robot"
    rclpy.init();node=rclpy.create_node("clearpath_capture")
    pub=node.create_publisher(TwistStamped,"/"+namespace+"/cmd_vel",10)
    state={"clock":0,"start":None};truth=[];truth_names=set();counts={};frames={};joints={};subs=[]
    writer=None;selected=None;end=False
    # Opt-in for new homogeneous captures, preserving historical smoke behavior.
    preroll=os.environ.get("M11_CAPTURE_REFERENCE_PREROLL","0")=="1"
    capture_floor_ns=0;sensor_bounds={};stale_preroll={};startup=InitialSupport()
    def clock(m):
        state["clock"]=ns(m.clock)
        if writer is not None and state["clock"]>capture_floor_ns:
            writer.write("/clock",serialize_message(m),state["clock"])
    def on_truth(m):
        for t in m.transforms:
            name=t.child_frame_id.lstrip("/")
            if len(truth_names)<100:truth_names.add(name)
            if name!=model:continue
            stamp=ns(t.header.stamp)
            if stamp<=0 or (truth and stamp<=truth[-1]["stamp_ns"]):continue
            x=t.transform.translation;q=t.transform.rotation
            truth.append({"stamp_ns":stamp,"xyz":[x.x,x.y,x.z],"quat_xyzw":[q.x,q.y,q.z,q.w]})
    def sensor(name,m):
        t=ns(m.header.stamp)
        if t<=capture_floor_ns:
            if preroll:stale_preroll[name]=stale_preroll.get(name,0)+1
            return
        if preroll:
            for stamp,payload in startup.offer(name,t,m):
                write_sensor(name,stamp,payload)
        else:
            write_sensor(name,t,m)
    def write_sensor(name,t,m):
        bounds=sensor_bounds.setdefault(name,[t,t])
        bounds[0]=min(bounds[0],t);bounds[1]=max(bounds[1],t)
        counts[name]+=1;frames.setdefault(name,set()).add(m.header.frame_id)
        writer.write(name,serialize_message(m),t)
        if isinstance(m,JointState):
            for n,pos in zip(m.name,m.position):
                if "wheel" in n and math.isfinite(pos):
                    v=joints.setdefault(n,[pos,pos]);v[1]=pos
    subs.append(node.create_subscription(Clock,"/clock",clock,qos_profile_sensor_data))
    subs.append(node.create_subscription(TFMessage,"/benchmark/truth",on_truth,qos_profile_sensor_data))
    started=time.monotonic()
    try:
        while time.monotonic()-started<(1800 if a.route_mode else 180):
            rclpy.spin_once(node,timeout_sec=.025)
            if selected is None:
                # Only time availability is used to arm recording; never pose
                # values, truth interpolation or reference-derived observations.
                if preroll and (not truth or state["clock"]<=0):continue
                selected=select(node.get_topic_names_and_types(),namespace,a.robot)
                if selected is None:continue
                if preroll:capture_floor_ns=max(state["clock"],truth[-1]["stamp_ns"])
                writer=rosbag2_py.SequentialWriter()
                writer.open(rosbag2_py.StorageOptions(uri=str(a.output/"sensors"),storage_id="mcap",storage_preset_profile="zstd_fast" if a.route_mode else ""),rosbag2_py.ConverterOptions("cdr","cdr"))
                writer.create_topic(rosbag2_py.TopicMetadata(id=1,name="/clock",type="rosgraph_msgs/msg/Clock",serialization_format="cdr"))
                for i,(name,kind) in enumerate(sorted(selected.items()),2):
                    counts[name]=0;writer.create_topic(rosbag2_py.TopicMetadata(id=i,name=name,type=kind,serialization_format="cdr"))
                    subs.append(node.create_subscription(TYPES[kind],name,lambda m,n=name:sensor(n,m),qos_profile_sensor_data))
            if preroll and writer is not None and startup.admitted!=set(selected):
                # Only startup admission is delayed. Preserve every subsequent
                # sample and report any reference gaps; no pose values used.
                for name,t,m in startup.flush([v["stamp_ns"] for v in truth]):
                    write_sensor(name,t,m)
            if not state["clock"] or not truth or not counts or min(counts.values())<2 or pub.get_subscription_count()==0:continue
            if state["start"] is None:
                state["start"]=state["clock"]
                if a.route_mode:(a.output/"route-ready").touch()
            if a.route_mode:
                result=a.output/"route-result.json"
                if result.exists():end=json.loads(result.read_text())["success"];break
                continue
            elapsed=(state["clock"]-state["start"])/NS
            cmd=TwistStamped();cmd.header.stamp.sec=state["clock"]//NS;cmd.header.stamp.nanosec=state["clock"]%NS
            if elapsed<a.seconds-1:
                if a.robot=="ridgeback":cmd.twist.linear.y=.15*lateral_sign
                else:cmd.twist.linear.x=.2;cmd.twist.angular.z=.12
            pub.publish(cmd)
            if elapsed>=a.seconds:end=True;break
    finally:
        stop=TwistStamped();stop.header.stamp.sec=state["clock"]//NS;stop.header.stamp.nanosec=state["clock"]%NS;pub.publish(stop)
        topics=node.get_topic_names_and_types();node.destroy_node();rclpy.shutdown();del writer
        (a.output/"truth.jsonl").write_text("".join(json.dumps(t)+"\n" for t in truth))
        # Compare from actual motion-start reference, not spawn settling.
        motion=[t for t in truth if state["start"] is not None and t["stamp_ns"]>=state["start"]]
        dx=dy=distance=0.
        if len(motion)>1:
            dx=motion[-1]["xyz"][0]-motion[0]["xyz"][0];dy=motion[-1]["xyz"][1]-motion[0]["xyz"][1]
            distance=math.hypot(dx,dy)
        wheels=sum(abs(x[1]-x[0])>.1 for x in joints.values())
        report={"robot":a.robot,"route_mode":a.route_mode,"seed":a.seed,"completed":end,"selected":selected,"counts":counts,"frames":{k:sorted(v) for k,v in frames.items()},
                "truth_names":sorted(truth_names),"truth_samples":len(truth),"dx_m":dx,"dy_m":dy,"displacement_m":distance,
                "wheel_joints_changed":wheels,"discovered_topics":topics,"wall_s":time.monotonic()-started,
                "motion_start_ns":state["start"],"motion_end_ns":state["clock"],
                "lateral_sign":lateral_sign if a.robot=="ridgeback" and not a.route_mode else None}
        report["pass"]=end and len(motion)>20 and distance>.25 and wheels>=4 and bool(counts) and min(counts.values())>=5 and (a.robot!="ridgeback" or abs(dy)>.25)
        traveled=sum(math.dist(x["xyz"][:2],y["xyz"][:2]) for x,y in zip(motion,motion[1:]))
        report["travel_m"]=traveled
        if a.route_mode:
            report["pass"]=end and len(motion)>20 and traveled>35 and wheels>=4 and bool(counts) and min(counts.values())>=5
        if preroll:
            support=reference_report(truth,capture_floor_ns,sensor_bounds)
            report["reference_preroll"]=support
            report["preroll_dropped_stale"]=stale_preroll
            report["preroll_dropped_unbracketed"]=startup.dropped
            report["preroll_admitted_streams"]=sorted(startup.admitted)
            report["pass"]=report["pass"] and set(sensor_bounds)==set(selected or {}) and support["initial_truth_covered"]
        report["file_sha256"]={}
        for f in sorted(a.output.rglob("*")):
            # New captures bind generated geometry, route outcome and controller
            # mounts to the same immutable recording inventory.
            bound=preroll and (f.name in ("controller.yaml","controller-mounts.json","route-result.json") or
                (f.is_relative_to(a.output/"setup") and f.suffix in (".yaml",".urdf",".xacro",".xml")))
            if f.is_file() and (f.suffix in (".mcap",".jsonl") or f.name=="metadata.yaml" or bound):
                with f.open("rb") as stream:report["file_sha256"][str(f.relative_to(a.output))]=hashlib.file_digest(stream,"sha256").hexdigest()
        (a.output/"recording.json").write_text(json.dumps(report,indent=2)+"\n");print(json.dumps(report),flush=True)
    if not report["pass"]:raise RuntimeError("actual Clearpath motion/sensor/truth bring-up incomplete")
    print("CLEARPATH_ACTUAL_MOVING_RECORDING_PASS",a.robot,flush=True)
if __name__=="__main__":main()
