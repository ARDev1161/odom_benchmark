"""Record actual ROS sensor messages and separate Gazebo model truth.

Only an open-loop simulation command is published. Truth never enters the
controller or the bag of estimator inputs. No estimator accuracy claim.
"""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, Imu, LaserScan, Image
from geometry_msgs.msg import Twist
from collections import Counter
from tf2_msgs.msg import TFMessage
import rosbag2_py

TOPICS={
    "/clock":(Clock,"rosgraph_msgs/msg/Clock"),
    "/joint_states":(JointState,"sensor_msgs/msg/JointState"),
    "/imu":(Imu,"sensor_msgs/msg/Imu"),
    "/scan":(LaserScan,"sensor_msgs/msg/LaserScan"),
    "/camera/image_raw":(Image,"sensor_msgs/msg/Image"),
    "/down_flow/image":(Image,"sensor_msgs/msg/Image"),
}
def ns(t):return t.sec*10**9+t.nanosec
def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--seconds",type=float,default=24)
    p.add_argument("--seed",type=int,default=0)
    p.add_argument("--settle-seconds",type=int,choices=(0,4),default=0,help="additional stationary sim-time preflight; fixed maneuver sequence unchanged")
    p.add_argument("--route-mode",action="store_true")
    a=p.parse_args()
    if a.route_mode or a.seconds!=24:raise ValueError("short physical slip pilot uses a fixed 24 second open-loop sequence")
    if not 5<=a.seconds<=60:raise ValueError("duration 5..60 seconds")
    a.output.mkdir(parents=True,exist_ok=True)
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(a.output/"sensors"),storage_id="mcap",storage_preset_profile="zstd_fast" if a.route_mode else ""),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    for i,(name,(_,kind)) in enumerate(TOPICS.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i+1,name=name,type=kind,serialization_format="cdr"))
    rclpy.init();node=rclpy.create_node("benchmark_capture")
    pub=node.create_publisher(Twist,"/cmd_vel",10)
    counts={k:0 for k in TOPICS};spans={};truth=[];joints={};frames={};joint_velocity_samples=0
    state={"now":None,"start":None,"done":False,"ready":None}
    commands=[];last_command=None
    # All treatments use exactly the same predeclared commands in sim time.
    # Includes a true stationary interval for initial tilt and repeated
    # acceleration, braking, reverse and turning; no reference feedback.
    phases=[(2.,0.,0.,"stationary"),(4.,.26,0.,"start"),
        (6.,.26,0.,"cruise"),(8.,0.,0.,"brake"),
        (10.,.23,.9,"turn_left"),(12.,.23,-.9,"turn_right"),
        (14.,0.,1.2,"spin"),(16.,0.,0.,"stop"),
        (18.,-.20,0.,"reverse"),(20.,.25,0.,"reverse_to_forward"),
        (22.,.2,-.8,"turn_brake"),(24.,0.,0.,"final_stop")]
    def on_msg(name,msg):
        if name=="/clock":
            state["now"]=ns(msg.clock)
            stamp=state["now"]
        else:stamp=ns(msg.header.stamp)
        if stamp<=0 or state["done"]:return
        counts[name]+=1
        span=spans.setdefault(name,[stamp,stamp]);span[0]=min(span[0],stamp);span[1]=max(span[1],stamp)
        writer.write(name,serialize_message(msg),stamp)
        if name!="/clock":frames.setdefault(name,set()).add(msg.header.frame_id)
        if name=="/joint_states":
            nonlocal joint_velocity_samples
            if len(msg.velocity)==len(msg.name) and all(math.isfinite(v) for v in msg.velocity):joint_velocity_samples+=1
            for n,pos in zip(msg.name,msg.position):
                if "wheel" in n and math.isfinite(pos):
                    j=joints.setdefault(n,[pos,pos]);j[1]=pos
    def on_truth(msg):
        if state["done"]:return
        for t in msg.transforms:
            if t.child_frame_id.split("::")[-1].split("/")[-1]!="turtlebot3_waffle_pi":continue
            stamp=ns(t.header.stamp)
            if stamp<=0 or (truth and stamp<=truth[-1]["stamp_ns"]):continue
            x=t.transform.translation;q=t.transform.rotation
            truth.append({"stamp_ns":stamp,"xyz":[x.x,x.y,x.z],"quat_xyzw":[q.x,q.y,q.z,q.w]})
    subs=[node.create_subscription(cls,name,lambda m,n=name:on_msg(n,m),qos_profile_sensor_data)
          for name,(cls,_) in TOPICS.items()]
    subs.append(node.create_subscription(TFMessage,"/benchmark/truth",on_truth,qos_profile_sensor_data))
    start_wall=time.monotonic()
    try:
        while time.monotonic()-start_wall<(1800 if a.route_mode else 180):
            rclpy.spin_once(node,timeout_sec=.05)
            if state["now"] is None:continue
            if state["start"] is None:
                if not truth or any(counts[k]<2 for k in TOPICS):continue
                if state["ready"] is None:state["ready"]=state["now"]
                if state["now"]-state["ready"]<a.settle_seconds*1_000_000_000:
                    pub.publish(Twist());continue
                state["start"]=state["now"]
                if a.route_mode:(a.output/"route-ready").touch()
            elapsed=(state["now"]-state["start"])/1e9
            if a.route_mode:
                result=a.output/"route-result.json"
                if result.exists():
                    state["done"]=json.loads(result.read_text())["success"];break
                continue
            cmd=Twist()
            phase=next(((end,v,w,label) for end,v,w,label in phases if elapsed<end),phases[-1])
            _,cmd.linear.x,cmd.angular.z,label=phase
            if last_command!=label:
                commands.append(dict(stamp_ns=state["now"],phase=label,vx=cmd.linear.x,wz=cmd.angular.z))
                last_command=label
            pub.publish(cmd)
            if elapsed>=a.seconds:
                state["done"]=True;break
    finally:
        pub.publish(Twist())
        node.destroy_node();rclpy.shutdown()
        del writer
        (a.output/"commands.json").write_text(json.dumps(commands,indent=2)+"\n")
        (a.output/"truth.jsonl").write_text("".join(json.dumps(t)+"\n" for t in truth))
        distance=math.dist(truth[0]["xyz"],truth[-1]["xyz"]) if len(truth)>1 else 0
        wheel_changed=sum(abs(j[1]-j[0])>.1 for j in joints.values())
        report={"completed":state["done"],"seed":a.seed,"counts":counts,
                "frames":{k:sorted(v) for k,v in frames.items()},"joint_velocity_samples":joint_velocity_samples,
                "motion_start_ns":state["start"],"motion_end_ns":state["now"],
                "settle_seconds":a.settle_seconds,"preflight_ready_ns":state["ready"],
                "sensor_span_s":{k:(v[1]-v[0])/1e9 for k,v in spans.items()},
                "truth_samples":len(truth),"displacement_m":distance,
                "wheel_joints_changed":wheel_changed,"wall_s":time.monotonic()-start_wall}
        traveled=sum(math.dist(a["xyz"][:2],b["xyz"][:2]) for a,b in zip(truth,truth[1:]))
        report["travel_m"]=traveled
        report["route_mode"]=a.route_mode
        report["pass"]=state["done"] and len(truth)>=20 and len(commands)==len(phases) and wheel_changed>=2 and all(v>=5 for v in counts.values())
        import hashlib
        report["file_sha256"]={str(f.relative_to(a.output)):hashlib.file_digest(f.open("rb"),"sha256").hexdigest() for f in sorted(a.output.rglob("*")) if f.is_file() and (f.suffix in (".mcap",".jsonl") or f.name=="metadata.yaml")}
        (a.output/"recording.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)
    if not report["pass"]:raise RuntimeError("actual moving sensor recording incomplete")
    print("PHYSICAL_SLIP_CAPTURE_PASS",flush=True)
if __name__=="__main__":main()
