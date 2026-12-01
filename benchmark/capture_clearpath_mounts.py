"""Capture actual fixed transforms before motion from the simulator namespace.
Only /tf_static is subscribed; no dynamic pose, command or ground truth.
"""
import argparse
import json
import time
from pathlib import Path
from fixed_sensor_geometry import FixedTree,planar_mount


def required(robot):
    frames={"imu_0_link":"imu","lidar2d_0_laser":"scan"}
    if robot=="jackal":
        frames["gps_0_link"]="gnss"
    else:
        frames["lidar2d_1_laser"]="scan"
    return frames


def main():
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from tf2_msgs.msg import TFMessage
    p=argparse.ArgumentParser()
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    ns="j100_0000" if a.robot=="jackal" else "r100_0000"
    topic="/"+ns+"/tf_static"
    frames=required(a.robot)
    tree=FixedTree()
    rclpy.init()
    node=rclpy.create_node("m11_fixed_mount_capture")
    def receive(msg):
        for t in msg.transforms:
            v=t.transform.translation;q=t.transform.rotation
            tree.add(t.header.frame_id,t.child_frame_id,(v.x,v.y,v.z),(q.x,q.y,q.z,q.w))
    qos=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
    sub=node.create_subscription(TFMessage,topic,receive,qos)
    try:
        deadline=time.monotonic()+40
        result=None
        complete_at=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            try:
                result={f:tree.resolve("base_link",f) for f in frames}
            except KeyError:
                continue
            if complete_at is None:complete_at=time.monotonic()
            if time.monotonic()-complete_at>=1.:break
        if result is None:raise RuntimeError("missing fixed sensor chain")
        rows=[]
        for f,(xyz,q) in result.items():
            row=dict(base="base_link",frame=f,kind=frames[f],xyz=xyz,quat_xyzw=q,
                     source_topic=topic,robot=a.robot)
            if frames[f]=="scan":row["planar_mount"]=planar_mount(xyz,q)
            rows.append(row)
        a.output.write_text("".join(json.dumps(x,allow_nan=False)+"\n" for x in rows))
        print("CLEARPATH_STATIC_MOUNTS",json.dumps(rows),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=="__main__":main()
