"""Parked clone of X500's pinned Gazebo IMU; diagnostic only, not a prior."""
import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, stdev
import struct
import time
from xml.etree import ElementTree as ET

TOPIC = "/x500_stationary/imu"
NS = 1_000_000_000

def build_world(source):
    model = ET.fromstring(source).find("model[@name='x500_base']")
    if model is None:
        raise ValueError("expected official x500_base")
    sensor = model.find("link[@name='base_link']/sensor[@name='imu_sensor']")
    if sensor is None or sensor.get("type") != "imu" or sensor.findtext("update_rate") != "250":
        raise ValueError("pinned base_link IMU missing or changed rate")
    sensor = deepcopy(sensor)
    topic = sensor.find("topic")
    if topic is None:
        topic = ET.SubElement(sensor, "topic")
    topic.text = TOPIC
    root = ET.fromstring("""<sdf version="1.9"><world name="x500_stationary">
    <gravity>0 0 -9.8</gravity>
    <physics name="imu_only" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <model name="x500_stationary"><static>true</static><link name="base_link"/></model>
    </world></sdf>""")
    root.find(".//link").append(sensor)
    return ET.tostring(root, encoding="unicode", xml_declaration=True) + "\n"

def characterize(rows):
    if len(rows)<10:
        raise ValueError("not enough IMU samples")
    stamps=[r["stamp_ns"] for r in rows]
    gaps=[b-a for a,b in zip(stamps,stamps[1:])]
    if min(gaps)<=0 or max(gaps)>12_000_000:
        raise ValueError("duplicate/reversed stamp or IMU gap")
    if stamps[-1]-stamps[0]<10*NS:
        raise ValueError("less than ten simulated seconds")
    begin=stamps[0]+2*NS
    mean_by_second=[]
    digest=hashlib.sha256()
    data=[]
    for i in range(8):
        block=[r for r in rows if begin+i*NS<=r["stamp_ns"]<begin+(i+1)*NS]
        if not 240<=len(block)<=260:
            raise ValueError(f"unexpected coverage in block {i}: {len(block)}")
        for r in block:
            g,a=r["gyro"],r["accel"]
            if len(g)!=3 or len(a)!=3 or not all(map(math.isfinite,[*g,*a])) or math.hypot(*g)>.08 or abs(math.hypot(*a)-9.8)>.25:
                raise ValueError("stationary screen failed")
            digest.update(struct.pack("!3q", *(round(v*1e12) for v in g)))
            data.append(g)
        mean_by_second.append(list(map(mean,zip(*(r["gyro"] for r in block)))))
    mean_early=list(map(mean,zip(*mean_by_second[:4])))
    mean_late=list(map(mean,zip(*mean_by_second[4:])))
    return dict(samples=len(data), max_gap_ms=max(gaps)/1e6, fingerprint=digest.hexdigest(),
                block_means_rad_s=mean_by_second, sample_sd_rad_s=list(map(stdev,zip(*data))),
                early_mean_rad_s=mean_early, late_mean_rad_s=mean_late,
                held_out_delta_rad_s=[b-a for a,b in zip(mean_early,mean_late)])

def compare(sessions):
    if len(sessions)<2:
        raise ValueError("need repeated fresh processes")
    return dict(sessions=sessions,
                distinct_gyro_traces=len({s["fingerprint"] for s in sessions})==len(sessions),
                max_abs_held_out_delta_rad_s=[max(abs(s["held_out_delta_rad_s"][i]) for s in sessions) for i in range(3)],
                calibrated_prior=False, limitation="Seeded stationary simulator only; no hardware bias stability or flight transfer validated.")

def capture(path):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu
    rclpy.init()
    node=rclpy.create_node("x500_stationary_recorder")
    rows=[]
    def collect(msg):
        t=msg.header.stamp
        g,a=msg.angular_velocity,msg.linear_acceleration
        rows.append(dict(stamp_ns=t.sec*NS+t.nanosec,gyro=[g.x,g.y,g.z],accel=[a.x,a.y,a.z]))
    sub=node.create_subscription(Imu, TOPIC, collect, QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE))
    until=time.monotonic()+60
    try:
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.20)
            if rows and rows[-1]["stamp_ns"]-rows[0]["stamp_ns"]>=10*NS:
                break
    finally:
        path.write_text("".join(json.dumps(row)+"\n" for row in rows))
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()
    print("X500_STATIC_SESSION",json.dumps(characterize(rows),allow_nan=False))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest="mode", required=True)
    p1=sub.add_parser("world")
    p1.add_argument("model",type=Path)
    p1.add_argument("output",type=Path)
    p2=sub.add_parser("capture")
    p2.add_argument("output",type=Path)
    p3=sub.add_parser("compare")
    p3.add_argument("sessions",nargs="+",type=Path)
    a=p.parse_args()
    if a.mode=="world":
        a.output.write_text(build_world(a.model.read_text()))
    elif a.mode=="capture":
        capture(a.output)
    else:
        result=compare([characterize([json.loads(l) for l in f.read_text().splitlines()]) for f in a.sessions])
        print("X500_STATIC_COMPARE",json.dumps(result,allow_nan=False))

if __name__=="__main__":
    main()
