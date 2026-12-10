"""Native Gazebo Go2 physical foot contacts; evaluation evidence only."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path
from statistics import median
import time
from xml.etree import ElementTree as ET

LEGS=("lf","rf","lh","rh")
MAX_AGE_NS=35_000_000

def add_sensors(root):
    model=root.find("model")
    if model is None:
        raise ValueError("converted SDF has no model")
    result={}
    for leg in LEGS:
        foot=f"{leg}_foot_link"
        matches=[(link,c) for link in model.findall("link") for c in link.findall("collision")
                 if c.find("geometry/sphere") is not None
                 and (link.get("name")==foot or foot in c.get("name",""))]
        if len(matches)!=1:
            raise ValueError(f"{leg}: expected one named physical foot sphere, got {[(a.get('name'),b.get('name')) for a,b in matches]}")
        link,collision=matches[0]
        name=collision.attrib["name"]
        node=ET.SubElement(link,"sensor",name=f"m11_contact_{leg}",type="contact")
        ET.SubElement(node,"always_on").text="true"
        ET.SubElement(node,"topic").text=f"/m11_go2_contact/{leg}"
        contact=ET.SubElement(node,"contact")
        ET.SubElement(contact,"collision").text=name
        # Gazebo Harmonic Contact::Load looks up contact/topic, not sensor/topic.
        ET.SubElement(contact,"topic").text=f"/m11_go2_contact/{leg}"
        result[leg]={"link":link.attrib["name"],"collision":name}
    return result

def instrument(directory):
    model=ET.parse(directory/"converted.sdf")
    scene=ET.parse(directory/"headless.sdf")
    world=scene.getroot().find("world[@name='default']")
    if world is None or world.find("model[@name='ground_plane']/link/collision") is None:
        raise ValueError("independent ground collision missing")
    plugin="gz::sim::systems::Contact"
    if world.find(f"plugin[@name='{plugin}']") is not None:
        raise ValueError("world already has Contact system")
    ET.SubElement(world,"plugin",name=plugin,filename="gz-sim-contact-system")
    mapping=add_sensors(model.getroot())
    scene.write(directory/"headless.sdf",encoding="unicode")
    model.write(directory/"go2-contact.sdf",encoding="unicode")
    (directory/"contact_mapping.json").write_text(json.dumps(mapping,indent=2)+"\n")

def align(events,imu,joints):
    imu_times=sorted({r["stamp_ns"] for r in imu})
    joint_times=sorted({r["stamp_ns"] for r in joints})
    def age(times,stamp):
        idx=bisect_right(times,stamp)-1
        if idx>=0 and stamp-times[idx]<=MAX_AGE_NS:
            return stamp-times[idx]
        return None
    return [dict(row,imu_age_ns=age(imu_times,row["stamp_ns"]),
                 joints_age_ns=age(joint_times,row["stamp_ns"])) for row in events]

def record(directory):
    import rclpy
    from ros_gz_interfaces.msg import Contacts
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    mapping=json.loads((directory/"contact_mapping.json").read_text())
    rclpy.init()
    node=rclpy.create_node("m11_go2_contact_recorder")
    counts=Counter()
    latest={}
    try:
        with (directory/"physical_contact.jsonl").open("w",buffering=1) as dst:
            def receive(msg,leg):
                h=msg.header.stamp
                stamp=h.sec*10**9+h.nanosec
                if stamp<=latest.get(leg,0):
                    counts[f"{leg}_nonincreasing"]+=1
                    return
                latest[leg]=stamp
                pairs=[]
                for c in msg.contacts:
                    a,b=c.collision1.name,c.collision2.name
                    if a.split("::")[-1]==mapping[leg]["collision"]:
                        other=b
                    elif b.split("::")[-1]==mapping[leg]["collision"]:
                        other=a
                    else:
                        counts[f"{leg}_unresolved_pair"]+=1
                        continue
                    pairs.append((other,len(c.positions),len(c.wrenches)))
                floor=[p for p in pairs if p[0].split("::")[-3:]==["ground_plane","link","collision"] and p[1]>0]
                row=dict(stamp_ns=stamp,leg=leg,floor_pairs=len(floor),
                         floor_points=sum(p[1] for p in floor),
                         reported_floor_wrenches=sum(p[2] for p in floor),
                         pairs=pairs)
                counts[leg]+=1
                dst.write(json.dumps(row)+"\n")
            qos=QoSProfile(depth=2000,reliability=ReliabilityPolicy.BEST_EFFORT)
            for leg in LEGS:
                node.create_subscription(Contacts,f"/m11_go2_contact/{leg}",
                                         lambda m,k=leg:receive(m,k),qos)
            (directory/"contact-ready").touch()
            end=time.monotonic()+230
            while time.monotonic()<end and not (directory/"contact-stop").exists():
                rclpy.spin_once(node,timeout_sec=.02)
    finally:
        (directory/"contact_transport.json").write_text(json.dumps(dict(counts))+"\n")
        node.destroy_node()
        rclpy.shutdown()

def report(directory):
    def read(name):
        return [json.loads(l) for l in (directory/(name+".jsonl")).open()]
    summary=json.loads((directory/"summary.json").read_text())
    start=summary["capture_start_stamp_ns"]
    candidates=[r for r in read("physical_contact") if start+2e9<=r["stamp_ns"]<start+9e9 and r["floor_pairs"]>0]
    selected=align(candidates,read("imu"),read("joints"))
    result={}
    for leg in LEGS:
        rows=[r for r in selected if r["leg"]==leg]
        aligned=[r for r in rows if r["imu_age_ns"] is not None and r["joints_age_ns"] is not None]
        result[leg]=dict(floor_positive=len(rows),aligned_causal=len(aligned),
                         alignment_fraction=len(aligned)/max(1,len(rows)),
                         imu_age_median_ms=median([r["imu_age_ns"]/1e6 for r in aligned]) if aligned else None,
                         joint_age_median_ms=median([r["joints_age_ns"]/1e6 for r in aligned]) if aligned else None,
                         positive_messages_with_wrenches=sum(r["reported_floor_wrenches"]>0 for r in rows))
    report=dict(legs=result,allowed_age_ms=MAX_AGE_NS/1e6,estimator_input=False,
                observation="positive native floor collision only; silence is unknown, not swing; reported wrench fields are not calibrated load")
    transport=json.loads((directory/"contact_transport.json").read_text())
    report["transport"]=transport
    (directory/"contact_report.json").write_text(json.dumps(report,indent=2)+"\n")
    print("GO2_CONTACT_CAPTURE",json.dumps(report),flush=True)
    if any(v["floor_positive"]<20 or v["alignment_fraction"]<0.90 for v in result.values()):
        raise ValueError("missing independently observed, timestamp-matched contact on one or more feet")

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mode",choices=("instrument","record","report"))
    cli.add_argument("directory",type=Path)
    a=cli.parse_args()
    globals()[a.mode](a.directory)
