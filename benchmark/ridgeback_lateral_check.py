"""Short signed lateral maneuver: encoder-only producer, separate truth evaluator.
This is a kinematic sign/excitation gate, not a calibration or estimator claim.
"""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from clearpath_wheel_kinematics import discover, twist, sha
from evaluator import load, validate, interpolate, yaw


def produce(root,out):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    m=json.loads((root/"recording.json").read_text())
    if m.get("pass") is not True or m["robot"]!="ridgeback" or m["route_mode"]:
        raise ValueError("expected passing short Ridgeback capture")
    for name,h in m["file_sha256"].items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=h:raise ValueError("capture hash mismatch")
    topics=[k for k,v in m["selected"].items() if v=="sensor_msgs/msg/JointState"]
    if len(topics)!=1:raise ValueError("joint topic identity")
    topic=topics[0]
    inventory={"generated_description_hashes":{str(p.relative_to(root)):sha(p)
        for p in (root/"setup").rglob("*.yaml") if p.is_file()}}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    if {t.name:t.type for t in reader.get_all_topics_and_types()}.get(topic)!="sensor_msgs/msg/JointState":
        raise ValueError("bag topic identity")
    geometry=None;rows=[];duplicates=0
    while reader.has_next():
        k,data,stamp=reader.read_next()
        if k!=topic:continue
        msg=deserialize_message(data,JointState)
        t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if t!=stamp or t<=0 or msg.header.frame_id!="base_link":raise ValueError("joint frame/time")
        if rows and t<=rows[-1][0]:duplicates+=1;continue
        if len(msg.name)!=len(msg.velocity) or len(set(msg.name))!=len(msg.name):
            raise ValueError("joint rate identity")
        values={n:v for n,v in zip(msg.name,msg.velocity) if "wheel" in n}
        if geometry is None:geometry,used,controller=discover(root,inventory,"ridgeback",sorted(values))
        if set(values)!=set(geometry["joints"]):raise ValueError("joint identity changed")
        rows.append((t,*twist(geometry,values)))
    if len(rows)<20:raise ValueError("too few wheel samples")
    out.mkdir(parents=True,exist_ok=True)
    with (out/"encoder-twist.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(["stamp_ns","vx","vy","wz"]);w.writerows(rows)
    report=dict(geometry=geometry,parameter_sources=used,controller=controller,
                samples=len(rows),duplicates=duplicates,
                motion_start_ns=m["motion_start_ns"],motion_end_ns=m["motion_end_ns"],
                seed=m["seed"],lateral_sign=m["lateral_sign"],
                twist_sha256=sha(out/"encoder-twist.csv"),
                recording_sha256=sha(root/"recording.json"))
    (out/"producer.json").write_text(json.dumps(report,indent=2)+"\n")


def windows(rows,begin,end):
    # Integrate only continuous observed intervals, resetting on gaps.
    rows=[r for r in rows if begin<=r[0]<=end]
    if len(rows)<2:raise ValueError("missing motion support")
    limit=3*statistics.median(b[0]-a[0] for a,b in zip(rows,rows[1:]))
    result=[];start=rows[0][0];x=y=h=0.
    for a,b in zip(rows,rows[1:]):
        dt=(b[0]-a[0])*1e-9
        if dt<=0:raise ValueError("wheel time order")
        if b[0]-a[0]>limit:
            start=b[0];x=y=h=0.;continue
        vx,vy,w=(.5*(a[i]+b[i]) for i in (1,2,3))
        mid=h+.5*w*dt
        x+=(math.cos(mid)*vx-math.sin(mid)*vy)*dt
        y+=(math.sin(mid)*vx+math.cos(mid)*vy)*dt
        h+=w*dt
        if b[0]-start>=1_000_000_000:
            result.append((start,b[0],x,y,h));start=b[0];x=y=h=0.
    return result


def evaluate(root,out):
    p=json.loads((out/"producer.json").read_text())
    if sha(root/"recording.json")!=p["recording_sha256"] or sha(out/"encoder-twist.csv")!=p["twist_sha256"]:
        raise ValueError("producer provenance")
    m=json.loads((root/"recording.json").read_text())
    if sha(root/"truth.jsonl")!=m["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash mismatch")
    truth=load(root/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    with (out/"encoder-twist.csv").open() as f:
        rows=[(int(r["stamp_ns"]),float(r["vx"]),float(r["vy"]),float(r["wz"])) for r in csv.DictReader(f)]
    candidates=windows(rows,p["motion_start_ns"],p["motion_end_ns"])
    matched=[]
    for a,b,x,y,h in candidates:
        A=interpolate(truth,times,a,100_000_000);B=interpolate(truth,times,b,100_000_000)
        if A is None or B is None:continue
        dx=B["xyz"][0]-A["xyz"][0];dy=B["xyz"][1]-A["xyz"][1];angle=yaw(A["quat_xyzw"])
        rx=math.cos(angle)*dx+math.sin(angle)*dy
        ry=-math.sin(angle)*dx+math.cos(angle)*dy
        matched.append(dict(start_ns=a,end_ns=b,encoder_xy=[x,y],truth_xy=[rx,ry]))
    sign=p["lateral_sign"]
    excited=[r for r in matched if sign*r["truth_xy"][1]>.05]
    same=sum(sign*r["encoder_xy"][1]>.05 for r in excited)
    report=dict(seed=p["seed"],lateral_sign=sign,matched_windows=len(matched),candidate_windows=len(candidates),
                excited_windows=len(excited),same_sign_windows=same,windows=matched,
                lateral_rmse_m=math.sqrt(statistics.fmean((r["encoder_xy"][1]-r["truth_xy"][1])**2 for r in matched)) if matched else None,
                sign_gate_pass=len(excited)>=3 and same==len(excited),
                calibrated_covariance=False)
    (out/"lateral-evaluation.json").write_text(json.dumps(report,indent=2)+"\n")
    print("RIDGEBACK_LATERAL",json.dumps(report),flush=True)
    if not report["sign_gate_pass"]:raise ValueError("lateral excitation/sign gate failed")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("stage",choices=("produce","evaluate"))
    p.add_argument("--recording",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    (produce if a.stage=="produce" else evaluate)(a.recording,a.output)
