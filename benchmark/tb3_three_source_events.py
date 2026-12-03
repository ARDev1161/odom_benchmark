"""Three-source event export from a new actual downward camera capture.

Only wheel, raw gyro and image-derived flow are normalized; no RF2O
dependency and no reference pose access. This adapter is Waffle-specific.
"""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
from tb3_four_source_events import geometry, wheel, verify_capture
from export_clearpath_scans import sha

def normalize(out,g):
    events=[]
    flow={}
    last=0
    for line in (out/"raw.flow.jsonl").read_text().splitlines():
        d=json.loads(line);a,t=int(d["start_ns"]),int(d["stamp_ns"])
        if a<=last or t<=a:raise ValueError("flow pair overlap")
        last=t
        if d["reason"]=="ok":
            if not 25_000_000<=t-a<=150_000_000:raise ValueError("flow interval")
            flow[t]=(a,float(d["vx"]),float(d["vy"]))
    with (out/"raw.csv").open() as f:
        for d in csv.DictReader(f):
            t,k=int(d["stamp_ns"]),d["kind"]
            x,y=float(d["v0"]),float(d["v1"])
            if t<=0 or not all(math.isfinite(v) for v in (x,y)):raise ValueError("invalid normalized sample")
            if k=="wheel":
                v,w=wheel(x,y,g["radius_m"],g["track_m"])
                events.append((t,k,"wheel_twist",0,v,None,w))
            elif k=="imu":events.append((t,k,"gyro_z",0,None,None,x))
            elif k=="clock":events.append((t,k,"clock",0,0.,0.,0.))
            elif k=="flow":
                a,v,w=flow.pop(t)
                if (x,y)!=(v,w):raise ValueError("flow interval/value identity")
                events.append((t,k,"floor_flow_xy",a,x,y,None))
            else:raise ValueError("unknown event")
    if flow:raise ValueError("missing flow observations")
    events.sort(key=lambda row:(row[0],row[1]=="clock",row[1]))
    counts=Counter(row[1] for row in events)
    if set(counts)!={"wheel","imu","flow","clock"} or min(counts.values())<5:
        raise ValueError("missing normalized physical source")
    previous={}
    for row in events:
        t,k=row[:2]
        if t<=previous.get(k,0):raise ValueError("non-increasing source stamp")
        previous[k]=t
    return events,dict(counts)

def run(root,world,route,seed,out):
    from export_flow import run as export_flow
    rec,fixture=verify_capture(root,world,route,seed)
    provenance=root/"capture-provenance.json"
    p=json.loads(provenance.read_text())
    if any(p.get(k)!=v for k,v in dict(robot="turtlebot3",world=world,route=route,seed=seed,profile="downward_camera",recording_report_sha256=sha(root/"recording.json"),profile_file_sha256=fixture,recorded_file_sha256=rec["file_sha256"]).items()):
        raise ValueError("new capture provenance mismatch")
    g=geometry(root/"world.sdf",world)
    out.mkdir(parents=True,exist_ok=True)
    export_flow(root/"sensors",out/"raw.csv")
    events,counts=normalize(out,g)
    sources=dict(wheel=dict(model="wheel_twist",physical_id="/joint_states",geometry=g),
                 imu=dict(model="gyro_z",physical_id="/imu"),
                 flow=dict(model="floor_flow_xy",physical_id="/down_flow/image",virtual_mount_xyz=g["flow_xyz"],virtual_axes="base_aligned",interval_approximation=True))
    with (out/"events.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(("stamp_ns","source","model","start_ns","vx","vy","wz"));w.writerows(events)
    report=dict(robot="turtlebot3",profile="downward_camera",seed=seed,world=world,route=route,sources=sources,counts=counts,
                recording_sha256=sha(root/"recording.json"),events_sha256=sha(out/"events.csv"),fixture_sha256=fixture,
                capture_provenance_sha256=sha(provenance),flow_pairs_sha256=sha(out/"raw.flow.jsonl"),
                geometry=g,covariance_status="uncalibrated pilot",production_admitted=False)
    (out/"events.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("TB3_THREE_SOURCE_EVENTS",json.dumps(report),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):p.add_argument("--"+k,required=True)
    p.add_argument("--seed",type=int,required=True)
    a=p.parse_args();run(a.recording,a.world,a.route,a.seed,a.output)
