"""Four physical local sources from one actual textured Waffle capture.

Historical fixture hashes are observed/checked against the original artifact
sidecar, not claimed capture-bound. No truth read. Native lidar SE2 increments
are conjugated to base and represented as interval average endpoint twist.
Flow is the independently estimated camera-origin XY velocity in base-aligned
virtual axes, NOT camera yaw fused as another sensor. The core models its arm.
"""
import argparse
import csv
import json
import math
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from export_clearpath_scans import sha
from clearpath_rf2o_pairs import convert
from clearpath_replay_events import load_pairs
from turtlebot3 import assert_imu_origin


def pose(node):
    p=node.find("pose")
    if p is None:return [0.]*6
    if p.attrib:raise ValueError("unsupported SDF pose convention")
    v=list(map(float,p.text.split()))
    if len(v)!=6 or not all(math.isfinite(x) for x in v):raise ValueError("pose")
    return v


def geometry(path,world):
    from flow_world import MOUNT_X,MOUNT_Z,WIDTH,HEIGHT,HFOV
    w=ET.parse(path).getroot().find("world")
    if w is None or w.get("name")!=world:raise ValueError("world identity")
    model=w.find("model[@name='turtlebot3_waffle_pi']")
    if model is None:raise ValueError("robot identity")
    assert_imu_origin(model)
    scan_link=model.find("link[@name='base_scan']")
    if scan_link is None or pose(scan_link)!=[0.]*6:raise ValueError("scan link pose")
    scan=scan_link.find("sensor[@name='hls_lfcd_lds']")
    if scan is None or scan.get("type")!="gpu_lidar" or scan.findtext("gz_frame_id")!="base_scan":
        raise ValueError("scan physical identity")
    sx,sy,sz,roll,pitch,yaw=pose(scan)
    if roll!=0 or pitch!=0:raise ValueError("nonplanar scan mount")
    cam=model.find("link[@name='base_link']/sensor[@name='down_flow']")
    if cam is None or cam.get("type")!="camera" or cam.findtext("topic")!="down_flow/image" or cam.findtext("gz_frame_id")!="down_flow":
        raise ValueError("camera identity")
    cp=pose(cam)
    # The existing flow producer has this explicit calibration/axis contract.
    if math.dist(cp,[MOUNT_X,0.,MOUNT_Z,0.,math.pi/2,0.])>1e-8:
        raise ValueError("flow producer calibration incompatible with camera pose")
    if (int(cam.findtext("camera/image/width")),int(cam.findtext("camera/image/height"))) != (WIDTH,HEIGHT) or abs(float(cam.findtext("camera/horizontal_fov"))-HFOV)>1e-8:
        raise ValueError("flow intrinsics")
    drives=[p for p in model.findall("plugin") if p.find("wheel_separation") is not None and p.find("wheel_radius") is not None]
    if len(drives)!=1:raise ValueError("drive geometry")
    d=drives[0]
    if d.findtext("left_joint")!="wheel_left_joint" or d.findtext("right_joint")!="wheel_right_joint":raise ValueError("wheel identity")
    radius,track=float(d.findtext("wheel_radius")),float(d.findtext("wheel_separation"))
    if not all(math.isfinite(x) and x>0 for x in (radius,track)):raise ValueError("drive parameter")
    return dict(radius_m=radius,track_m=track,scan_xyz=[sx,sy,sz],scan_planar=[sx,sy,yaw],flow_xyz=cp[:3])


def wheel(left,right,radius,track):
    return radius*(left+right)/2,radius*(right-left)/track


def verify_capture(root,world,route,seed):
    rec=json.loads((root/"recording.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if rec.get("pass") is not True or rec.get("completed") is not True or rec.get("route_mode") is not True or rec.get("seed")!=seed or rr.get("success") is not True or rr.get("world")!=world or rr.get("route")!=route:
        raise ValueError("route capture identity")
    required={"/joint_states","/imu","/scan","/down_flow/image","/clock"}
    if any(rec["counts"].get(k,0)<5 for k in required):raise ValueError("physical source missing")
    h=rec["file_sha256"]
    if not any(k.endswith(".mcap") for k in h) or "sensors/metadata.yaml" not in h:raise ValueError("bag inventory")
    actual={str(p.relative_to(root)) for p in (root/"sensors").rglob("*") if p.is_file() and (p.suffix==".mcap" or p.name=="metadata.yaml")}
    if actual!={k for k in h if k.startswith("sensors/") and (k.endswith(".mcap") or k.endswith("/metadata.yaml"))}:raise ValueError("untracked bag")
    for name,digest in h.items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=digest:raise ValueError("capture hash mismatch")
    fixture={}
    for line in (root/"texture-world.sha256").read_text().splitlines():
        digest,name=line.split(maxsplit=1);name=Path(name).name
        if name not in ("world.sdf","floor_texture.png") or name in fixture or sha(root/name)!=digest:raise ValueError("fixture sidecar mismatch")
        fixture[name]=digest
    if set(fixture)!={"world.sdf","floor_texture.png"}:raise ValueError("fixture inventory")
    return rec,fixture


def run(root,world,route,seed,rf2o,out):
    import subprocess
    from export_flow import run as export_flow
    from export_scans import export as export_scans
    rec,fixture=verify_capture(root,world,route,seed)
    g=geometry(root/"world.sdf",world)
    out.mkdir(parents=True,exist_ok=True)
    # Recompute from the same raw bag, not the older derived flow CSV.
    export_flow(root/"sensors",out/"raw.csv")
    export_scans(root/"sensors",out/"scans.txt")
    sensor=out/"sensor-pairs.csv";base=out/"base-pairs.csv"
    with (out/"rf2o.log").open("w") as log:
        subprocess.run([str(rf2o.resolve()),str(out/"scans.txt"),str(sensor)],stdout=log,stderr=subprocess.STDOUT,check=True)
    with sensor.open() as src,base.open("w",newline="") as dst:
        w=csv.writer(dst,lineterminator="\n")
        w.writerow(("start_ns","end_ns","status","dx","dy","dyaw"))
        w.writerows(convert(csv.DictReader(src),g["scan_planar"]))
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
    statuses=load_pairs(base,"lidar_base_scan",events)
    scans=json.loads((out/"scans.json").read_text())
    if sum(statuses.values())!=scans["count"]//2:raise ValueError("RF2O pair count")
    sources=dict(wheel=dict(model="wheel_twist",physical_id="/joint_states",geometry=g),
                 imu=dict(model="gyro_z",physical_id="/imu"),
                 flow=dict(model="floor_flow_xy",physical_id="/down_flow/image",virtual_mount_xyz=g["flow_xyz"],virtual_axes="base_aligned",interval_approximation=True),
                 lidar_base_scan=dict(model="lidar_twist_se2",physical_id="/scan",geometry=g,interval_approximation=True))
    events.sort(key=lambda row:(row[0],row[1]=="clock",row[1]))
    counts=Counter(row[1] for row in events)
    if any(counts[k]<5 for k in (*sources,"clock")):raise ValueError("missing normalized source")
    with (out/"events.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(("stamp_ns","source","model","start_ns","vx","vy","wz"));w.writerows(events)
    report=dict(robot="turtlebot3",profile="downward_camera",seed=seed,world=world,route=route,sources=sources,counts=dict(counts),
                recording_sha256=sha(root/"recording.json"),events_sha256=sha(out/"events.csv"),fixture_sha256=fixture,
                sensor_pairs_sha256=sha(sensor),base_pairs_sha256=sha(base),flow_pairs_sha256=sha(out/"raw.flow.jsonl"),
                lidar_pair_status=statuses,geometry=g,fixture_provenance="historical artifact sidecar; not capture-bound",
                covariance_status="uncalibrated pilot",production_admitted=False)
    (out/"events.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("TB3_FOUR_SOURCE_EVENTS",json.dumps(report),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","output","rf2o"):p.add_argument("--"+k,type=Path,required=True)
    p.add_argument("--world",required=True);p.add_argument("--route",required=True);p.add_argument("--seed",type=int,required=True)
    a=p.parse_args();run(a.recording,a.world,a.route,a.seed,a.rf2o,a.output)
