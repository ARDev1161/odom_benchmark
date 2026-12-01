"""Immutable Clearpath capture source inventory and raw wheel/IMU export.

No controller odometry, commands, model-pose truth or assumed wheel geometry
enter the producer. Do not claim normalized twist or replay readiness until
actual drivetrain geometry, roller signs and IMU/scan extrinsics are verified.
"""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

KINDS={"sensor_msgs/msg/JointState":"joints","sensor_msgs/msg/Imu":"imu",
       "sensor_msgs/msg/LaserScan":"scan","sensor_msgs/msg/NavSatFix":"gnss"}
def digest(path):
    with path.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def verified_meta(root,robot):
    m=json.loads((root/"recording.json").read_text())
    if not m.get("pass") or m.get("robot")!=robot or not m.get("route_mode"):
        raise ValueError("not a passing long-route capture for robot")
    hashes=m.get("file_sha256",{})
    if not any(k.endswith(".mcap") for k in hashes):raise ValueError("missing bag hash")
    for name,h in hashes.items():
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or digest(p)!=h:raise ValueError("capture hash mismatch")
    expected={"joints":1,"imu":1,"scan":1 if robot=="jackal" else 2,"gnss":1 if robot=="jackal" else 0}
    selected=m["selected"]
    if any(t not in KINDS for t in selected.values()):raise ValueError("nonphysical source")
    for kind,n in expected.items():
        if sum(KINDS[t]==kind for t in selected.values())!=n:raise ValueError("source cardinality: "+kind)
    if any(KINDS[t]=="imu" and not k.endswith("/data_raw") for k,t in selected.items()):
        raise ValueError("not raw IMU")
    return m

def wheel_sample(names,positions,velocities,expected=None):
    if len(set(names))!=len(names) or len(names)!=len(positions) or len(names)!=len(velocities):
        raise ValueError("JointState fields unavailable or ambiguous")
    chosen=tuple(sorted(n for n in names if "wheel" in n.lower()))
    if len(chosen)!=4 or (expected is not None and tuple(expected)!=chosen):
        raise ValueError("four stable physical wheel joint names required")
    z={n:(p,v) for n,p,v in zip(names,positions,velocities) if n in chosen}
    if not all(math.isfinite(x) for v in z.values() for x in v):raise ValueError("nonfinite wheel")
    return chosen,z

class WheelAudit:
    def __init__(self):
        self.names=None;self.prev=None;self.stats={};self.gaps=0;self.ambiguous=0
    def add(self,t,names,positions,velocities):
        names,z=wheel_sample(names,positions,velocities,self.names)
        if self.names is None:
            self.names=names;self.stats={n:dict(intervals=0,position_rad=0.,rate_integral_rad=0.,squared_rate_residual=0.) for n in names}
        if self.prev:
            dt=(t-self.prev[0])*1e-9
            if dt<=0:raise ValueError("wheel sample order")
            if dt>.06:self.gaps+=1
            elif any(max(abs(z[n][1]),abs(self.prev[1][n][1]))*dt>=math.pi for n in names):
                self.ambiguous+=1
            else:
                for n in names:
                    p,v=z[n];p0,v0=self.prev[1][n]
                    delta=math.remainder(p-p0,2*math.pi);expected=.5*(v+v0)*dt
                    a=self.stats[n];a["intervals"]+=1;a["position_rad"]+=delta;a["rate_integral_rad"]+=expected
                    a["squared_rate_residual"]+=((delta-expected)/dt)**2
        self.prev=t,z
        return names,z
    def report(self):
        result={}
        for n,v in self.stats.items():
            r=dict(v);ss=r.pop("squared_rate_residual");k=r["intervals"]
            r["rate_residual_rmse_rad_s"]=math.sqrt(ss/k) if k else None
            r["integral_residual_rad"]=r["rate_integral_rad"]-r["position_rad"]
            result[n]=r
        return dict(wheels=result,gaps_over_60ms=self.gaps,ambiguous_intervals=self.ambiguous,
            limitation="trapezoidal finite-sample rate comparison; not chassis slip measurement")

def timing(stamps,duplicates,invalid,frames):
    dt=[b-a for a,b in zip(stamps,stamps[1:])]
    if len(stamps)<5 or len(frames)!=1:raise ValueError("too few physical samples or changing frame")
    median=statistics.median(dt)
    if median<=0:raise ValueError("time order")
    return dict(samples=len(stamps),first_ns=stamps[0],last_ns=stamps[-1],frame=next(iter(frames)),
                median_period_ns=median,median_rate_hz=1e9/median,max_gap_ns=max(dt),
                gaps_over_3x_median=sum(x>3*median for x in dt),nonincreasing=duplicates,invalid=invalid)

def vector(x):return [x.x,x.y,x.z]
def run(root,robot,out):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState,Imu,LaserScan,NavSatFix
    classes={"joints":JointState,"imu":Imu,"scan":LaserScan,"gnss":NavSatFix}
    meta=verified_meta(root,robot);selected={k:KINDS[v] for k,v in meta["selected"].items()}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    actual={t.name:t.type for t in reader.get_all_topics_and_types()}
    if any(actual.get(k)!=v for k,v in meta["selected"].items()):raise ValueError("bag source identity")
    out.mkdir(parents=True,exist_ok=True)
    info={k:dict(stamps=[],frames=set(),duplicates=0,invalid=0,scan_geometry=None,min_finite_beams=None,max_finite_beams=None) for k in selected}
    wheels=WheelAudit();writer=None
    with (out/"wheel_raw.csv").open("w",newline="") as wf,(out/"imu_raw.jsonl").open("w") as imuf:
        while reader.has_next():
            topic,data,stamp=reader.read_next()
            if topic not in selected:continue
            kind=selected[topic];m=deserialize_message(data,classes[kind]);t=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            if t!=stamp or t<=0:raise ValueError("header/bag timestamp mismatch")
            a=info[topic]
            if a["stamps"] and t<=a["stamps"][-1]:a["duplicates"]+=1;continue
            if kind=="joints":
                names,z=wheels.add(t,m.name,m.position,m.velocity)
                if writer is None:
                    writer=csv.writer(wf,lineterminator="\n")
                    writer.writerow(["stamp_ns"]+[f"{n}:{field}" for n in names for field in ("position_rad","rate_rad_s")])
                writer.writerow([t]+[v for n in names for v in z[n]])
            elif kind=="imu":
                g=vector(m.angular_velocity);f=vector(m.linear_acceleration)
                if m.angular_velocity_covariance[0]==-1 or m.linear_acceleration_covariance[0]==-1 or not all(math.isfinite(x) for x in g+f):
                    a["invalid"]+=1;continue
                imuf.write(json.dumps(dict(stamp_ns=t,frame=m.header.frame_id,gyro=g,accel=f,
                    gyro_covariance=list(m.angular_velocity_covariance),accel_covariance=list(m.linear_acceleration_covariance)),allow_nan=False)+"\n")
            elif kind=="scan":
                geo=[len(m.ranges),m.angle_min,m.angle_max,m.angle_increment,m.range_min,m.range_max,m.time_increment]
                if not geo[0] or not all(math.isfinite(x) for x in geo):raise ValueError("scan geometry")
                if a["scan_geometry"] is None:a["scan_geometry"]=geo
                elif a["scan_geometry"]!=geo:raise ValueError("scan geometry changed")
                finite=sum(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges)
                a["min_finite_beams"]=finite if a["min_finite_beams"] is None else min(a["min_finite_beams"],finite)
                a["max_finite_beams"]=finite if a["max_finite_beams"] is None else max(a["max_finite_beams"],finite)
            elif kind=="gnss" and (m.status.status<0 or not all(math.isfinite(x) for x in (m.latitude,m.longitude,m.altitude))):
                a["invalid"]+=1;continue
            a["stamps"].append(t);a["frames"].add(m.header.frame_id)
    sources={}
    for k,a in info.items():
        r=timing(a["stamps"],a["duplicates"],a["invalid"],a["frames"])
        sources[k]=dict(kind=selected[k],**r)
        if selected[k]=="scan":sources[k].update(geometry=a["scan_geometry"],min_finite_beams=a["min_finite_beams"],max_finite_beams=a["max_finite_beams"])
    artifacts={}
    for p in sorted((root/"setup").rglob("*")):
        if p.is_file() and p.suffix in (".yaml",".urdf",".xacro",".xml"):
            artifacts[str(p.relative_to(root))]=digest(p)
    report=dict(robot=robot,seed=meta["seed"],sources=sources,wheel_consistency=wheels.report(),
        physical_groups=["four-wheel drivetrain","raw IMU"]+[k for k,v in selected.items() if v in ("scan","gnss")],
        wheel_geometry_verified=False,imu_rotation_verified=False,scan_mounts_verified=False,
        normalized_replay_ready=False,generated_description_hashes=artifacts,
        raw_capture_hashes=meta["file_sha256"],
        output_hashes={n:digest(out/n) for n in ("wheel_raw.csv","imu_raw.jsonl")})
    (out/"inventory.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_RAW_INVENTORY",json.dumps({k:v for k,v in report.items() if k not in ("raw_capture_hashes","generated_description_hashes","output_hashes")},allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--recording",type=Path,required=True)
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    p.add_argument("--output",type=Path,required=True);a=p.parse_args();run(a.recording,a.robot,a.output)
