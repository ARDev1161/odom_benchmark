"""Export independent native scan streams from immutable Clearpath route captures.
Temporal subsampling only: no merging scans, interpolation, truth or command input.
Historical scan mounts come from the actual controller static TF snapshot; its
hash is recorded here, not claimed to have been bound at acquisition.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from fixed_sensor_geometry import planar_mount

SCAN_TYPE="sensor_msgs/msg/LaserScan"


def sha(path):
    with path.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()


def load_mounts(root,robot):
    p=root/"controller-mounts.json"
    if (root/"static-mounts.jsonl").exists():
        p=root/"static-mounts.jsonl"
        rows=[json.loads(line) for line in p.read_text().splitlines()]
        rows=[row for row in rows if row["kind"]=="scan"]
        if any(row["robot"]!=robot or row["base"]!="base_link" for row in rows):raise ValueError("fresh static frame identity")
        rec=json.loads((root/"recording.json").read_text())
        if rec["file_sha256"].get(p.name)!=sha(p):raise ValueError("fresh mount hash mismatch")
    else:
        rows=json.loads(p.read_text())
    expected={"lidar2d_0_laser"} if robot=="jackal" else {"lidar2d_0_laser","lidar2d_1_laser"}
    mounts={}
    for row in rows:
        f=row["frame"]
        if f in mounts or f not in expected:raise ValueError("unexpected static mount")
        xyz=row["xyz"];q=row["quat_xyzw"]
        if len(xyz)!=3 or not all(math.isfinite(x) for x in xyz):raise ValueError("mount translation")
        mounts[f]=dict(xyz=xyz,quat_xyzw=q,planar_mount=planar_mount(xyz,q))
    if set(mounts)!=expected:raise ValueError("missing lidar mount")
    return mounts,sha(p),p.name


def geometry(s):
    g=(len(s.ranges),s.angle_min,s.angle_increment,s.angle_max,s.range_min,s.range_max)
    if not 64<=g[0]<=8192 or not all(math.isfinite(x) for x in g[1:]):raise ValueError("scan geometry")
    if g[2]<=0 or abs(g[3]-(g[1]+(g[0]-1)*g[2]))>1e-3 or not 0<=g[4]<g[5]:
        raise ValueError("scan lattice or limits")
    if s.time_increment!=0:raise ValueError("rolling scan unsupported")
    return g


class Decimator:
    def __init__(self,min_period_ns):
        if min_period_ns != 0 and not 50_000_000<=min_period_ns<=150_000_000:raise ValueError("RF2O pair cadence")
        self.period=min_period_ns;self.last_raw=0;self.last_kept=0
        self.raw=0;self.kept=0;self.duplicates=0;self.max_raw_gap_ns=0
    def add(self,t):
        if t<=0:raise ValueError("invalid acquisition time")
        if t<=self.last_raw:self.duplicates+=1;return False
        if self.last_raw:self.max_raw_gap_ns=max(self.max_raw_gap_ns,t-self.last_raw)
        self.last_raw=t;self.raw+=1
        if self.last_kept and t-self.last_kept<self.period:return False
        self.last_kept=t;self.kept+=1;return True


def run(root,robot,out,min_period_ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    rec=json.loads((root/"recording.json").read_text())
    if rec.get("robot")!=robot or rec.get("pass") is not True or (rec.get("route_mode") is not True and not (root/"static-mounts.jsonl").is_file()):
        raise ValueError("capture identity")
    hashes=rec["file_sha256"]
    if not any(k.endswith(".mcap") for k in hashes):raise ValueError("missing bag")
    for name,h in hashes.items():
        if name=="truth.jsonl":continue
        p=(root/name).resolve()
        if not p.is_relative_to(root.resolve()) or sha(p)!=h:raise ValueError("capture hash mismatch")
    mounts,mount_hash,mount_file=load_mounts(root,robot)
    ns="j100_0000" if robot=="jackal" else "r100_0000"
    topics={f"/{ns}/sensors/{f.removesuffix('_laser')}/scan":f for f in mounts}
    if {k for k,v in rec["selected"].items() if v==SCAN_TYPE}!=set(topics):
        raise ValueError("physical lidar topic identity")
    rd=rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(root/"sensors"),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    actual={t.name:t.type for t in rd.get_all_topics_and_types()}
    if any(actual.get(k)!=SCAN_TYPE for k in topics):raise ValueError("bag lidar identity")
    out.mkdir(parents=True,exist_ok=True)
    from contextlib import ExitStack
    states={f:Decimator(min_period_ns) for f in mounts};geos={};finite={}
    with ExitStack() as stack:
        writers={f:stack.enter_context((out/(f+".txt")).open("w")) for f in mounts}
        while rd.has_next():
            topic,data,stamp=rd.read_next()
            if topic not in topics:continue
            f=topics[topic];s=deserialize_message(data,LaserScan)
            t=s.header.stamp.sec*10**9+s.header.stamp.nanosec
            if t!=stamp or s.header.frame_id!=f:raise ValueError("scan timestamp/frame mismatch")
            g=geometry(s)
            if geos.setdefault(f,g)!=g:raise ValueError("scan geometry changed")
            if not states[f].add(t):continue
            valid=[x if math.isfinite(x) and g[4]<=x<=g[5] else 0. for x in s.ranges]
            n=sum(x>0 for x in valid)
            old=finite.get(f,(n,n));finite[f]=(min(old[0],n),max(old[1],n))
            writers[f].write(" ".join(map(str,(t,*g,*valid)))+"\n")
    sources={}
    for topic,f in topics.items():
        st=states[f]
        if st.kept<2:raise ValueError("too few scans")
        file=f+".txt"
        sources[f]=dict(topic=topic,physical_id=topic,frame=f,mount=mounts[f],
            geometry=geos[f],min_period_ns=min_period_ns,raw_count=st.raw,kept_count=st.kept,
            duplicates=st.duplicates,max_raw_gap_ns=st.max_raw_gap_ns,finite_beams=finite[f],
            file=file,sha256=sha(out/file))
    report=dict(robot=robot,seed=rec["seed"],mount_snapshot_sha256=mount_hash,
                recording_sha256=sha(root/"recording.json"),sensor_bag_hashes={k:v for k,v in hashes.items() if k.endswith(".mcap")},
                mount_provenance=("capture-bound static TF" if mount_file=="static-mounts.jsonl" else "historical actual controller static TF; hash observed at export"),
                sources=sources,calibration_status="not_assessed")
    (out/"scan-sources.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_RF2O_SOURCES",json.dumps(report),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--recording",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    p.add_argument("--min-period-ms",type=int,default=100)
    a=p.parse_args();run(a.recording,a.robot,a.output,a.min_period_ms*1_000_000)
