"""Sensor-only scan support audit for independent RF2O pairs.
No pose truth, no invented returns, no claim that support guarantees accuracy.
Used for any exported native scan lattice; sparse and empty scans remain
distinct from algorithmic registration failures.
"""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET

def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def scans(path):
    previous=0;geometry=None
    with path.open() as f:
        for line in f:
            v=line.split()
            t,n=int(v[0]),int(v[1]);g=(n,*map(float,v[2:7]))
            if t<=previous or len(v)!=n+7 or not 64<=n<=8192 or not all(math.isfinite(x) for x in g[1:]) or g[2]<=0 or not 0<=g[4]<g[5]:
                raise ValueError("scan lattice")
            if geometry is None:geometry=g
            if geometry!=g or abs(g[1]+(n-1)*g[2]-g[3])>1e-3:raise ValueError("changed scan geometry")
            values=list(map(float,v[7:]))
            if any(not math.isfinite(x) or (x!=0 and not g[4]<=x<=g[5]) for x in values):raise ValueError("invalid beam export")
            previous=t
            yield t,g,[x>0 for x in values]

def support(a,b):
    if len(a)!=len(b):raise ValueError("lattice mismatch")
    na,nb=sum(a),sum(b)
    common=[x and y for x,y in zip(a,b)]
    triples=sum(common[i-1] and common[i] and common[i+1] for i in range(1,len(common)-1))
    # Fixed angular sectors of the measured lattice. This is a coverage
    # descriptor, not an observability rank test or new rejection rule.
    sectors=len({i*12//len(common) for i,x in enumerate(common) if x})
    return dict(first_returns=na,second_returns=nb,common_returns=sum(common),
                common_adjacent_triples=triples,common_sectors=sectors,
                empty_scan=not na or not nb,
                fewer_than_four_returns=min(na,nb)<4)

def audit(stream,pairs,start,end):
    stream=iter(stream);counts=Counter();groups={};last_ok=None;max_gap=0
    first=None;last=None
    window=Counter()
    for row in pairs:
        ta,ga,a=next(stream);tb,gb,b=next(stream)
        if (ta,tb)!=(int(row["start_ns"]),int(row["end_ns"])) or ga!=gb:raise ValueError("pair endpoints")
        status=row["status"]
        if status not in ("ok","rejected","gap","nonfinite"):raise ValueError("pair status")
        first=ta if first is None else first;last=tb
        x=support(a,b)
        counts[status]+=1
        g=groups.setdefault(status,dict(count=0,empty=0,fewer_than_four=0,zero_common_triples=0,
                                        min_returns=[],common_returns=[],common_adjacent_triples=[],common_sectors=[]))
        g["count"]+=1;g["empty"]+=x["empty_scan"];g["fewer_than_four"]+=x["fewer_than_four_returns"]
        g["zero_common_triples"]+=x["common_adjacent_triples"]==0
        g["min_returns"].append(min(x["first_returns"],x["second_returns"]))
        for k in ("common_returns","common_adjacent_triples","common_sectors"):g[k].append(x[k])
        if start<=tb<end:window[status]+=1;window["empty_scan"]+=x["empty_scan"]
        if status=="ok":
            max_gap=max(max_gap,tb-(last_ok if last_ok is not None else first));last_ok=tb
    if first is None:raise ValueError("empty pairs")
    # A final unmatched scan is allowed by the nonoverlapping pair producer.
    tail=list(stream)
    if len(tail)>1:raise ValueError("unconsumed scans")
    max_gap=max(max_gap,last-(last_ok if last_ok is not None else first))
    for g in groups.values():
        for k in ("min_returns","common_returns","common_adjacent_triples","common_sectors"):
            v=sorted(g[k]);g[k]=dict(min=v[0],median=v[len(v)//2],max=v[-1])
    return dict(counts=dict(counts),groups=groups,window=dict(window),max_accepted_endpoint_gap_s=max_gap/1e9,
                unpaired_tail_scans=len(tail))

def run(root,events,out,world,route):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if rec["pass"] is not True or rr["success"] is not True or rr["world"]!=world or rr["route"]!=route or m["robot"]!="turtlebot3" or m["seed"]!=rec["seed"]:
        raise ValueError("recording identity")
    if sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"sensor-pairs.csv")!=m["sensor_pairs_sha256"] or sha(events/"events.csv")!=m["events_sha256"]:
        raise ValueError("event/pair lineage")
    if sha(root/"world.sdf")!=m["fixture_sha256"]["world.sdf"]:raise ValueError("fixture hash")
    sdf=ET.parse(root/"world.sdf").getroot()
    sensor=sdf.find("world/model[@name='turtlebot3_waffle_pi']/link[@name='base_scan']/sensor[@name='hls_lfcd_lds']")
    if sensor is None:raise ValueError("lidar geometry")
    range_node=sensor.find("lidar/range")
    if range_node is None:range_node=sensor.find("ray/range")
    if range_node is None:raise ValueError("range geometry")
    configured=[float(range_node.findtext(k)) for k in ("min","max")]
    source=events/"scans.txt"
    first=next(scans(source));geometry=first[1]
    if any(abs(a-b)>1e-5 for a,b in zip(configured,geometry[4:6])):raise ValueError("scan range differs from SDF")
    report=json.loads((events/"scans.json").read_text())
    if tuple(report["geometry"])!=geometry:raise ValueError("scan geometry report")
    start=rec["motion_start_ns"]+30_000_000_000;end=start+10_000_000_000
    with (events/"sensor-pairs.csv").open() as f:
        result=audit(scans(source),csv.DictReader(f),start,end)
    if result["counts"]!=m["lidar_pair_status"] or 2*sum(result["counts"].values())+result["unpaired_tail_scans"]!=report["count"]:
        raise ValueError("scan/pair count mismatch")
    result.update(robot="turtlebot3",world=world,route=route,seed=rec["seed"],geometry=geometry,
                  configured_range_m=configured,scans_sha256=sha(source),sensor_pairs_sha256=m["sensor_pairs_sha256"],
                  scan_provenance="observed derived scan artifact; pair hash and endpoints verified, raw bag not re-exported",
                  scope="diagnostic_no_estimator_input")
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+"\n")
    print("RF2O_SCAN_SUPPORT",json.dumps(result),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for k in ("recording","events","output"):p.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):p.add_argument("--"+k,required=True)
    a=p.parse_args();run(a.recording,a.events,a.output,a.world,a.route)
