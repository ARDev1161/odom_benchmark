"""Inject a predeclared lateral wheel measurement bias into archived replay."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
from evaluator import load
from ridgeback_paired_lidar import compare

HEADER = "stamp_ns,source,model,start_ns,vx,vy,wz"

def inject(text, windows):
    if any(a>=b or not math.isfinite(v) for a,b,v in windows) or any(a[1]>b[0] for a,b in zip(windows,windows[1:])):
        raise ValueError("empty, overlapping or unordered fault windows")
    header,*rows=text.splitlines(keepends=True)
    if header.rstrip("\r\n")!=HEADER:
        raise ValueError("unexpected event header")
    counts=[0]*len(windows)
    out=[header]
    for row in rows:
        parts=row.rstrip("\r\n").split(",")
        if parts[1]=="wheel":
            for i,(begin,end,bias) in enumerate(windows):
                if begin<=int(parts[0])<end:
                    if parts[2]!="wheel_planar_twist" or len(parts)!=7:
                        raise ValueError("expected planar wheel event")
                    parts[5]=format(float(parts[5])+bias,'.17g')
                    row=','.join(parts)+row[len(row.rstrip("\r\n")):]
                    counts[i]+=1
                    break
        out.append(row)
    if not all(counts):
        raise ValueError("fault window has no affected samples")
    return ''.join(out),counts

def anchor_clock(meta, recording, truth):
    window=meta.get("evaluation_window_start_ns")
    motion=recording.get("motion_start_ns")
    if window is not None and motion!=window:
        raise ValueError("motion clock mismatch")
    if motion is not None:
        return motion,"capture_motion_start"
    return truth[0]["stamp_ns"],"first_reference_sample"

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("capture","replay_archive","executable","out"):
        p.add_argument(key,type=Path)
    a=p.parse_args()
    truthfile,=a.capture.rglob("truth.jsonl")
    manifest=truthfile.with_name("recording.json")
    rec=json.loads(manifest.read_text())
    events_file,=a.replay_archive.rglob("events.json")
    meta=json.loads(events_file.read_text())
    raw=events_file.with_suffix(".csv")
    digest=lambda q: hashlib.sha256(q.read_bytes()).hexdigest()
    if (digest(raw)!=meta["events_sha256"] or digest(manifest)!=meta["recording_sha256"]
            or digest(truthfile)!=rec["file_sha256"]["truth.jsonl"] or meta["robot"]!="ridgeback"):
        raise ValueError("invalid capture/event provenance")
    truth=load(truthfile)
    first,anchor_kind=anchor_clock(meta,rec,truth)
    ns=1_000_000_000
    windows=[(first+40*ns,first+45*ns,.20),(first+65*ns,first+70*ns,-.20)]
    text,counts=inject(raw.read_text(),windows)
    a.out.mkdir(exist_ok=True,parents=True)
    biased=a.out/"fault.csv";biased.write_text(text)
    print("RIDGEBACK_LATERAL_FAULT_WINDOWS",json.dumps(dict(windows=windows,anchor_ns=first,anchor_kind=anchor_kind,affected_wheel_samples=counts,simulation_physics_changed=False)),flush=True)
    variants={"wheel":"imu,wheel","lidar0":"imu,lidar2d_0_laser,wheel","lidar1":"imu,lidar2d_1_laser,wheel","both":"imu,lidar2d_0_laser,lidar2d_1_laser,wheel"}
    # Clock is an event-stream count, not a measurement source.
    expected=meta["counts"]
    for backend in ("mherb.ekf","mherb.ukf"):
        arms={}
        for model,csvfile in (("nominal",raw),("fault",biased)):
            for key,mask in variants.items():
                stem=backend+"_"+model+"_"+key
                est,summary=[a.out/(stem+ext) for ext in (".jsonl",".summary.json")]
                subprocess.run([str(a.executable.resolve()),str(csvfile),mask,backend,"ungated",str(est),str(summary)],check=True)
                info=json.loads(summary.read_text())
                if info["ticks"]!=expected["clock"] or set(info["sources"])!=set(mask.split(",")) or any(src["attempted"]!=expected[name] for name,src in info["sources"].items()):
                    raise ValueError("sensor or clock sample count changed")
                arms[model+"_"+key]=(load(est),info["initial_stamp_ns"])
        for i,(begin,end,_bias) in enumerate(windows):
            for segment,lo,hi in (("before",begin-5*ns,begin),("fault",begin,end),("after",end,end+5*ns)):
                result=compare(truth,lo,arms,until=hi)
                if result["common"]==0:
                    raise ValueError("empty paired evaluation")
                print("RIDGEBACK_LATERAL_FAULT",backend,i,segment,json.dumps(result,allow_nan=False),flush=True)

if __name__=="__main__":
    main()
