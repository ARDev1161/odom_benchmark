"""Read real camera pairs from MCAP and append accepted metric flow events."""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from export_inputs import extract,ns
from flow_world import WIDTH,HEIGHT,HFOV,FLOOR_DISTANCE
import time
from optical_flow import estimate

def gray(msg):
    if (msg.width,msg.height)!=(WIDTH,HEIGHT):raise ValueError("camera shape")
    if msg.encoding not in ("rgb8","bgr8","mono8"):raise ValueError(msg.encoding)
    channels=1 if msg.encoding=="mono8" else 3
    a=np.frombuffer(msg.data,np.uint8).reshape(HEIGHT,msg.step)[:,:WIDTH*channels]
    if channels==1:return a.copy()
    return cv2.cvtColor(a.reshape(HEIGHT,WIDTH,3),cv2.COLOR_RGB2GRAY if msg.encoding=="rgb8" else cv2.COLOR_BGR2GRAY)

def run(bag,out,*,corner_retry=False,geometry=False):
    raw=out.with_name("raw_without_flow.csv")
    extract(bag,raw)
    with raw.open() as f:rows=[(int(t),k,float(a),float(b)) for t,k,a,b in list(csv.reader(f))[1:]]
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    prev=None;last=0;counts=Counter();diagnostics=[];durations=[]
    cv2.setNumThreads(2)
    focal=WIDTH/(2*math.tan(HFOV/2))
    while reader.has_next():
        topic,data,stamp=reader.read_next()
        if topic!="/down_flow/image":continue
        msg=deserialize_message(data,Image);t=ns(msg.header.stamp)
        if t!=stamp or t<=last:raise ValueError("flow stamp order")
        last=t;counts["frames"]+=1
        frame=gray(msg)
        if prev is None:prev=(t,frame);continue
        t0,a=prev;prev=None
        start=time.perf_counter_ns()
        val,reason=estimate(a,frame,(t-t0)/1e9,FLOOR_DISTANCE,focal,corner_retry=corner_retry,geometry=geometry)
        durations.append((time.perf_counter_ns()-start)/1e6)
        counts[reason]+=1
        row=dict(start_ns=t0,stamp_ns=t,reason=reason)
        if val is not None:
            row.update(val)
            # Interval average, treated as instantaneous at arrival for the
            # pilot only. No lookahead; no shared image endpoints.
            rows.append((t,"flow",val["vx"],val["vy"]))
        diagnostics.append(row)
    rows.sort(key=lambda row:(row[0],{"wheel":0,"imu":1,"flow":2,"clock":3}[row[1]]))
    with out.open("w") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(("stamp_ns","kind","v0","v1"));w.writerows(rows)
    out.with_suffix(".flow.jsonl").write_text("".join(json.dumps(d)+"\n" for d in diagnostics))
    summary=dict(counts=counts,corner_retry_enabled=corner_retry,height_m=FLOOR_DISTANCE,focal_px=focal,variance_m2_s2=.0025,
                 covariance="provisional, not calibrated",time_model="disjoint interval mean at end stamp",
                 accepted_fraction=counts["ok"]/max(1,sum(v for k,v in counts.items() if k!="frames")),
                 processing_ms_p50=float(np.quantile(durations,.5)) if durations else None,
                 processing_ms_p95=float(np.quantile(durations,.95)) if durations else None)
    out.with_suffix(".flow.json").write_text(json.dumps(summary,indent=2)+"\n")
    print("FLOW_EXPORT",json.dumps(summary),flush=True)
    if counts["frames"]<20 or counts["ok"]<10:raise RuntimeError("insufficient actual flow observations")
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    p.add_argument("--corner-retry",action="store_true",help="experiment: retry corner support with unchanged geometry gates")
    p.add_argument("--inlier-geometry",action="store_true",help="append fit design metrics only to the flow JSONL")
    a=p.parse_args();run(a.bag,a.output,corner_retry=a.corner_retry,geometry=a.inlier_geometry)
