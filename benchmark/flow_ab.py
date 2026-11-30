"""Compare two optical-flow producers on identical immutable camera pairs."""
import argparse
import json
import math
import time
from pathlib import Path
from collections import Counter
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from export_flow import gray,ns
from flow_world import WIDTH,HFOV,FLOOR_DISTANCE
from optical_flow import estimate as baseline
from optical_flow_candidate import estimate as candidate
from evaluate_flow import velocity
from evaluator import load

def compare(bag,truth,out):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    prev=None;last=0;rows={"baseline":[],"candidate":[]};lat={k:[] for k in rows}
    cv2.setNumThreads(2)
    focal=WIDTH/(2*math.tan(HFOV/2))
    while reader.has_next():
        topic,data,stamp=reader.read_next()
        if topic!="/down_flow/image":continue
        msg=deserialize_message(data,Image);t=ns(msg.header.stamp)
        if t!=stamp or t<=last:raise ValueError("timestamp")
        last=t;frame=gray(msg)
        if prev is None:prev=t,frame;continue
        t0,a=prev;prev=None
        for key,fn in (("baseline",baseline),("candidate",candidate)):
            tic=time.perf_counter_ns()
            v,reason=fn(a,frame,(t-t0)/1e9,FLOOR_DISTANCE,focal)
            lat[key].append((time.perf_counter_ns()-tic)/1e6)
            row=dict(start_ns=t0,stamp_ns=t,reason=reason)
            if v is not None:row.update(v)
            rows[key].append(row)
    if len(rows["baseline"])<20:raise ValueError("too few pairs")
    out.mkdir(parents=True,exist_ok=True)
    result={}
    for key,data in rows.items():
        (out/(key+".jsonl")).write_text("".join(json.dumps(r)+"\n" for r in data))
        m=velocity(truth,data)
        m["accepted_fraction"]=sum(r["reason"]=="ok" for r in data)/len(data)
        m["latency_ms_quantiles"]={str(q):float(np.quantile(lat[key],q)) for q in (.5,.95,.99)}
        result[key]=m
    common=[i for i,(a,b) in enumerate(zip(*rows.values())) if a["reason"]==b["reason"]=="ok"]
    new=[i for i,(a,b) in enumerate(zip(*rows.values())) if a["reason"]!="ok" and b["reason"]=="ok"]
    lost=[i for i,(a,b) in enumerate(zip(*rows.values())) if a["reason"]=="ok" and b["reason"]!="ok"]
    result["common_pairs"]=len(common);result["new_only_pairs"]=len(new);result["lost_pairs"]=len(lost)
    result["common_metrics"]={key:velocity(truth,[data[i] for i in common]) for key,data in rows.items()} if len(common)>=10 else None
    result["new_only_metrics"]=velocity(truth,[rows["candidate"][i] for i in new]) if len(new)>=10 else None
    result["admitted_to_fusion"]=False
    result["limitations"]=["same seed exploratory comparison","no covariance calibration","no tuning on holdout yet"]
    (out/"comparison.json").write_text(json.dumps(result,indent=2)+"\n")
    print("FLOW_AB",json.dumps(result),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    compare(a.bag,load(a.truth),a.output)
