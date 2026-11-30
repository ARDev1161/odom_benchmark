"""Export only actual scan messages, with nonfinite/out-of-range beams marked zero."""
import argparse
import math
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

def export(bag,out):
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    geometry=None;count=0;last=0;finite_beams=[]
    with out.open("w") as f:
        while r.has_next():
            topic,data,t=r.read_next()
            if topic!="/scan":continue
            s=deserialize_message(data,LaserScan)
            stamp=s.header.stamp.sec*10**9+s.header.stamp.nanosec
            if stamp!=t or t<=last or s.header.frame_id!="base_scan":raise ValueError("scan stamp/frame")
            g=(len(s.ranges),s.angle_min,s.angle_increment,s.angle_max,s.range_min,s.range_max)
            if geometry is None:geometry=g
            if geometry!=g or not 64<=g[0]<=8192 or not all(math.isfinite(x) for x in g[1:]):raise ValueError("geometry")
            if abs(g[3]-(g[1]+(g[0]-1)*g[2]))>1e-3 or g[2]<=0:raise ValueError("angular lattice")
            if s.time_increment!=0:raise ValueError("rolling scan not supported in pair pilot")
            valid=[x if math.isfinite(x) and s.range_min<=x<=s.range_max else 0. for x in s.ranges]
            finite_beams.append(sum(x>0 for x in valid))
            f.write(" ".join(map(str,(t,*g,*valid)))+"\n")
            last=t;count+=1
    if count<2:raise ValueError("no scans")
    out.with_suffix(".json").write_text(json.dumps({"count":count,"geometry":geometry,"finite_beams":finite_beams},indent=2)+"\n")
    print("ACTUAL_SCAN_EXPORT",count,"min/max finite beams",min(finite_beams),max(finite_beams),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();export(a.bag,a.output)
