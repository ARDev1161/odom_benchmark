"""Check actual JointState position increments against integrated raw velocity.
Independent diagnostic, no truth or command used to modify recorded rates.
"""
import argparse
import json
import math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from export_inputs import ns

def main():
    p=argparse.ArgumentParser();p.add_argument("--bag",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(a.bag),storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
    prev=None;res={k:[] for k in ("wheel_left_joint","wheel_right_joint")};travel={k:[0.,0.] for k in res}
    gaps=0;count=0
    while reader.has_next():
        topic,data,stamp=reader.read_next()
        if topic!="/joint_states":continue
        msg=deserialize_message(data,JointState);t=ns(msg.header.stamp)
        if t!=stamp or len(msg.name)!=len(msg.position) or len(msg.name)!=len(msg.velocity):raise ValueError("joint fields")
        if len(set(msg.name))!=len(msg.name):raise ValueError("duplicate joint")
        pos=dict(zip(msg.name,msg.position));vel=dict(zip(msg.name,msg.velocity))
        current={k:(pos[k],vel[k]) for k in res}
        if not all(math.isfinite(v) for pair in current.values() for v in pair):raise ValueError("nonfinite joint")
        if prev:
            dt=(t-prev[0])*1e-9
            if dt<=0:raise ValueError("joint order")
            if dt>.06:gaps+=1
            else:
                for k in res:
                    old,rate=prev[1][k];new,next_rate=current[k]
                    # Wrapped joint positions are legitimate; rates bound the
                    # interval well below pi at this recording cadence.
                    raw=new-old
                    delta=math.atan2(math.sin(raw),math.cos(raw))
                    expected=.5*(rate+next_rate)*dt
                    if abs(expected)>=math.pi:raise ValueError("ambiguous increment")
                    res[k].append((delta-expected)/dt)
                    travel[k][0]+=delta;travel[k][1]+=expected
        prev=t,current;count+=1
    if min(map(len,res.values()))<20:raise ValueError("insufficient joint samples")
    result=dict(samples=count,gaps=gaps,wheels={k:dict(intervals=len(v),rate_error_rmse_rad_s=math.sqrt(sum(x*x for x in v)/len(v)),
        position_integral_rad=travel[k][0],velocity_integral_rad=travel[k][1],signed_error_rad=travel[k][1]-travel[k][0]) for k,v in res.items()})
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("JOINT_POSITION_VELOCITY_AUDIT",json.dumps(result),flush=True)
if __name__=="__main__":main()
