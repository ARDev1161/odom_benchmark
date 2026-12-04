"""Recompute attitude only from raw recorded IMU CSV; preserve every raw sample.

A/B uses identical gyro/acceleration and fixed optical anchors; do not use
truth, wheel speed, command labels, or a known simulator pose to initialize.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from ahrs_probe import run,step

def reprocess(rows,settled):
    raw=[dict(stamp_ns=int(r["stamp_ns"]),accel=[float(r[k]) for k in ("fx","fy","fz")],
              gyro=[float(r[k]) for k in ("wx","wy","wz")]) for r in rows]
    coast=None;prev=None;epoch=None;out=[];init=[]
    for src,row,att in zip(rows,raw,run(raw,planar_gravity_gate=True,settled_initialization=settled)):
        t=row["stamp_ns"];g=np.array(row["gyro"])
        dt=(t-prev["stamp_ns"])*1e-9 if prev is not None else 0.
        q=np.array(att["quat_xyzw"])[[3,0,1,2]] if att["valid"] else np.zeros(4)
        continuous=prev is not None and 0<dt<=.02 and epoch==att["epoch"]
        if not att["valid"]:coast=None
        elif not continuous or coast is None:coast=q.copy()
        else:coast=step(coast,.5*(g+np.array(prev["gyro"])),dt)
        alpha=(g-np.array(prev["gyro"]))/dt if continuous else np.zeros(3)
        valid=bool(att["valid"] and continuous and coast is not None)
        dst=dict(src,valid=str(int(valid)),epoch=str(att["epoch"]))
        dst.update(zip(("qw","qx","qy","qz"),map(str,q)))
        dst.update(zip(("coast_w","coast_x","coast_y","coast_z"),map(str,coast if coast is not None else np.zeros(4))))
        dst.update(zip(("alphax","alphay","alphaz"),map(str,alpha)))
        out.append(dst);prev=row;epoch=att["epoch"]
        if att["reinitialized"]:init.append(dict(stamp_ns=t,quat_xyzw=att["quat_xyzw"]))
    return out,init

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--imu",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    with a.imu.open() as f:
        reader=csv.DictReader(f);rows=list(reader);fields=reader.fieldnames
    out,init=reprocess(rows,True)
    with a.output.open("w") as f:
        w=csv.DictWriter(f,fieldnames=fields,lineterminator="\n");w.writeheader();w.writerows(out)
    report=dict(samples=len(out),valid=sum(r["valid"]=="1" for r in out),initializations=init,
                policy="800ms quiet specific force/gyro window, no external stationarity guarantee")
    a.output.with_suffix(".json").write_text(json.dumps(report,indent=2)+"\n")
    print("SETTLED_IMU_INIT",json.dumps(report),flush=True)
if __name__=="__main__":main()
