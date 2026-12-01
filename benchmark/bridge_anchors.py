"""Select actual image-pair velocity anchors, no truth or wheel input.
The pilot approximates interval-mean twist as endpoint velocity. Its error
budget includes this approximation and is provisional, not calibrated.
"""
import argparse,csv,json,math
from pathlib import Path
def main():
    p=argparse.ArgumentParser();p.add_argument("--flow",type=Path,required=True);p.add_argument("--dropout",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    rows=[]
    for line in a.flow.read_text().splitlines():
        r=json.loads(line)
        if r["reason"]!="ok":continue
        t,lo=r["stamp_ns"],r["start_ns"];dt=(t-lo)/1e9
        if not .025<=dt<=.15:raise ValueError("flow interval")
        vx,vy,wz=r["vx"],r["vy"],r["wz"]
        if not all(math.isfinite(v) for v in (vx,vy,wz)):raise ValueError("nonfinite flow")
        # Camera origin is +0.17 m ahead of axle; use independent image yaw
        # estimate to remove rotational velocity at camera origin.
        # In midpoint axes: v_axle = v_camera - omega x r.
        # Convert approximate midpoint vector to end-frame axes.
        x,y=vx,vy-.17*wz
        yaw=.5*wz*dt;c,s=math.cos(yaw),math.sin(yaw)
        rows.append((t,c*x+s*y,-s*x+c*y))
    if any(b[0]<=a[0] for a,b in zip(rows,rows[1:])):raise ValueError("flow order")
    meta=json.loads(a.dropout.read_text());start,end=meta["start_ns"],meta["end_ns"]
    candidates=[r for r in rows if r[0]<start and start-r[0]<=250_000_000]
    # Never substitute wheel or ground truth when the camera anchor is absent.
    with a.output.open("w") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(["kind","stamp_ns","vx","vy","error_m_s"])
        last=None
        for t,x,y in rows:
            if last is not None and t-last<2_100_000_000:continue
            w.writerow(["rolling",t,x,y,.10]);last=t
        if candidates:
            t,x,y=candidates[-1];w.writerow(["dropout",t,x,y,.10])
    print("BRIDGE_ANCHORS",json.dumps(dict(image_pairs=len(rows),dropout_anchor_available=bool(candidates),anchor_error_m_s=.10,approximation="interval mean as endpoint, image yaw lever correction",dropout_start_ns=start,dropout_end_ns=end)),flush=True)
if __name__=="__main__":main()
