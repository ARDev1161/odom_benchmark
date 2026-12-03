"""Physical slip evidence audit. No reference/command input in build_evidence.
Compare absolute wheel/flow velocity separately from inertial velocity change.
Two independent camera pairs per vote, not two sensor families. Gyro used for
rotating both changes: shared dependency, not independent attribution of IMU.
"""
import argparse
import bisect
import csv
import json
import math
from collections import Counter
from pathlib import Path
from export_clearpath_scans import sha
from evaluator import load,validate
from evaluate_slip import reference
from tb3_four_source_events import geometry

NS=1_000_000_000

def series(rows):
    ts=[t for t,_ in rows]
    if len(ts)<2 or any(a>=b for a,b in zip(ts,ts[1:])):raise ValueError("sample order")
    return ts,rows

def bracket(data,lo,hi,maxgap,*,same_epoch=False):
    ts,rows=data
    i=bisect.bisect_right(ts,lo)-1;j=bisect.bisect_left(ts,hi)
    if i<0 or j==len(ts) or hi<=lo:return None
    chunk=rows[i:j+1]
    if any(v is None for _,v in chunk) or any(b[0]-a[0]>maxgap for a,b in zip(chunk,chunk[1:])):return None
    # Do not interpolate the epoch ID or an attitude across a reset, even
    # when the only retained samples would be interpolated endpoints.
    if same_epoch and len({v[-1] for _,v in chunk})!=1:return None
    def interp(t,a,b):
        if a[0]==b[0]:return a[1]
        u=(t-a[0])/(b[0]-a[0])
        return tuple(x+u*(y-x) for x,y in zip(a[1],b[1]))
    return [(lo,interp(lo,chunk[0],chunk[1]))]+[(t,v) for t,v in chunk if lo<t<hi]+[(hi,interp(hi,chunk[-2],chunk[-1]))],chunk[-1][0]

def rotate(theta,v):
    c,s=math.cos(theta),math.sin(theta)
    return (c*v[0]-s*v[1],s*v[0]+c*v[1])

def integrate(rows):
    yaw=0.;dx=dy=0.
    for (t,a),(u,b) in zip(rows,rows[1:]):
        dt=(u-t)/NS;h=yaw+.5*dt*(a[2]+b[2])
        x,y=rotate(yaw,a[:2]);xx,yy=rotate(h,b[:2])
        dx+=.5*dt*(x+xx);dy+=.5*dt*(y+yy);yaw=h
    return (dx,dy),yaw

def wheel_mean(wheel,lo,hi):
    x=bracket(wheel,lo,hi,100_000_000)
    if x is None:return None
    rows,available=x
    return sum(.5*(a[0]+b[0])*(u-t) for (t,a),(u,b) in zip(rows,rows[1:]))/(hi-lo),available

def corrected_imu(row,mode):
    if row["valid"]!="1":return None
    keys=("qw","qx","qy","qz") if mode=="ahrs" else ("coast_w","coast_x","coast_y","coast_z")
    w,x,y,z=(float(row[k]) for k in keys)
    if abs(w*w+x*x+y*y+z*z-1)>1e-5 or 1-2*(x*x+y*y)<.9848:return None
    # R^T gravity in IMU axes, co-located base/IMU checked by geometry().
    a=float(row["fx"])-9.80665*2*(x*z-w*y)
    b=float(row["fy"])-9.80665*2*(y*z+w*x)
    g=float(row["wz"])
    return (a,b,g) if all(map(math.isfinite,(a,b,g))) else None

def camera_base(row,rx,ry):
    dt=(row["stamp_ns"]-row["start_ns"])/NS
    yaw=row["wz"]*dt
    # Exact rigid lever-arm chord in midpoint axes for planar motion.
    factor=2*math.sin(yaw/2)/dt
    return (row["vx"]+factor*ry,row["vy"]-factor*rx)

def vote(w,c,i):
    # Compare like-for-like changes, not absolute speed against acceleration.
    # Thresholds exploratory, not fitted to truth.
    def dist(a,b):return math.dist(a,b)
    wc,wi,ci=dist(w,c),dist(w,i),dist(c,i)
    if ci<=.03 and wc>=.06 and wi>=.06:return "wheel_change_disagrees"
    if wi<=.03 and wc>=.06 and ci>=.06:return "camera_change_disagrees"
    if wc<=.03 and wi>=.06 and ci>=.06:return "inertial_change_disagrees"
    return "ambiguous_or_agree"

def build_evidence(wheel,imu,pairs,mount):
    result=[]
    previous=None
    for p in pairs:
        a,b=p["start_ns"],p["stamp_ns"]
        if not 0<a<b or previous is not None and a<=previous:raise ValueError("camera intervals overlap")
        previous=b
    # Preserve rejected pairs: no bridging across them, and no reuse of image pairs.
    for p,q in zip(pairs[::2],pairs[1::2]):
        a,b=p["start_ns"],p["stamp_ns"];c,d=q["start_ns"],q["stamp_ns"]
        row=dict(start_ns=a,stamp_ns=d,available_ns=d,status="unsupported",camera_intervals=[[a,b],[c,d]])
        result.append(row)
        if p["reason"]!="ok" or q["reason"]!="ok" or c-b>150_000_000:continue
        t=(a+b)//2;u=(c+d)//2
        wp,wq=wheel_mean(wheel,a,b),wheel_mean(wheel,c,d)
        if wp is None or wq is None:continue
        cp,cq=camera_base(p,*mount),camera_base(q,*mount)
        row.update(status="speed_only",wheel_vx=[wp[0],wq[0]],flow_vx=[cp[0],cq[0]],
                   speed_residual=[wp[0]-cp[0],wq[0]-cq[0]],available_ns=max(d,wp[1],wq[1]),modes={})
        for mode,data in imu.items():
            br=bracket(data,t,u,20_000_000,same_epoch=True)
            if br is None:continue
            samples,available=br
            # Epoch is carried as a fourth component; reject any transition.
            if len({v[3] for _,v in samples})!=1:continue
            dv,h=integrate(samples)
            # Require camera and gyro yaw agreement on each original interval.
            # This is a prerequisite for the shared rotation, not a new vote.
            angular_ok=True
            for f in (p,q):
                z=bracket(data,f["start_ns"],f["stamp_ns"],20_000_000,same_epoch=True)
                if z is None or z[0][0][1][3]!=samples[0][1][3]:angular_ok=False;break
                _,ang=integrate(z[0]);row["available_ns"]=max(row["available_ns"],z[1])
                if abs(ang/( (f["stamp_ns"]-f["start_ns"])/NS)-f["wz"])>.08:angular_ok=False;break
            if not angular_ok:continue
            w=rotate(h,(wq[0],0.));cvel=rotate(h,cq)
            dw=(w[0]-wp[0],w[1]);dc=(cvel[0]-cp[0],cvel[1]-cp[1])
            row["available_ns"]=max(row["available_ns"],available)
            row["modes"][mode]=dict(wheel_delta=dw,flow_delta=dc,imu_delta=dv,
                  wheel_imu=math.dist(dw,dv),flow_imu=math.dist(dc,dv),wheel_flow=math.dist(dw,dc),
                  vote=vote(dw,dc,dv))
        if row["modes"]:row["status"]="change_supported"
    return result

def evaluate(rows,truth):
    validate(truth,True);ts=[r["stamp_ns"] for r in truth]
    counts=Counter();stats={}
    for r in rows:
        counts[r["status"]]+=1
        for mode,m in r.get("modes",{}).items():counts[mode+":"+m["vote"]]+=1
        if r["status"]=="unsupported":continue
        for k,(a,b) in enumerate(r["camera_intervals"]):
            ref=reference(truth,ts,a,b)
            if ref is None:counts["unmatched_reference"]+=1;continue
            vx=ref[0]/((b-a)/NS)
            we=r["wheel_vx"][k]-vx;ce=r["flow_vx"][k]-vx
            detected=abs(r["speed_residual"][k])>.05
            pos=abs(we)>.05
            counts["wheel_speed_proxy:"+("tp" if detected and pos else "fp" if detected else "fn" if pos else "tn")]+=1
            for name,e in (("wheel",we),("flow",ce)):
                s=stats.setdefault(name,[0,0.,0.]);s[0]+=1;s[1]+=e*e;s[2]+=e
    return dict(counts=counts,speed_metrics={k:dict(n=n,rmse_m_s=math.sqrt(s/n),bias_m_s=b/n) for k,(n,s,b) in stats.items()})

def run(root,out,profile,seed):
    rec=json.loads((root/"recording.json").read_text());treatment=json.loads((root/"slip_treatment.json").read_text())
    if not rec["pass"] or rec["seed"]!=seed or treatment["profile"]!=profile or treatment["seed"]!=seed:raise ValueError("capture identity")
    required={"raw.csv","imu_full.csv","truth.jsonl","world.sdf"}
    seen=set()
    for line in (root/"inputs.sha256").read_text().splitlines():
        digest,name=line.split(maxsplit=1);name=Path(name).name
        if name not in required or name in seen or sha(root/name)!=digest:raise ValueError("input hash")
        seen.add(name)
    if seen!=required or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("provenance")
    g=geometry(root/"world.sdf","calibration_arena")
    # geometry() verifies the actual pinned SDF link/sensor origin. The
    # historical treatment/export sidecar mistakenly used the fixed joint
    # anchor as the lever arm (later corrected in turtlebot3.assert_imu_origin).
    # The historical CSV stores raw specific force and gyro, not corrected a.
    historical_mount=treatment["imu_mount_m"]
    if historical_mount not in ([0.,0.,0.],[-.032,0.,.068]):
        raise ValueError("unknown historical IMU mount metadata")
    imu_meta=json.loads((root/"imu_full.json").read_text())
    if imu_meta.get("truth_input") is not False or imu_meta.get("orientation_msg_used") is not False or imu_meta.get("lever_arm_m")!=historical_mount:
        raise ValueError("historical raw IMU identity")
    raw=list(csv.DictReader((root/"raw.csv").open()))
    wheel=series([(int(r["stamp_ns"]),((float(r["v0"])+float(r["v1"]))*g["radius_m"]/2,)) for r in raw if r["kind"]=="wheel"])
    pairs=load(root/"raw.flow.jsonl")
    observed={int(r["stamp_ns"]):(float(r["v0"]),float(r["v1"])) for r in raw if r["kind"]=="flow"}
    if len(observed)!=sum(p["reason"]=="ok" for p in pairs) or observed!={p["stamp_ns"]:(p["vx"],p["vy"]) for p in pairs if p["reason"]=="ok"}:raise ValueError("flow XY lineage")
    # Yaw diagnostics were not independently raw-bag regenerated in this audit.
    rows=list(csv.DictReader((root/"imu_full.csv").open()));imu={}
    for mode in ("ahrs","gyro_coast"):
        data=[]
        for r in rows:
            v=corrected_imu(r,mode);data.append((int(r["stamp_ns"]),None if v is None else (*v,float(r["epoch"]))))
        imu[mode]=series(data)
    evidence=build_evidence(wheel,imu,pairs,g["flow_xyz"][:2])
    if not evidence or not any(r["status"]!="unsupported" for r in evidence):raise ValueError("no paired speed evidence")
    out.mkdir(parents=True,exist_ok=True)
    (out/"evidence.jsonl").write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in evidence))
    report=dict(profile=profile,seed=seed,**evaluate(evidence,load(root/"truth.jsonl")),
                scope="diagnostic only: wheel speed error proxy, not contact truth; gyro-dependent delta comparisons, not source-independent votes",
                imu_mount_from_sdf_m=[0.,0.,0.],historical_mount_metadata_m=historical_mount,
                attitude_policy="historical raw AHRS/coast, not current planar gravity gate",
                flow_pair_sha256=sha(root/"raw.flow.jsonl"),evidence_sha256=sha(out/"evidence.jsonl"))
    (out/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("LINEAR_SLIP_EVIDENCE",json.dumps(report,allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--recording",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    p.add_argument("--profile",required=True);p.add_argument("--seed",type=int,required=True)
    a=p.parse_args();run(a.recording,a.output,a.profile,a.seed)
