"""Evaluator-only joint optical-flow error audit; never feeds truth to fusion.

One observation per original accepted nonoverlapping camera pair. Reference
translation is at the camera origin, expressed in midpoint planar body axes,
as in optical_flow.py. Full 3D mount rotation accounts for tilt; the planar
measurement approximation is intentionally retained and its errors measured.
Leave-one-route-out covariance fits are exploratory, not field calibration.
"""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path
from evaluator import load, validate, interpolate, yaw

HEADER=["stamp_ns","source","model","start_ns","vx","vy","wz"]
AXES=["vx_m_s","vy_m_s","wz_rad_s"]
WORLDS={"calibration_arena","warehouse","office","outdoor_course"}

def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def cross(a,b):
    return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]

def origin(p,mount):
    q=p["quat_xyzw"];u=q[:3]
    a=cross(u,mount);b=cross(u,a)
    return [p["xyz"][i]+mount[i]+2*(q[3]*a[i]+b[i]) for i in range(3)]

def reference(p,q,mount,dt):
    a,b=origin(p,mount),origin(q,mount)
    heading=yaw(p["quat_xyzw"])
    delta=wrap(yaw(q["quat_xyzw"])-heading)
    c,s=math.cos(heading+delta/2),math.sin(heading+delta/2)
    dx,dy=b[0]-a[0],b[1]-a[1]
    return [(c*dx+s*dy)/dt,(-s*dx+c*dy)/dt,delta/dt]

def residuals(events,raw,truth,mount,floor):
    validate(truth,True)
    times=[r["stamp_ns"] for r in truth]
    pairs={};previous=0
    for d in raw:
        a,t=d["start_ns"],d["stamp_ns"]
        if type(a) is not int or type(t) is not int or not previous<a<t:
            raise ValueError("overlapping or invalid camera intervals")
        previous=t
        if d["reason"]!="ok":continue
        if not 25_000_000<=t-a<=150_000_000 or not all(math.isfinite(d[k]) for k in ("vx","vy","wz")):
            raise ValueError("camera measurement")
        if a>=floor:pairs[t]=d
    rows=[];unsupported=0;last=0
    for e in events:
        if e["source"]!="flow":continue
        t,a=int(e["stamp_ns"]),int(e["start_ns"])
        if not last<t or a<floor or e["model"]!="floor_flow_xy" or e["wz"]!="":
            raise ValueError("flow event schema")
        last=t
        d=pairs.pop(t)
        if a!=d["start_ns"] or [float(e[k]) for k in ("vx","vy")]!=[d[k] for k in ("vx","vy")]:
            raise ValueError("camera pair identity")
        p=interpolate(truth,times,a,100_000_000);q=interpolate(truth,times,t,100_000_000)
        if p is None or q is None:
            unsupported+=1;continue
        r=reference(p,q,mount,(t-a)*1e-9)
        rows.append(dict(stamp_ns=t,start_ns=a,error=[d[k]-v for k,v in zip(("vx","vy","wz"),r)],
                         reference=r,quality=d["quality"],residual_px=d["residual_px"]))
    if pairs:raise ValueError("missing ready camera events")
    if len(rows)<30:raise ValueError("insufficient matched camera pairs")
    return rows,unsupported

def moments(values):
    n=len(values)
    if n<2 or any(len(x)!=3 or not all(math.isfinite(v) for v in x) for x in values):
        raise ValueError("invalid residual population")
    mean=[statistics.fmean(x[i] for x in values) for i in range(3)]
    cov=[[math.fsum((x[i]-mean[i])*(x[j]-mean[j]) for x in values)/(n-1)
          for j in range(3)] for i in range(3)]
    corr=[[cov[i][j]/math.sqrt(cov[i][i]*cov[j][j]) if cov[i][i]*cov[j][j]>0 else None
           for j in range(3)] for i in range(3)]
    return dict(count=n,bias=mean,covariance=cov,correlation=corr,
                rmse=[math.sqrt(statistics.fmean(x[i]**2 for x in values)) for i in range(3)])

def regularize(cov,full):
    # Identical diagonals for full/diagonal comparison, fixed exploratory
    # 10% shrinkage toward diagonal, positive floor in each axis's own units.
    return [[max(cov[i][i],1e-8) if i==j else (.9*cov[i][j] if full else 0.)
             for j in range(3)] for i in range(3)]

def cholesky(c):
    l=[[0.]*3 for _ in range(3)]
    for i in range(3):
        for j in range(i+1):
            v=c[i][j]-sum(l[i][k]*l[j][k] for k in range(j))
            l[i][j]=math.sqrt(v) if i==j else v/l[j][j]
    return l

def calibration(values,c):
    l=cholesky(c);scores=[]
    # No learned bias correction: evaluate actual uncentered observation errors.
    for x in values:
        y=[]
        for i in range(3):y.append((x[i]-sum(l[i][j]*y[j] for j in range(i)))/l[i][i])
        scores.append(sum(v*v for v in y))
    mean=statistics.fmean(scores)
    # Gaussian log score in fixed SI units; smaller is better.
    return dict(mean_nees=mean,coverage_95=sum(x<=7.814727903 for x in scores)/len(scores),
                coverage_99=sum(x<=11.3448667301 for x in scores)/len(scores),
                mean_gaussian_nll=.5*(mean+2*sum(math.log(l[i][i]) for i in range(3))+3*math.log(2*math.pi)))

def holdout(routes):
    if set(routes)!=WORLDS:raise ValueError("exact four routes required")
    out={}
    for name,test in routes.items():
        train=[r for k,v in routes.items() if k!=name for r in v]
        m=moments(train)
        models={"pilot_diagonal":[[.0025,0,0],[0,.0025,0],[0,0,.01]],
                "learned_diagonal":regularize(m["covariance"],False),
                "learned_full":regularize(m["covariance"],True)}
        out[name]=dict(train_count=len(train),test_count=len(test),train_bias=m["bias"],test=moments(test),
                       models={k:dict(covariance=c,**calibration(test,c)) for k,c in models.items()})
    return out

def run(root,events,raw,output,world,route):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((events/"events.json").read_text())
    rr=json.loads((root/"route-result.json").read_text())
    if rec["pass"] is not True or rr["success"] is not True or rr["world"]!=world or rr["route"]!=route or m["robot"]!="turtlebot3" or m["seed"]!=rec["seed"]:
        raise ValueError("capture identity")
    if sha(root/"recording.json")!=m["recording_sha256"] or sha(events/"events.csv")!=m["events_sha256"] or sha(raw)!=m["flow_pairs_sha256"] or sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:
        raise ValueError("provenance")
    floor=rec["motion_start_ns"]
    if m["evaluation_window_start_ns"]!=floor or m["window_policy"]!="capture_motion_ready_no_crossing_intervals":
        raise ValueError("readiness provenance")
    f=m["sources"]["flow"];mount=f["virtual_mount_xyz"]
    if f["model"]!="floor_flow_xy" or f["virtual_axes"]!="base_aligned" or len(mount)!=3 or not all(math.isfinite(x) for x in mount):
        raise ValueError("mount")
    with (events/"events.csv").open() as file:
        reader=csv.DictReader(file)
        if reader.fieldnames!=HEADER:raise ValueError("event header")
        rows,unsupported=residuals(reader,load(raw),load(root/"truth.jsonl"),mount,floor)
    if len(rows)+unsupported!=m["counts"]["flow"]:raise ValueError("flow count")
    values=[r["error"] for r in rows]
    report=dict(world=world,route=route,seed=rec["seed"],axes=AXES,events_sha256=m["events_sha256"],
                raw_sha256=sha(raw),truth_sha256=sha(root/"truth.jsonl"),unsupported_truth=unsupported,
                statistics=moments(values),scope="evaluator_only_not_production_calibration")
    output.mkdir(parents=True,exist_ok=True)
    (output/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    (output/"residuals.json").write_text(json.dumps(rows,allow_nan=False)+"\n")
    print("CAMERA_JOINT_COVARIANCE",json.dumps(report,allow_nan=False),flush=True)

def aggregate(root,out):
    routes={}
    for path in sorted(root.glob("*/report.json")):
        r=json.loads(path.read_text());rows=json.loads((path.parent/"residuals.json").read_text())
        name=r["world"]
        if name in routes or len(rows)!=r["statistics"]["count"] or r["axes"]!=AXES:
            raise ValueError("report identity")
        routes[name]=[x["error"] for x in rows]
    report=dict(axes=AXES,scope="leave_one_route_out_same_seed_same_camera_not_independent_platform",
                training_weight="per accepted matched pair",held_out=holdout(routes))
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CAMERA_COVARIANCE_HOLDOUT",json.dumps(report,allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    sub=p.add_subparsers(dest="command",required=True)
    a=sub.add_parser("route")
    for k in ("recording","events","raw","output"):a.add_argument("--"+k,type=Path,required=True)
    for k in ("world","route"):a.add_argument("--"+k,required=True)
    b=sub.add_parser("aggregate");b.add_argument("--root",type=Path,required=True);b.add_argument("--output",type=Path,required=True)
    v=p.parse_args()
    if v.command=="route":run(v.recording,v.events,v.raw,v.output,v.world,v.route)
    else:aggregate(v.root,v.output)
