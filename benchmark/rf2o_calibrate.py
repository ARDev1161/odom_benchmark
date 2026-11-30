"""Evaluator-only covariance candidate, split by entire immutable routes.
No calibration or truth is used by the GPL pair producer; no auto-admission.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from evaluator import load, validate, interpolate
from rf2o_metrics import delta,wrap
from routes import catalog,length

SPLITS={"fit":(0,3,6),"scale":(1,4,7),"validation":(2,5,8)}
ROUTES=("calibration_arena/perimeter","calibration_arena/cross_loop","calibration_arena/asymmetric",
        "warehouse/aisle_loop","warehouse/serpentine","warehouse/cross_aisles",
        "office/rooms","office/lower_loop","office/upper_loop")

def verify(root,index):
    route=ROUTES[index];world,name=route.split("/")
    points=catalog()["routes"][world][name]["points"]
    rec=json.loads((root/"recording.json").read_text())
    result=json.loads((root/"route-result.json").read_text())
    if not rec["pass"] or not rec["route_mode"] or rec["seed"]!=0 or not result["success"]:
        raise ValueError("not accepted seed-0 long recording")
    if (result["world"],result["route"])!=(world,name) or abs(result["planned_length_m"]-length(points))>1e-6:
        raise ValueError("route mismatch")
    if len(result["segments"])!=len(points)-1 or any(s["goal"]!=p or s["error_m"]>.35 for s,p in zip(result["segments"],points[1:])):
        raise ValueError("incomplete waypoints")
    hashes=rec["file_sha256"]
    if not {"truth.jsonl","sensors/metadata.yaml","sensors/sensors_0.mcap"}<=set(hashes):raise ValueError("missing hashes")
    for p,h in hashes.items():
        f=(root/p).resolve()
        if not f.is_relative_to(root.resolve()):raise ValueError("invalid path")
        with f.open("rb") as stream:
            if hashlib.file_digest(stream,"sha256").hexdigest()!=h:raise ValueError("hash mismatch")
    return dict(route=route,seed=0,travel_m=rec["travel_m"],hashes=hashes)

def twist(d,dt):
    x,y,a=d;c,s=math.cos(a/2),math.sin(a/2)
    return np.array([c*x+s*y,-s*x+c*y,a])/dt

def errors(root):
    truth=load(root/"truth.jsonl");validate(truth,True)
    times=[r["stamp_ns"] for r in truth];last=0;counts={};e=[]
    with (root/"pairs.csv").open() as f:
        for r in csv.DictReader(f):
            a,b=int(r["start_ns"]),int(r["end_ns"])
            if a<=last or b<=a:raise ValueError("overlapping pair endpoints")
            last=b;status=r["status"];counts[status]=counts.get(status,0)+1
            if status!="ok":continue
            p=interpolate(truth,times,a,100_000_000);q=interpolate(truth,times,b,100_000_000)
            if p is None or q is None:
                counts["missing_truth"]=counts.get("missing_truth",0)+1;continue
            dt=(b-a)/1e9
            z=[float(r[k]) for k in ("dx","dy","dyaw")];ref=delta(p,q)
            err=twist(z,dt)-twist(ref,dt);err[2]=wrap(z[2]-ref[2])/dt
            if not np.isfinite(err).all():raise ValueError("nonfinite error")
            e.append(err)
    n=sum(v for k,v in counts.items() if k!="missing_truth")
    if n==0:raise ValueError("no attempted pairs")
    return np.array(e).reshape(-1,3),dict(attempted=n,counts=counts,accepted_fraction=counts.get("ok",0)/n,matched=len(e))

def metrics(e,cov):
    if not len(e):return None
    nis=np.einsum("ni,ij,nj->n",e,np.linalg.inv(cov),e)
    return dict(rmse=np.sqrt(np.mean(e**2,axis=0)).tolist(),bias=np.mean(e,axis=0).tolist(),
                mean_nis=float(nis.mean()),p95_nis=float(np.quantile(nis,.95)),
                chi2_95_coverage=float(np.mean(nis<=7.814727903)))

def calibrate(root):
    data={};report={}
    for i,route in enumerate(ROUTES):
        d=root/f"nav2-route-{i}"
        metadata=json.loads((d/"verified.json").read_text())
        if metadata["route"]!=route:raise ValueError("route identity")
        data[i],report[route]=errors(d)
        report[route]["dataset"]=metadata
    hashes=[report[r]["dataset"]["hashes"]["sensors/sensors_0.mcap"] for r in ROUTES]
    if len(set(hashes))!=len(hashes):raise ValueError("duplicate datasets across splits")
    out=dict(status="INSUFFICIENT_DATA",fusion_admitted=False,
             component_order=["vx_m_s","vy_m_s","wz_rad_s"],routes=report,
             splits={k:[ROUTES[i] for i in v] for k,v in SPLITS.items()},
             limitations=["one seed","indoor only","interval average midpoint axes","no temporal correlation calibration","no automated admission"])
    # Each split needs independent recordings with actual successful pairs.
    # Do not invent covariances when the producer cannot observe motion.
    if any(sum(len(data[i]) for i in ids)<30 or sum(len(data[i])>=10 for i in ids)<2 for ids in SPLITS.values()):
        return out
    fit=np.concatenate([data[i] for i in SPLITS["fit"]])
    # Uncentered second moment conservatively includes observed bias; no
    # learned offset applied. Positive floors are provisional numerical guards.
    base=fit.T@fit/len(fit)+np.diag([1e-6,1e-6,1e-6])
    scale_data=np.concatenate([data[i] for i in SPLITS["scale"]])
    nis=np.einsum("ni,ij,nj->n",scale_data,np.linalg.inv(base),scale_data)
    scale=max(1.,float(np.quantile(nis,.95))/7.814727903)
    cov=base*scale
    out.update(status="CANDIDATE_REVIEW_REQUIRED",covariance=cov.tolist(),scale=scale)
    for i,route in enumerate(ROUTES):
        report[route]["metrics"]=metrics(data[i],cov)
    for split,ids in SPLITS.items():
        out[split+"_metrics"]=metrics(np.concatenate([data[i] for i in ids]),cov)
    return out

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--verify-index",type=int)
    p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    result=verify(a.root,a.verify_index) if a.verify_index is not None else calibrate(a.root)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    if a.verify_index is None:print("RF2O_CALIBRATION",json.dumps({k:v for k,v in result.items() if k!="routes"}),flush=True)
