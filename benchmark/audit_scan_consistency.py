"""Evaluator-only scan consistency audit; never used by scan matching.
Compare zero, reference and inverse reference transforms against the same
measured scan surfaces. Repeated range data and timing diagnostics do not
by themselves prove a stale Gazebo render.
"""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from evaluator import load,validate,interpolate
from rf2o_metrics import delta
from lidar_pointline import read_scans,surface,rot

def cost(ref,n,src,z):
    x=src@rot(z[2]).T+np.array(z[:2])
    dist,idx=cKDTree(ref).query(x,k=1)
    # All source points remain in the denominator. Points outside the
    # correspondence envelope receive a fixed penalty; no hidden re-fit.
    e=np.einsum("ij,ij->i",n[idx],x-ref[idx])
    return float(np.mean(np.where(dist<.12,np.minimum(e**2,.05**2),.05**2)))

def main():
    p=argparse.ArgumentParser();p.add_argument("--scans",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    truth=load(a.truth);validate(truth,True);ts=[r["stamp_ns"] for r in truth]
    first=None;rows=[]
    for t,g,b in read_scans(a.scans):
        if first is None:first=(t,g,b);continue
        lo,_,x=first;first=None
        u=interpolate(truth,ts,lo,100_000_000);v=interpolate(truth,ts,t,100_000_000)
        if u is None or v is None:continue
        z=delta(u,v);valid=(x>0)&(b>0);dr=np.abs(b[valid]-x[valid])
        ref,n=surface(x,g[1],g[2]);src,_=surface(b,g[1],g[2])
        row=dict(start_ns=lo,end_ns=t,reference_delta=z,exact_equal=bool(np.array_equal(x,b)),
            valid_shared=int(valid.sum()),median_range_change_m=float(np.median(dr)) if len(dr) else None,
            near_equal_fraction=float(np.mean(dr<.002)) if len(dr) else None,reference_normals=len(ref),source_normals=len(src))
        if min(len(ref),len(src))>=40:
            inverse=np.r_[-rot(-z[2])@np.array(z[:2]),-z[2]]
            row.update(zero_cost=cost(ref,n,src,[0.,0.,0.]),reference_cost=cost(ref,n,src,z),inverse_cost=cost(ref,n,src,inverse))
        rows.append(row)
    def summarize(sub):
        q=[r for r in sub if "reference_cost" in r]
        return dict(pairs=len(sub),exact_equal=sum(r["exact_equal"] for r in sub),
            median_range_change_m=float(np.median([r["median_range_change_m"] for r in sub if r["median_range_change_m"] is not None])) if any(r["median_range_change_m"] is not None for r in sub) else None,
            geometry_usable=len(q),reference_cost_lower=sum(r["reference_cost"]<r["zero_cost"] for r in q),
            inverse_cost_lower=sum(r["inverse_cost"]<r["reference_cost"] for r in q),
            median_reference_minus_zero_cost_m2=float(np.median([r["reference_cost"]-r["zero_cost"] for r in q])) if q else None)
    moving=[r for r in rows if math.hypot(*r["reference_delta"][:2])>.01 and abs(r["reference_delta"][2])<.03]
    result=dict(all=summarize(rows),translation=summarize(moving),note="Reference only evaluates actual scan consistency; no tuning or time-shift correction.")
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
    print("SCAN_CONSISTENCY",json.dumps(result),flush=True)
if __name__=="__main__":main()
