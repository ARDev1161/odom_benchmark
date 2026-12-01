"""Evaluator-only comparison on identical scan pairs and explicit axle frame.
RF2O and candidate both report T_lidar0_lidar1. Convert both using the
pinned TB3 scan origin x=-0.064m; no alignment fit, no truth in producer.
"""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter
import numpy as np
from evaluator import load,validate,interpolate
from rf2o_metrics import delta,wrap
from rf2o_calibrate import twist
from rf2o_quality import read_scans,decisions

def axle(z):
    x,y,a=z;c,s=math.cos(a),math.sin(a)
    r=-.064
    return x+r*(1-c),y-r*s,a

def summarize(errors):
    e=np.asarray(errors).reshape(-1,3)
    return dict(matched=len(e),rmse=np.sqrt(np.mean(e*e,axis=0)).tolist() if len(e) else None,
        bias=np.mean(e,axis=0).tolist() if len(e) else None,
        p95_abs=np.quantile(np.abs(e),.95,axis=0).tolist() if len(e) else None)

def main():
    p=argparse.ArgumentParser();p.add_argument("--scans",type=Path,required=True);p.add_argument("--rf2o",type=Path,required=True)
    p.add_argument("--pointline",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    truth=load(a.truth);validate(truth,True);ts=[r["stamp_ns"] for r in truth]
    with a.rf2o.open() as f:old=list(csv.DictReader(f))
    new=load(a.pointline)
    if not old or len(old)!=len(new):raise ValueError("pair count")
    gates=decisions(read_scans(a.scans),old)
    errors={k:[] for k in ("rf2o_raw","rf2o_gated","pointline")}
    accepted=Counter();common={k:[] for k in ("rf2o_raw","rf2o_gated","pointline","pointline_on_raw")}
    records=[]
    for (r,_,motion,geom),q in zip(gates,new):
        lo,hi=int(r["start_ns"]),int(r["end_ns"])
        if (lo,hi)!=(q["start_ns"],q["end_ns"]):raise ValueError("pair identity")
        z={}
        if r["status"]=="ok":
            z["rf2o_raw"]=axle([float(r[k]) for k in ("dx","dy","dyaw")])
            if motion and geom:z["rf2o_gated"]=z["rf2o_raw"]
        if q["status"]=="ok":z["pointline"]=axle([q[k] for k in ("dx","dy","dyaw")])
        accepted.update(z.keys())
        u=interpolate(truth,ts,lo,100_000_000);v=interpolate(truth,ts,hi,100_000_000)
        if u is None or v is None:continue
        dt=(hi-lo)/1e9
        ref=axle(delta(u,v));e={}
        for k,d in z.items():
            e[k]=twist(d,dt)-twist(ref,dt);e[k][2]=wrap(d[2]-ref[2])/dt
            if not np.isfinite(e[k]).all():raise ValueError("nonfinite error")
            errors[k].append(e[k])
        if "pointline" in e and "rf2o_raw" in e:
            common["rf2o_raw"].append(e["rf2o_raw"]);common["pointline_on_raw"].append(e["pointline"])
        if "pointline" in e and "rf2o_gated" in e:
            common["rf2o_gated"].append(e["rf2o_gated"]);common["pointline"].append(e["pointline"])
        records.append(dict(start_ns=lo,end_ns=hi,reference_twist=twist(ref,dt).tolist(),errors={k:v.tolist() for k,v in e.items()}))
    result=dict(attempted=len(new),modes={k:dict(summarize(v),accepted=accepted[k],coverage=accepted[k]/len(new)) for k,v in errors.items()},
        common={k:summarize(v) for k,v in common.items()},pointline_reasons=dict(Counter(r["status"] for r in new)),
        pointline_wall_ms_p50=float(np.quantile([r["wall_ms"] for r in new],.5)),
        pointline_wall_ms_p95=float(np.quantile([r["wall_ms"] for r in new],.95)),
        mount_x_m=-.064,scope="held-out routes, one seed; no producer admission")
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r)+"\n" for r in records))
    print("LIDAR_AB",json.dumps(result),flush=True)
if __name__=="__main__":main()
