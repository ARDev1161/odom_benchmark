"""Compare guarded admission with the already measured same-recording policies."""
import argparse,json
from pathlib import Path
from evaluator import load
from long_metrics import long_metrics
def paired_metrics(truth, a, b, lo, hi):
    """Use the full replay grid and fixed initial alignment even for fault-only ATE."""
    if len(a)!=len(b) or [r["stamp_ns"] for r in a]!=[r["stamp_ns"] for r in b]:
        raise ValueError("pair grid")
    joint=[x["valid"] and y["valid"] for x,y in zip(a,b)]
    result={}
    for name,mask,eligible in (
        ("full",joint,[True]*len(a)),
        ("fault",[ok and lo<=r["stamp_ns"]<hi for ok,r in zip(joint,a)],
         [lo<=r["stamp_ns"]<hi for r in a])):
        n=sum(eligible)
        if not n:raise ValueError("empty comparison period")
        out=dict(eligible=n,common_ticks=sum(mask),common_fraction=sum(mask)/n)
        for key,rows in (("candidate",a),("baseline",b)):
            m=long_metrics(truth,[dict(r,valid=ok) for r,ok in zip(rows,mask)])
            out[key]=dict(ate_rmse_m=m["ate_rmse_m"],matched=m["matched_valid_samples"],
                          rpe_1s=m["rpe_by_horizon_s"]["1"])
        if out["candidate"]["matched"]!=out["baseline"]["matched"]:
            raise ValueError("asymmetric truth support")
        result[name]=out
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument("--recording",type=Path,required=True);p.add_argument("--results",type=Path,required=True);a=p.parse_args()
    truth=load(a.recording/"truth.jsonl");records=[]
    for data in ("raw","dropout"):
        meta=json.loads((a.recording/(data+".fault.json")).read_text())
        lo,hi=meta["start_ns"],meta["end_ns"]
        for backend in ("mherb.ekf","mherb.ukf"):
            paths={k:a.recording/"replay"/f"{data}_{backend}_{k}.jsonl" for k in ("strict","soft","maneuver")}
            paths.update({k:a.results/f"{data}_{backend}_{k}.jsonl" for k in ("ahrs","gyro_coast")})
            rows={k:load(v) for k,v in paths.items()}
            stamps=[r["stamp_ns"] for r in rows["strict"]]
            if any([r["stamp_ns"] for r in v]!=stamps for v in rows.values()):raise ValueError("paired grid")
            joint=[all(r[i]["valid"] for r in rows.values()) for i in range(len(stamps))]
            record=dict(data=data,backend=backend,common_fraction=sum(joint)/len(joint),modes={})
            for k,v in rows.items():
                m=json.loads(paths[k].with_suffix(".metrics.json").read_text())
                fault=[r for r in v if lo<=r["stamp_ns"]<hi]
                if not fault:raise ValueError("missing maneuver interval")
                if k in ("ahrs","gyro_coast"):
                    # enum order: model_supported=5; any other state forbids prior.
                    if any(r["valid"] and r["modeled_vy"] and r["fallback_mode"]!=5 for r in v):
                        raise ValueError("guarded model support without admission")
                record["modes"][k]=dict(ate_rmse_m=m["ate_rmse_m"],period_validity=m["period_validity"],
                    common_ate_m=long_metrics(truth,[dict(r,valid=ok) for r,ok in zip(v,joint)])["ate_rmse_m"],
                    first_invalid_ms=m.get("first_invalid_ms"),first_valid_after_ms=m.get("first_valid_after_ms"),
                    fault_modeled_valid_fraction=sum(r["valid"] and r["modeled_vy"] for r in fault)/len(fault))
                if k in ("ahrs","gyro_coast"):
                    record["modes"][k]["fault_guard_modes"]={str(i):sum(r["fallback_mode"]==i for r in fault) for i in range(6)}
            record["paired"]={f"{candidate}_vs_{baseline}":
                paired_metrics(truth,rows[candidate],rows[baseline],lo,hi)
                for candidate in ("ahrs","gyro_coast")
                for baseline in ("strict","soft","maneuver")}
            record["paired"]["gyro_coast_vs_ahrs"]=paired_metrics(truth,rows["gyro_coast"],rows["ahrs"],lo,hi)
            records.append(record)
            print("GUARDED_AB",json.dumps(record),flush=True)
    (a.results/"comparison.json").write_text(json.dumps(records,indent=2)+"\n")
if __name__=="__main__":main()
