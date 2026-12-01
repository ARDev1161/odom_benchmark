"""Evaluate modeled support separately from physical support, with common-time ATE."""
import argparse
import json
from pathlib import Path
from evaluator import load
from long_metrics import long_metrics

PROFILES=("nominal","wheel_scale","imu_bias","flow_bias","wheel_outage","imu_outage",
          "flow_outage","all_outage","wheel_noise","imu_noise","flow_noise")
MODES=("strict","soft","maneuver")
def compare(root,truth):
    records=[]
    for profile in PROFILES:
        for backend in ("mherb.ekf","mherb.ukf"):
            base=root/profile/backend
            meta=json.loads((root/(profile+".fault.json")).read_text())
            lo,hi=meta["start_ns"],meta["end_ns"]
            data={k:load(base/(k+".jsonl")) for k in MODES}
            stamps=[r["stamp_ns"] for r in data["strict"]]
            if any([r["stamp_ns"] for r in rows]!=stamps for rows in data.values()):
                raise ValueError("nonidentical output time grid")
            joint=[all(data[k][i]["valid"] for k in MODES) for i in range(len(stamps))]
            record=dict(profile=profile,backend=backend,common_fraction=sum(joint)/len(joint),modes={})
            for k,rows in data.items():
                m=json.loads((base/(k+".metrics.json")).read_text())
                summary=[json.loads(s.removeprefix("FALLBACK_SUMMARY ")) for s in
                    (base/(k+".summary.txt")).read_text().splitlines() if s.startswith("FALLBACK_SUMMARY ")]
                if len(summary)!=1:raise ValueError("missing fallback diagnostics")
                fault=[r for r in rows if lo<=r["stamp_ns"]<hi]
                if not fault:raise ValueError("empty fault interval")
                if any(r["valid"] and r["modeled_vy"] and not r["wheel_fresh"] for r in rows):
                    raise ValueError("modeled fallback without physical wheel support")
                if k=="strict" and any(r["modeled_vy"] for r in rows):raise ValueError("implicit prior")
                if profile=="all_outage" and any(r["valid"] for r in fault if r["stamp_ns"]>lo+1_000_000_000):
                    raise ValueError("false validity in full outage")
                aligned=[dict(r,valid=ok) for r,ok in zip(rows,joint)]
                m["common_support_ate_m"]=long_metrics(truth,aligned)["ate_rmse_m"]
                m["fault_modeled_valid_fraction"]=sum(r["valid"] and r["modeled_vy"] for r in fault)/len(fault)
                m["fault_physical_valid_fraction"]=sum(r["valid"] and r["vx_observed"] and r["vy_observed"] and r["wz_observed"] for r in fault)/len(fault)
                m["fallback_summary"]=summary[0]
                record["modes"][k]={j:m[j] for j in ("ate_rmse_m","common_support_ate_m","period_validity","fault_modeled_valid_fraction","fault_physical_valid_fraction","fallback_summary")}
            records.append(record)
            print("FALLBACK_AB",json.dumps(record),flush=True)
    (root/"fallback_comparison.json").write_text(json.dumps(records,indent=2)+"\n")
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);a=p.parse_args()
    compare(a.root,load(a.truth))
