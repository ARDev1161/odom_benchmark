"""A/B admission comparison, no claim of calibrated robustness.
Compare identical timestamped output and report coverage-aware paired errors.
"""
import argparse
import json
from pathlib import Path
from evaluator import load
from long_metrics import long_metrics

def audit(path):
    rows=[json.loads(s.removeprefix("ADMISSION_AUDIT ")) for s in path.read_text().splitlines() if s.startswith("ADMISSION_AUDIT ")]
    if len(rows)!=1:raise ValueError("missing/duplicate admission audit")
    return rows[0]

def compare(root,truth):
    result=[]
    for profile in ("nominal","wheel_scale","imu_bias","flow_bias","wheel_outage","imu_outage","flow_outage","all_outage","wheel_noise","imu_noise","flow_noise"):
        for backend in ("mherb.ekf","mherb.ukf"):
            base=root/profile/backend
            data={}; audits={}
            for name in ("fixed","gated","old_adaptive","new_adaptive"):
                p=base/name
                data[name]=load(p.with_suffix(".jsonl"))
                audits[name]=audit(p.with_suffix(".summary.txt"))
            stamps=[x["stamp_ns"] for x in data["fixed"]]
            if not stamps or any([x["stamp_ns"] for x in d]!=stamps for d in data.values()):
                raise ValueError("nonidentical evaluation grid")
            old=audits["old_adaptive"];new=audits["new_adaptive"]
            if not all(v["checked"]>0 for v in new.values()):raise ValueError("missing new baseline diagnostics")
            if any(v["masked_accepted"] for v in new.values()):raise ValueError("baseline outlier admitted by inflation")
            metrics={k:json.loads((base/(k+".metrics.json")).read_text()) for k in data}
            # ATE on shared valid support, not only separate conditional ATE.
            joint=[all(d[i]["valid"] for d in data.values()) for i in range(len(stamps))]
            shared={}
            for name,rows in data.items():
                aligned=[dict(r,valid=ok) for r,ok in zip(rows,joint)]
                shared[name]=long_metrics(truth,aligned)["ate_rmse_m"]
            record=dict(profile=profile,backend=backend,
                old_masked_accepted=sum(v["masked_accepted"] for v in old.values()),
                new_masked_accepted=sum(v["masked_accepted"] for v in new.values()),
                new_baseline_rejected_effective_pass=sum(v["baseline_rejected_effective_pass"] for v in new.values()),
                per_source_audit={"old":old,"new":new},
                common_support_fraction=sum(joint)/len(joint),common_support_ate=shared,
                conditional_ate={k:v["ate_rmse_m"] for k,v in metrics.items()},
                period_validity={k:v["period_validity"] for k,v in metrics.items()},
                source_diagnostics={k:v["source_diagnostics"] for k,v in metrics.items()})
            result.append(record)
            print("ADMISSION_AB",json.dumps(record),flush=True)
    (root/"comparison.json").write_text(json.dumps(result,indent=2)+"\n")
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--truth",type=Path,required=True);a=p.parse_args()
    compare(a.root,load(a.truth))
