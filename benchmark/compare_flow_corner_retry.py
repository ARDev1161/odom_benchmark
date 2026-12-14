"""Compare two producer outputs from one camera bag; truth only here."""
import argparse
import json
import math
from pathlib import Path

def load(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def compare(base,candidate):
    def key(row): return row["start_ns"],row["stamp_ns"]
    if len(base)!=len(candidate) or len(set(map(key,base)))!=len(base) or not base or list(map(key,base))!=list(map(key,candidate)):
        raise ValueError("pairs are not identical, ordered and unique")
    common,recovered,lost,changed=[],[],[],[]
    labels={}
    for a,b in zip(base,candidate):
        if a["reason"]=="ok":
            if b["reason"]!="ok":
                lost.append(key(a))
            else:
                common.append(b)
                if any(not math.isclose(a[k],b[k],rel_tol=1e-7,abs_tol=1e-8) for k in ("vx","vy","wz")):
                    changed.append(key(a))
        elif b["reason"]=="ok":
            recovered.append(b)
            labels[a["reason"]]=labels.get(a["reason"],0)+1
    return dict(pairs=len(base),baseline_accepted=len(common)+len(lost),candidate_accepted=len(common)+len(recovered),
                lost=len(lost),common_changed=len(changed),new_pairs_by_original_rejection=labels),common,recovered


def main():
    from evaluate_flow import velocity
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("baseline","candidate","truth","output"):
        p.add_argument("--"+name,type=Path,required=True)
    a=p.parse_args()
    baseline=load(a.baseline)
    report,common,recovered=compare(baseline,load(a.candidate))
    truth=load(a.truth)
    masks={tuple((r["start_ns"],r["stamp_ns"])) for r in common}
    report["common_baseline"]=velocity(truth,[r for r in baseline if (r["start_ns"],r["stamp_ns"]) in masks])
    report["common_candidate"]=velocity(truth,common)
    report["recovered_velocities"]=velocity(truth,recovered) if len(recovered)>=10 else None
    quality_limit=0.03
    report["diagnostic_gate"]=dict(max_rmse_xy_m_s_on_recovery=quality_limit,
        eligible=report["lost"]==0 and report["common_changed"]==0 and report["recovered_velocities"] is not None
        and max(report["recovered_velocities"]["rmse_xy_m_s"])<=quality_limit)
    a.output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("M11_FLOW_CORNER_RETRY",json.dumps(report,allow_nan=False),flush=True)
    return 0 if report["diagnostic_gate"]["eligible"] else 1

if __name__=="__main__":
    raise SystemExit(main())
