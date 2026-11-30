"""Report actual fault intervals, recovery and validity, not just ATE."""
import argparse
import json
from pathlib import Path
from evaluator import load
from long_metrics import long_metrics
def report(truth,rows,meta):
    m=long_metrics(truth,rows)
    lo,hi=meta["start_ns"],meta["end_ns"]
    periods={"before":[r for r in rows if r["stamp_ns"]<lo],"fault":[r for r in rows if lo<=r["stamp_ns"]<hi],"after":[r for r in rows if r["stamp_ns"]>=hi]}
    m["period_validity"]={k:sum(r["valid"] for r in v)/len(v) if v else None for k,v in periods.items()}
    m["source_diagnostics"]={}
    for source in ("wheel","imu","flow"):
        sr=[r["sources"][source] for r in periods["fault"] if source in r["sources"]]
        if not sr:continue
        before=[r["sources"][source] for r in periods["before"] if source in r["sources"]]
        after=[r for r in periods["after"] if source in r["sources"]]
        first=next((r["stamp_ns"] for r in after if (r["sources"][source]["last_accepted_stamp_ns"] or 0)>=hi),None)
        m["source_diagnostics"][source]=dict(max_fault_adaptive_scale=max(x["adaptive_scale"] for x in sr),
            min_fault_trust=min(x["trust"] for x in sr),fault_innovation_rejections=sr[-1]["innovation_rejections"]-(before[-1]["innovation_rejections"] if before else 0),
            recovery_first_accept_ms=(first-hi)/1e6 if first is not None else None)
    invalid=next((r["stamp_ns"] for r in periods["fault"] if not r["valid"]),None)
    recovered=next((r["stamp_ns"] for r in periods["after"] if r["valid"]),None)
    m["first_invalid_ms"]=(invalid-lo)/1e6 if invalid is not None else None
    m["first_valid_after_ms"]=(recovered-hi)/1e6 if recovered is not None else None
    if meta["profile"]=="all_outage":
        mature=[r for r in periods["fault"] if r["stamp_ns"]>lo+1_000_000_000]
        if not mature or any(r["valid"] for r in mature):raise ValueError("false validity during all-source outage")
    return m
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--truth",type=Path,required=True);p.add_argument("--estimates",type=Path,required=True);p.add_argument("--fault",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    m=report(load(a.truth),load(a.estimates),json.loads(a.fault.read_text()))
    a.output.write_text(json.dumps(m,indent=2)+"\n")
    print("PLANAR_FAULT",json.dumps({k:m[k] for k in ("ate_rmse_m","period_validity","source_diagnostics","first_invalid_ms","first_valid_after_ms")}),flush=True)
