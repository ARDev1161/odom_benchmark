"""Evaluator-only position integrity metrics. Never feed these into fusion.

A valid estimator output is not necessarily accurate. Thresholds in this
report are exploratory evaluation levels, not calibrated protection levels
or application safety limits. Use the same captured reference grid for masks.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
from evaluator import load, validate, interpolate, errors
from capture_acceptance import sha

MAX_AGE_NS = 100_000_000
LEVELS_M = (.5, 1., 2., 5., 10.)
RECOVERY_NS = 5_000_000_000


def observations(truth, estimates, space):
    validate(truth, True)
    validate(estimates)
    times=[r["stamp_ns"] for r in truth]
    etimes=[r["stamp_ns"] for r in estimates]
    # Evaluate the position error at each estimate's own stamp, never compare
    # a stale pose to the robot's current pose as if it were simultaneous.
    error=[]
    for row in estimates:
        ref=interpolate(truth,times,row["stamp_ns"],MAX_AGE_NS) if row["valid"] else None
        error.append(errors(row,ref,space)[0] if ref is not None else None)
    for t in times:
        i=bisect.bisect_right(etimes,t)-1
        if i<0 or t-etimes[i]>MAX_AGE_NS:
            yield t,"missing",None
        elif not estimates[i]["valid"]:
            yield t,"invalid",None
        elif error[i] is None:
            yield t,"reference_unavailable",None
        else:
            yield t,"matched_valid",error[i]


def segment(rows):
    n=len(rows)
    counts={k:sum(s==k for _,s,_ in rows) for k in ("missing","invalid","reference_unavailable","matched_valid")}
    e=[v for _,s,v in rows if s=="matched_valid"]
    # Fractions use all reference ticks, including missing and invalid.
    return dict(reference_ticks=n,counts=counts,matched_valid_fraction=len(e)/n if n else None,
                max_error_m=max(e,default=None),
                rmse_m=math.sqrt(math.fsum(v*v for v in e)/len(e)) if e else None,
                thresholds=[dict(error_limit_m=k,
                    valid_within_fraction=sum(v<=k for v in e)/n if n else None,
                    valid_exceeding_fraction=sum(v>k for v in e)/n if n else None,
                    exceeding_given_matched_valid=sum(v>k for v in e)/len(e) if e else None)
                    for k in LEVELS_M])


def recovery(rows, fault_end, limit, duration_ns=RECOVERY_NS):
    # Confirmation time is when a full contiguous qualifying window has
    # elapsed, not the first good sample. No bridging missing reference ticks.
    start=last=None
    for t,s,e in rows:
        if t<fault_end:continue
        if s!="matched_valid" or e>limit:
            start=last=None
            continue
        if start is None or (last is not None and t-last>MAX_AGE_NS):start=t
        last=t
        if t-start>=duration_ns:
            return dict(window_start_ns=start,confirmed_ns=t,
                        recovery_confirmation_s=(t-fault_end)/1e9)
    return dict(window_start_ns=None,confirmed_ns=None,recovery_confirmation_s=None)


def evaluate_integrity(truth,estimates,start,end,space):
    if type(start) is not int or type(end) is not int or not 0<start<end:
        raise ValueError("invalid fault window")
    rows=list(observations(truth,estimates,space))
    parts=dict(before=[r for r in rows if r[0]<start],
               during=[r for r in rows if start<=r[0]<end],
               after=[r for r in rows if r[0]>=end])
    if not all(parts.values()):raise ValueError("fault window unsupported by reference")
    return dict(fault_start_ns=start,fault_end_ns=end,space=space,
                all=segment(rows),phases={k:segment(v) for k,v in parts.items()},
                recovery=[dict(error_limit_m=k,**recovery(parts["after"],end,k)) for k in LEVELS_M],
                recovery_confirmation_window_ns=RECOVERY_NS,max_estimate_age_ns=MAX_AGE_NS,
                scope="offline_truth_only_not_online_integrity")


def safe_child(root,name):
    p=(root/name).resolve()
    if not p.is_relative_to(root.resolve()) or not p.is_file():
        raise ValueError("missing or escaping artifact path")
    return p


def run(root,out):
    # The source workflow deleted sensor bags after replay; never re-admit a
    # capture from this derived artifact. Bind the evaluator-only truth to the
    # original accepted manifest and recording report.
    results=[]
    for route in sorted(root.glob("route-*")):
        if not route.is_dir():continue
        capture=route/"recording"; replay=route/"replay"
        report=json.loads((replay/"report.json").read_text())
        accepted=json.loads((replay/"accepted-capture.json").read_text())
        rec=json.loads((capture/"recording.json").read_text())
        if report["capture_id"]!=accepted["capture_id"] or report["source_commit"]!=accepted["source_commit"]:
            raise ValueError("replay/accepted identity")
        if any(report[k]!=accepted[k] for k in ("robot","seed","world","route")):
            raise ValueError("route identity")
        truth_path=capture/"truth.jsonl"
        if sha(capture/"recording.json")!=accepted["recording_report_sha256"] or sha(truth_path)!=rec["file_sha256"]["truth.jsonl"] or accepted["file_sha256"]!=rec["file_sha256"]:
            raise ValueError("truth provenance")
        if report["case_count"]!=len(report["results"]):raise ValueError("case count")
        truth=load(truth_path)
        seen=set()
        for case in report["results"]:
            key=(case["profile"],case["mask"])
            if key in seen:raise ValueError("duplicate replay case")
            seen.add(key)
            p=safe_child(replay,case["estimate"])
            m=evaluate_integrity(truth,load(p),report["fault_start_ns"],report["fault_end_ns"],"se3")
            results.append(dict(world=report["world"],route=report["route"],seed=report["seed"],profile=key[0],
                                mask=key[1],capture_id=accepted["capture_id"],estimate_sha256=sha(p),
                                source_metrics=case["metrics"],integrity=m))
    if not results:raise ValueError("no replay results")
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(dict(schema=1,case_count=len(results),results=results,production_admitted=False),indent=2,allow_nan=False)+"\n")
    summary=[]
    for r in results:
        if r["mask"] not in ("all","all_ungated"):continue
        a=r["integrity"]["phases"]["after"]
        k=next(x for x in a["thresholds"] if x["error_limit_m"]==2.)
        recovery2=next(x for x in r["integrity"]["recovery"] if x["error_limit_m"]==2.)
        summary.append(dict(world=r["world"],route=r["route"],profile=r["profile"],mask=r["mask"],
                            post_fault_valid_fraction=a["matched_valid_fraction"],
                            post_fault_valid_over_2m_fraction=k["valid_exceeding_fraction"],
                            post_fault_max_error_m=a["max_error_m"],
                            recovery_2m_confirmation_s=recovery2["recovery_confirmation_s"]))
    print("M11_REPLAY_INTEGRITY",json.dumps(dict(case_count=len(results),cases=summary),allow_nan=False),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();run(a.root,a.output)
