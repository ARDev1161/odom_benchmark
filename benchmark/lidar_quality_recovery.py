"""Exploratory, causal RF2O quality policy, not production calibration.
Frozen from seed-0 survey before inspecting seed-1 results.
A poor or missing pair immediately quarantines that physical source.
Three consecutive strong pairs are required to resume; no history replay.
"""
import csv
import json
import math
from pathlib import Path
from collections import Counter
from export_clearpath_scans import sha

POLICY=dict(reject_p90_m=.05,reject_support=.75,recover_p90_m=.025,recover_support=.85,
            recovery_pairs=3,max_pair_end_gap_ns=500_000_000)


class Gate:
    def __init__(self):
        self.blocked=False;self.good=0;self.last=0;self.since=None
        self.transitions=[];self.count=Counter()

    def step(self,q):
        t=q["end_ns"]
        if t<=self.last:raise ValueError("quality timestamp order")
        missing=self.last and t-self.last>POLICY["max_pair_end_gap_ns"]
        self.last=t
        p,s=q.get("registration_p90_m"),q.get("registration_support")
        valid=q["status"]=="ok" and p is not None and s is not None
        if valid and (not math.isfinite(p) or not math.isfinite(s) or p<0 or not 0<=s<=1):
            raise ValueError("invalid quality")
        poor=not valid or p>POLICY["reject_p90_m"] or s<POLICY["reject_support"]
        strong=valid and p<=POLICY["recover_p90_m"] and s>=POLICY["recover_support"]
        if poor or missing:
            if not self.blocked:
                self.blocked=True;self.since=t
                self.transitions.append(dict(stamp_ns=t,state="quarantined",reason="gap" if missing else "quality"))
            self.good=0
            reason="producer_or_missing" if not valid else ("gap" if missing else "poor_quality")
        elif self.blocked:
            self.good=self.good+1 if strong else 0
            if self.good>=POLICY["recovery_pairs"]:
                self.blocked=False;self.good=0
                self.transitions.append(dict(stamp_ns=t,state="recovered",duration_ns=t-self.since))
                self.since=None;reason="admitted"
            else:reason="recovering"
        else:reason="admitted"
        self.count[reason]+=1
        return reason=="admitted",reason


def filter_events(events,quality,out):
    manifest=json.loads((events/"events.json").read_text())
    qm=json.loads((quality/"quality-manifest.json").read_text())
    if manifest["robot"]!=qm["robot"] or manifest["seed"]!=qm["seed"] or manifest["pair_manifest_sha256"]!=qm["pair_manifest_sha256"]:
        raise ValueError("quality/event lineage")
    if sha(events/"events.csv")!=manifest["events_sha256"]:raise ValueError("event hash")
    ids={k for k,v in manifest["sources"].items() if v["model"]=="lidar_twist_se2"}
    if ids!=set(qm["sources"]):raise ValueError("quality source identity")
    reports={};decisions={}
    out.mkdir(parents=True,exist_ok=True)
    for k in sorted(ids):
        src=qm["sources"][k];f=quality/src["file"]
        if src["physical_id"]!=manifest["sources"][k]["physical_id"] or sha(f)!=src["sha256"]:
            raise ValueError("quality source hash")
        gate=Gate();rows={}
        with f.open() as stream,(out/(k+"-decisions.jsonl")).open("w") as dst:
            for line in stream:
                q=json.loads(line);key=(q["start_ns"],q["end_ns"])
                if key[0]>=key[1] or key in rows:raise ValueError("pair identity")
                keep,reason=gate.step(q)
                if q["status"]=="ok":rows[key]=keep
                dst.write(json.dumps(dict(start_ns=key[0],end_ns=key[1],status=q["status"],admitted=keep,reason=reason))+"\n")
        if sum(gate.count.values())!=src["count"]:raise ValueError("quality count")
        decisions[k]=rows
        reports[k]=dict(counts=dict(gate.count),transitions=gate.transitions,terminal_quarantined=gate.blocked,
                        decision_sha256=sha(out/(k+"-decisions.jsonl")))
    counts=Counter();seen=Counter()
    with (events/"events.csv").open() as f,(out/"events.csv").open("w",newline="") as dst:
        reader=csv.DictReader(f);writer=csv.DictWriter(dst,fieldnames=reader.fieldnames,lineterminator="\n");writer.writeheader()
        for row in reader:
            k=row["source"];seen[k]+=1
            if k in decisions:
                key=(int(row["start_ns"]),int(row["stamp_ns"]))
                if key not in decisions[k]:raise ValueError("missing/duplicate accepted pair")
                if not decisions[k].pop(key):continue
            writer.writerow(row);counts[k]+=1
    if dict(seen)!=manifest["counts"] or any(decisions.values()):raise ValueError("event coverage")
    if any(counts[k]!=seen[k] for k in seen if k not in ids):raise ValueError("non-lidar stream changed")
    report=dict(**manifest)
    report.update(counts=dict(counts),events_sha256=sha(out/"events.csv"),
                  original_events_sha256=manifest["events_sha256"],quality_manifest_sha256=sha(quality/"quality-manifest.json"),
                  policy=POLICY,gate_reports=reports,production_admitted=False)
    (out/"events.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report
