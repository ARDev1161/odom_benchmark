"""Evaluator-only quality survey; no threshold chosen from these data."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np
from evaluator import load,validate,interpolate,yaw
from export_clearpath_scans import sha
from clearpath_rf2o_pairs import truth_delta,wrap

# Predeclared diagnostic labels, NOT production limits.
POSITION_ERROR_M=.05
YAW_ERROR_RAD=.05

def auc(good,bad):
    # Mann-Whitney U with ties. Larger risk score predicts a bad pair.
    if not good or not bad:return None
    data=sorted([(x,0) for x in good]+[(x,1) for x in bad])
    rank_sum=0.;i=0
    while i<len(data):
        j=i+1
        while j<len(data) and data[j][0]==data[i][0]:j+=1
        rank_sum+=(i+1+j)/2*sum(y for _,y in data[i:j])
        i=j
    return (rank_sum-len(bad)*(len(bad)+1)/2)/(len(good)*len(bad))


def risks(row):
    result={}
    for key in ("valid_fraction","normal_fraction","translation_min_eigen","translation_condition_ratio","se2_min_eigen","se2_condition_ratio"):
        vals=[row[k][key] for k in ("first","second")]
        result[key]=-min(vals) if all(v is not None for v in vals) else None
    for k in ("registration_median_m","registration_p90_m"):
        result[k]=row.get(k)
    v=row.get("registration_support")
    result["registration_support"]=-v if v is not None else None
    return result


def evaluate(root,pairs,quality,out):
    rec=json.loads((root/"recording.json").read_text())
    m=json.loads((pairs/"base-pairs.json").read_text())
    s=json.loads((pairs/"scan-sources.json").read_text())
    q=json.loads((quality/"quality-manifest.json").read_text())
    if sha(root/"recording.json")!=s["recording_sha256"] or sha(pairs/"scan-sources.json")!=m["scan_manifest_sha256"] or sha(pairs/"base-pairs.json")!=q["pair_manifest_sha256"]:
        raise ValueError("lineage")
    if sha(root/"truth.jsonl")!=rec["file_sha256"]["truth.jsonl"]:raise ValueError("truth hash")
    truth=load(root/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    results={}
    for frame,src in q["sources"].items():
        f=quality/src["file"];p=m["sources"][frame];b=pairs/p["base_pairs_file"]
        if sha(f)!=src["sha256"] or sha(b)!=p["base_pairs_sha256"]:raise ValueError("quality/base pair hash")
        good={};bad={};missing=0;count=0;bad_count=0;rejected=0;unsupported=0
        with b.open() as bf,f.open() as qf:
            for r,line in zip(csv.DictReader(bf),qf,strict=True):
                v=json.loads(line);a,z=int(r["start_ns"]),int(r["end_ns"])
                if (a,z,r["status"])!=(v["start_ns"],v["end_ns"],v["status"]):raise ValueError("pair identity")
                if r["status"]!="ok":rejected+=1;continue
                A=interpolate(truth,times,a,100_000_000);B=interpolate(truth,times,z,100_000_000)
                if A is None or B is None:unsupported+=1;continue
                ref=truth_delta(A,B)
                err=math.hypot(float(r["dx"])-ref[0],float(r["dy"])-ref[1])
                angle=abs(wrap(float(r["dyaw"])-ref[2]))
                label=err>POSITION_ERROR_M or angle>YAW_ERROR_RAD
                count+=1;bad_count+=label
                for key,value in risks(v).items():
                    if value is None:missing+=1;continue
                    (bad if label else good).setdefault(key,[]).append(value)
        stats={}
        for key in sorted(good.keys()|bad.keys()):
            G=good.get(key,[]);D=bad.get(key,[])
            stats[key]=dict(auc=auc(G,D),good_count=len(G),bad_count=len(D),
                            good_risk_median=float(np.median(G)) if G else None,
                            bad_risk_median=float(np.median(D)) if D else None)
        results[frame]=dict(matched=count,bad_pairs=bad_count,producer_rejected=rejected,
                            unsupported_truth=unsupported,missing_feature_values=missing,features=stats)
    report=dict(robot=rec["robot"],seed=rec["seed"],labels=dict(position_error_m=POSITION_ERROR_M,yaw_error_rad=YAW_ERROR_RAD),
                sources=results,calibrated=False,production_gate=False,
                truth_reference="Gazebo model pose treated as base; provisional convention")
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("RF2O_QUALITY_SURVEY",json.dumps(report,allow_nan=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    for a in ("recording","pairs","quality","output"):p.add_argument("--"+a,type=Path,required=True)
    a=p.parse_args();evaluate(a.recording,a.pairs,a.quality,a.output)
