"""Matched anchor audit. Ground truth is used here only, not by producer."""
import argparse
import json
import math
from pathlib import Path
from evaluator import load,validate
from evaluate_bridge import ref_velocity,HORIZONS
from evaluate_bridge_pose import scores

VARIANTS=("baseline","corrected","verified")
def index(rows):
    d={(r["kind"],r["anchor_ns"],r["horizon_ns"]):r for r in rows}
    if len(d)!=len(rows):raise ValueError("duplicate")
    return d

def run(recording,results):
    truth=load(recording/"truth.jsonl");validate(truth,True);times=[r["stamp_ns"] for r in truth]
    maps={m:index(load(results/(m+".pose.jsonl"))) for m in VARIANTS}
    diag={(r["kind"],r["stamp_ns"]):r for r in load(results/"anchor-diagnostics.jsonl")}
    rows=[]
    for key,base in maps["baseline"].items():
        r=dict(base,baseline=base["bridge"],corrected=None,verified=None)
        for m in VARIANTS[1:]:
            other=maps[m].get(key)
            if other is not None:
                if any(other[k]!=base[k] for k in ("truth","wheel","wheel_gyro")):raise ValueError("mismatched support")
                r[m]=other["bridge"]
        d=diag[(key[0],key[1])]
        v=ref_velocity(truth,times,key[1])
        r["anchor_diag"]=d
        if v is not None:
            r["baseline_anchor_error_m_s"]=math.dist(v,(d["baseline_vx"],d["baseline_vy"]))
            if "corrected_vx" in d:r["corrected_anchor_error_m_s"]=math.dist(v,(d["corrected_vx"],d["corrected_vy"]))
        rows.append(r)
    for m in VARIANTS[1:]:
        if not maps[m].keys()<=maps["baseline"].keys():raise ValueError("changed anchor identity")
    worst=sorted((r for r in rows if r["kind"]=="rolling" and r["horizon_ns"]==2_000_000_000 and r["truth"] is not None and r["baseline"] is not None),
                 key=lambda r:math.dist(r["truth"][:2],r["baseline"][:2]),reverse=True)[:3]
    print("ANCHOR_OUTLIERS",json.dumps(worst,allow_nan=False),flush=True)
    return rows

def summarize(rows):
    result={}
    for kind in ("rolling","dropout"):
        result[kind]={}
        for h in HORIZONS:
            chosen=[r for r in rows if r["kind"]==kind and r["horizon_ns"]==h]
            item=dict(requested=len(chosen),all_support={m:scores(chosen,m) for m in (*VARIANTS,"wheel","wheel_gyro")})
            for m in VARIANTS[1:]:
                common=[r for r in chosen if r["truth"] is not None and r["baseline"] is not None and r[m] is not None]
                item[m+"_paired"]=dict(common=len(common),baseline=scores(common,"baseline"),candidate=scores(common,m))
            result[kind][str(h)]=item
    return result
def main():
    p=argparse.ArgumentParser()
    for k in ("recording","results","root","output"):p.add_argument("--"+k,type=Path,required=k=="output")
    a=p.parse_args()
    if a.root:
        from aggregate_bridge import CAPTURES
        data={n:load(a.root/f"anchor-ab-{n}"/"comparison.jsonl") for n in CAPTURES}
        result=dict(pooled=summarize([r for v in data.values() for r in v]),captures={n:summarize(v) for n,v in data.items()})
        print("ANCHOR_AB_POOLED",json.dumps(result["pooled"],allow_nan=False),flush=True)
    else:
        rows=run(a.recording,a.results)
        a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in rows))
        result=summarize(rows)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
