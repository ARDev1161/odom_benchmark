"""Evaluator only: paired velocity error at fixed anchor horizons.
Central truth difference is evaluation, never online input.
"""
import argparse,bisect,csv,json,math
from pathlib import Path
from evaluator import load,validate,interpolate,yaw
HORIZONS=(100000000,250000000,500000000,1000000000,2000000000)
def ref_velocity(rows,times,t):
    lo,hi=t-20_000_000,t+20_000_000
    a=interpolate(rows,times,lo,60_000_000);b=interpolate(rows,times,hi,60_000_000)
    center=interpolate(rows,times,t,60_000_000)
    if a is None or b is None or center is None:return None
    h=yaw(center["quat_xyzw"]);c,s=math.cos(h),math.sin(h)
    x,y=((b["xyz"][i]-a["xyz"][i])/.04 for i in (0,1))
    return c*x+s*y,-s*x+c*y
def wheel_velocity(rows,times,t):
    i=bisect.bisect_left(times,t)
    if i<len(times) and times[i]==t:return rows[i][1],0.
    if not 0<i<len(times) or times[i]-times[i-1]>60_000_000:return None
    u=(t-times[i-1])/(times[i]-times[i-1])
    return (1-u)*rows[i-1][1]+u*rows[i][1],0.
def summarize(rows):
    paired=[r for r in rows if r["valid"] and r["reference"] is not None and r["wheel"] is not None]
    rmse=lambda x:math.sqrt(sum(v*v for v in x)/len(x)) if x else None
    result=dict(requested=len(rows),valid=sum(r["valid"] for r in rows),matched=len(paired),
                available_fraction=sum(r["valid"] for r in rows)/len(rows) if rows else None)
    for name in ("bridge","wheel","hold"):
        errors=[(r[name][0]-r["reference"][0],r[name][1]-r["reference"][1]) for r in paired]
        result[name+"_vx_rmse_m_s"]=rmse([v[0] for v in errors])
        result[name+"_vy_rmse_m_s"]=rmse([v[1] for v in errors])
        result[name+"_vector_rmse_m_s"]=rmse([math.hypot(*v) for v in errors])
    result["budget_exceeded"]=sum(math.dist(r["bridge"],r["reference"])>r["error_budget_m_s"] for r in paired)
    return result
def main():
    p=argparse.ArgumentParser();p.add_argument("--truth",type=Path,required=True);p.add_argument("--raw",type=Path,required=True);p.add_argument("--predictions",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    truth=load(a.truth);validate(truth,True);times=[r["stamp_ns"] for r in truth]
    wheel=[]
    with a.raw.open() as f:
        for r in csv.DictReader(f):
            if r["kind"]=="wheel":wheel.append((int(r["stamp_ns"]),.5*.033*(float(r["v0"])+float(r["v1"]))))
    wt=[x[0] for x in wheel]
    if any(b<=a for a,b in zip(wt,wt[1:])):raise ValueError("wheel order")
    rows=load(a.predictions);keys=set()
    for r in rows:
        key=(r["kind"],r["anchor_ns"],r["horizon_ns"])
        if key in keys or r["horizon_ns"] not in HORIZONS or r["stamp_ns"]!=r["anchor_ns"]+r["horizon_ns"]:raise ValueError("prediction identity")
        keys.add(key)
        if r["valid"]:
            if not r["stamp_ns"]<=r["available_ns"]<=r["stamp_ns"]+20_000_000 or not all(math.isfinite(r[k]) for k in ("vx","vy","error_budget_m_s")):raise ValueError("invalid causal prediction")
            r["bridge"]=[r["vx"],r["vy"]]
        t=r["stamp_ns"]
        r["reference"]=ref_velocity(truth,times,t);r["wheel"]=wheel_velocity(wheel,wt,t)
        r["hold"]=[r["anchor_vx"],r["anchor_vy"]]
    result={k:{str(h):summarize([r for r in rows if r["kind"]==k and r["horizon_ns"]==h]) for h in HORIZONS} for k in ("rolling","dropout")}
    if not any(x["matched"] for x in result["rolling"].values()):raise ValueError("no measured rolling comparison")
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
    print("BRIDGE_EVAL",json.dumps(result),flush=True)
if __name__=="__main__":main()
