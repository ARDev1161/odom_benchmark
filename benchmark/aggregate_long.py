"""Fail-closed aggregation across complete route x filter x mask x profile matrix."""
import argparse
import csv
import json
import statistics
from pathlib import Path
from routes import catalog
def collect(root,full):
    expected={f"{w}/{r}" for w,rs in catalog()["routes"].items() for r in rs} if full else {"calibration_arena/cross_loop"}
    rows=[];seen=set()
    for meta in sorted(root.rglob("dataset.json")):
        d=json.loads(meta.read_text());route=d["route"];seed=d["seed"]
        if route not in expected or route in seen:raise ValueError("unexpected or duplicate route")
        seen.add(route)
        for backend in ("mherb.ekf","mherb.ukf"):
            for mask in ("all","wheel","imu","none"):
                for profile in ("strict","nonholonomic"):
                    stem=meta.parent/f"{backend}_{mask}_{profile}"
                    s=json.loads(Path(str(stem)+".summary.json").read_text())
                    m=json.loads(Path(str(stem)+".metrics.json").read_text())
                    if (s["backend"],s["mask"],s["profile"])!=(backend,mask,profile):raise ValueError("wrong result identity")
                    rows.append(dict(route=route,seed=seed,backend=backend,mask=mask,profile=profile,travel_m=d["travel_m"],ate_rmse_m=m["ate_rmse_m"],max_error_m=m["max_error_m"],endpoint_error_m=m["endpoint_error_m"],valid_fraction=m["valid_fraction"],rpe_1s_m=m["rpe_by_horizon_s"]["1"]["translation_rmse_m"],rpe_10s_m=m["rpe_by_horizon_s"]["10"]["translation_rmse_m"],rpe_30s_m=m["rpe_by_horizon_s"]["30"]["translation_rmse_m"],wall_ms=s["replay_wall_ms_including_io"],rss_kib=s["peak_rss_kib"]))
    if seen!=expected or len(rows)!=16*len(expected):raise ValueError("incomplete matrix")
    if len({x["seed"] for x in rows})!=1:raise ValueError("mixed seeds")
    groups=[]
    for backend in ("mherb.ekf","mherb.ukf"):
        for mask in ("all","wheel","imu","none"):
            for profile in ("strict","nonholonomic"):
                r=[x for x in rows if (x["backend"],x["mask"],x["profile"])==(backend,mask,profile)]
                v=[x["ate_rmse_m"] for x in r if x["ate_rmse_m"] is not None]
                groups.append(dict(backend=backend,mask=mask,profile=profile,routes=len(r),routes_with_ate=len(v),median_ate_m=statistics.median(v) if v else None,mean_valid_fraction=statistics.fmean(x["valid_fraction"] for x in r)))
    return rows,groups
def main():
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--full",action="store_true");a=p.parse_args()
    rows,groups=collect(a.root,a.full);a.output.mkdir(parents=True,exist_ok=True)
    with (a.output/"per-route.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (a.output/"summary.json").write_text(json.dumps({"evaluation_count":len(rows),"groups":groups},indent=2)+"\n")
    print("LONG_ROUTE_MATRIX_COMPLETE",len(rows),json.dumps(groups),flush=True)
if __name__=="__main__":main()
