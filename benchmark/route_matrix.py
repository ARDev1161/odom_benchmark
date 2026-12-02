"""M11 route-aware inventory and evaluation plan. Plans never imply measured success."""
import argparse
import json
from pathlib import Path
from matrix import masks,stable_id
from routes import catalog

# Profiles refer to *observed* sensor types in passing recorder configurations.
# A producer, particularly a second lidar or GNSS, is not necessarily replay-ready.
PROFILES={
    "turtlebot3": {"nominal": {"wheel":["encoder"],"imu":["imu"],"rf2o":["lidar"]},
                   "downward_camera": {"wheel":["encoder"],"imu":["imu"],"rf2o":["lidar"],"flow":["down_camera"]}},
    "jackal":{"nominal":{"wheel":["encoder"],"imu":["imu"],"rf2o":["lidar"],"gnss":["gnss"]}},
    "ridgeback":{"nominal":{"wheel":["encoder"],"imu":["imu"],"rf2o_a":["lidar_a"],"rf2o_b":["lidar_b"]}},
    "x500":{"nominal":{"imu":["imu"],"gnss":["gnss"]}},
}

DEFERRED_PHYSICAL = frozenset({"gnss"})  # owner decision: TODO, not a failed sensor

def build(routes,seeds,mode="exhaustive",variants=False,include_deferred=False):
    if not 1<=seeds<=100 or mode not in ("exhaustive","smoke"):raise ValueError("plan arguments")
    if len(routes["routes"])!=4 or any(not 2<=len(v)<=4 for v in routes["routes"].values()):
        raise ValueError("common route coverage")
    records=[];evaluations=[]
    for robot,profiles in sorted(PROFILES.items()):
        for profile,sources in sorted(profiles.items()):
            if profile!="nominal" and not variants:continue
            active={k:v for k,v in sources.items() if include_deferred or DEFERRED_PHYSICAL.isdisjoint(v)}
            physical=sorted({p for lineage in active.values() for p in lineage})
            for world,items in sorted(routes["routes"].items()):
                for route,geometry in sorted(items.items()):
                    for seed in range(seeds):
                        r=dict(robot=robot,profile=profile,world=world,route=route,seed=seed,
                               route_revision=stable_id(dict(frame=routes["frame"],geometry=geometry)),
                               scenario="nominal")
                        r["dataset_id"]=stable_id(r)
                        records.append(r)
                        for mask in masks(physical,mode):
                            enabled=sorted(s for s,p in active.items() if set(p)<=set(mask))
                            e=dict(dataset_id=r["dataset_id"],physical_enabled=mask,enabled=enabled,
                                   compatibility="pending_explicit_backend_validation")
                            e["evaluation_id"]=stable_id(e)
                            evaluations.append(e)
    return dict(schema=2,status="planned_only",recordings=records,evaluations=evaluations,
                deferred_physical_sources=sorted(DEFERRED_PHYSICAL) if not include_deferred else [],
                include_deferred=include_deferred,
                notes=["No assumed replay support or measured success.",
                       "Profiles reflect observed recorder sensor types; verify topic lineage per capture.",
                       "Additional sensor instances and quadruped require separate verified profiles."])

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--seeds",type=int,default=5)
    p.add_argument("--mode",choices=("smoke","exhaustive"),default="exhaustive")
    p.add_argument("--include-variants",action="store_true")
    p.add_argument("--include-deferred",action="store_true",help="Historical/explicit GNSS research only; not the active M11 acceptance plan")
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();result=build(catalog(),a.seeds,a.mode,a.include_variants,a.include_deferred)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print(f"{len(result['recordings'])} planned recordings; {len(result['evaluations'])} physical masks; not measured")
if __name__=="__main__":main()
