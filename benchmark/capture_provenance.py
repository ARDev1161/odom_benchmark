"""Record capture identity after a successful nominal route (never estimator input)."""
import argparse
import hashlib
import json
import os
import subprocess
from pathlib import Path
from routes import catalog
from matrix import stable_id
from capture_profile import evidence

def sha(path):
    with path.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def write(root,robot,world,route,seed,profile="nominal"):
    if robot not in ("turtlebot3","jackal","ridgeback","x500") or not 0<=seed<=100:
        raise ValueError("capture identity")
    c=catalog();geometry=c["routes"][world][route]
    r=root/"recording.json";meta=json.loads(r.read_text())
    if not meta.get("pass") or not meta.get("file_sha256"):raise ValueError("failed or untracked capture")
    if "seed" in meta and meta["seed"]!=seed:raise ValueError("seed mismatch")
    if robot in ("jackal","ridgeback") and meta.get("robot")!=robot:raise ValueError("robot mismatch")
    profile_hashes=evidence(root,meta,robot,profile,world)
    if robot!="x500":
        result=json.loads((root/"route-result.json").read_text())
        if meta.get("seed")!=seed or meta.get("route_mode") is not True or meta.get("completed") is not True or result.get("success") is not True or result.get("world")!=world or result.get("route")!=route:
            raise ValueError("ground route identity or completion mismatch")
    if robot=="x500":
        if not meta.get("transport",{}).get("continuous_imu_pass"):raise ValueError("X500 integrity")
        if any(meta.get("flight",{}).get(k)!=v for k,v in (("seed",seed),("world",world),("route",route))):raise ValueError("X500 flight identity mismatch")
    for name,expected in meta["file_sha256"].items():
        f=(root/name).resolve()
        if not f.is_relative_to(root.resolve()) or sha(f)!=expected:raise ValueError("capture hash mismatch: "+name)
    p=dict(schema=1,robot=robot,world=world,route=route,seed=seed,profile=profile,
           route_revision=stable_id(dict(frame=c["frame"],geometry=geometry)),
           route_catalog_sha256=sha(Path(__file__).with_name("routes.json")),
           source_commit=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
           github_run_id=os.environ.get("GITHUB_RUN_ID"),github_run_attempt=os.environ.get("GITHUB_RUN_ATTEMPT"),
           recording_report_sha256=sha(r),recorded_file_sha256=meta["file_sha256"])
    if profile_hashes:p["profile_file_sha256"]=profile_hashes
    (root/"capture-provenance.json").write_text(json.dumps(p,indent=2)+"\n")
    print("M11_CAPTURE_PROVENANCE",json.dumps({k:v for k,v in p.items() if k!="recorded_file_sha256"}),flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--root",type=Path,required=True)
    for k in ("robot","world","route"):p.add_argument("--"+k,required=True)
    p.add_argument("--seed",type=int,required=True);p.add_argument("--profile",choices=("nominal","downward_camera"),default="nominal");a=p.parse_args()
    write(a.root,a.robot,a.world,a.route,a.seed,a.profile)
if __name__=="__main__":main()
