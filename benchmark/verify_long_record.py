"""Verify recorded bag identity, route ID and dataset file hashes before replay."""
import argparse
import hashlib
import json
from pathlib import Path
from routes import catalog,length
def verify(root,expected_route,seed,expected_mcap=None):
    rec=json.loads((root/"recording.json").read_text())
    result=json.loads((root/"route-result.json").read_text())
    world,name=expected_route.split("/",1);points=catalog()["routes"][world][name]["points"]
    if not rec["pass"] or not rec["route_mode"] or rec["seed"]!=seed or not result["success"]:
        raise ValueError("recording failed or wrong seed")
    if (result["world"],result["route"])!=(world,name) or abs(result["planned_length_m"]-length(points))>1e-6:
        raise ValueError("wrong route or geometry")
    if not .90*length(points)<=rec["travel_m"]<=1.35*length(points):raise ValueError("route travel mismatch")
    if len(result["segments"])!=len(points)-1 or any(s["error_m"]>.35 or s["goal"]!=p for s,p in zip(result["segments"],points[1:])):
        raise ValueError("waypoint not completed")
    hashes=rec["file_sha256"]
    if not hashes or not {"truth.jsonl","sensors/metadata.yaml","sensors/sensors_0.mcap"}<=set(hashes):
        raise ValueError("missing required hashes")
    if expected_mcap and hashes["sensors/sensors_0.mcap"]!=expected_mcap:raise ValueError("wrong pinned MCAP")
    for p,h in hashes.items():
        f=(root/p).resolve()
        if not f.is_relative_to(root.resolve()):raise ValueError("invalid data path")
        with f.open("rb") as stream:
            if hashlib.file_digest(stream,"sha256").hexdigest()!=h:raise ValueError("hash mismatch "+p)
    return {"route":expected_route,"seed":seed,"travel_m":rec["travel_m"],"file_sha256":hashes}
def main():
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True);p.add_argument("--route",required=True);p.add_argument("--seed",type=int,required=True);p.add_argument("--expected-mcap");p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();r=verify(a.root,a.route,a.seed,a.expected_mcap);a.output.write_text(json.dumps(r,indent=2)+"\n");print("VERIFIED_LONG_RECORD",json.dumps(r),flush=True)
if __name__=="__main__":main()
