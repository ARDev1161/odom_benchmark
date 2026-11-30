"""Verify actual recording coverage; no estimator accuracy claim."""
import argparse
import json
from pathlib import Path
from worlds import NAMES

def collect(root):
    records=[]
    for name in NAMES:
        path=root/name/"recording.json"
        report=json.loads(path.read_text())
        if not report["pass"] or not report["file_sha256"]:
            raise ValueError(f"incomplete actual recording: {name}")
        records.append(dict(world=name,**report))
    return {"robot":"turtlebot3","recordings":records,"all_four_worlds":True}

def main():
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    result=collect(a.root);a.output.write_text(json.dumps(result,indent=2)+"\n")
    print("TURTLEBOT3_ALL_FOUR_WORLDS_RECORDING_PASS",flush=True)
if __name__=="__main__":main()
