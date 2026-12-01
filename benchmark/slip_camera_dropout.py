"""Matched replay ablation of camera during commanded start/brake/turn phases.
Does not change physics and is distinct from physical contact treatment.
"""
import argparse
import csv
import json
from pathlib import Path
def main():
    p=argparse.ArgumentParser();p.add_argument("--raw",type=Path,required=True);p.add_argument("--commands",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    commands={r["phase"]:r["stamp_ns"] for r in json.loads(a.commands.read_text())}
    lo,hi=commands["start"],commands["stop"]
    count=0
    with a.raw.open() as src,a.output.open("w") as dst:
        reader=csv.reader(src);writer=csv.writer(dst,lineterminator="\n")
        header=next(reader)
        if header!=["stamp_ns","kind","v0","v1"]:raise ValueError("header")
        writer.writerow(header)
        for r in reader:
            if r[1]=="flow" and lo<=int(r[0])<hi:count+=1;continue
            writer.writerow(r)
    if count==0:raise ValueError("no camera observations removed")
    a.output.with_suffix(".fault.json").write_text(json.dumps(dict(profile="flow_outage_maneuvers",start_ns=lo,end_ns=hi,affected={"flow":count},truth_input=False),indent=2)+"\n")
if __name__=="__main__":main()
