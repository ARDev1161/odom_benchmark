"""Extract causal monitor evidence ONLY from non-evaluator windows.jsonl.
Reject reference/command-derived rows; invalid windows resolve at the bounded
20 ms bracket deadline, not before the missing data could be known.
"""
import argparse,csv,json
from pathlib import Path
def main():
    p=argparse.ArgumentParser();p.add_argument("--windows",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--attitude",choices=("ahrs","gyro_coast"),required=True);a=p.parse_args()
    rows=[json.loads(l) for l in a.windows.read_text().splitlines()]
    last=None
    with a.output.open("w") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow(["start_ns","end_ns","available_ns","valid","longitudinal","lateral","yaw","long_disagree","lat_disagree","yaw_disagree","lateral_risk"])
        for r in rows:
            if "reference" in r or "phase" in r:raise ValueError("evaluator data cannot be monitor input")
            lo,hi=r["start_ns"],r["stamp_ns"]
            available=r["available_ns"] if r["valid"] else hi+20_000_000
            if not lo<hi<=available<=hi+20_000_000 or (last is not None and lo<=last):raise ValueError("window order")
            last=hi
            v=r[a.attitude] if r["valid"] else None
            if v:
                w.writerow([lo,hi,available,1,v["longitudinal"],v["lateral"],v["yaw"],int(v["longitudinal_disagreement"]),int(v["lateral_disagreement"]),int(v["angular_disagreement"]),v["lateral_risk"]])
            else:w.writerow([lo,hi,available,0,0,0,0,0,0,0,1])
if __name__=="__main__":main()
