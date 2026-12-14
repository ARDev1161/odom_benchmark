"""Offline optimistic compute-work ablation on archived RF2O outputs."""
import argparse
from bisect import bisect_left
from hashlib import sha256
from itertools import groupby
import json
from pathlib import Path
from zipfile import ZipFile

from ridgeback_native_cadence import ARCHIVES, LIDARS, read_native, residual_rows, unpack
from ridgeback_lateral_disagreement import NS, read_events
from ridgeback_frozen_contact import associate, labels_from_capture
from ridgeback_disagreement_holdout import THRESHOLD_MPS
from ridgeback_cadence_limits import episodes_from

ACTIVE_NS=200_000_000
CONFIRM_NS=100_000_000
RF2O="997c5ea54d1db0e815a84177fba25f05e8502319"
BENCH="75a2ef635a6eb4f70814016fa3235bc6a4d62314"
NATIVE_FILES = {
  "nominal":"4b89db421b6446c88cfa435a49ba558203ab041f9c9d3738da0a6cf1eb3d9c15",
  "low_mu":"d47319027b1cb3cb1ea42a668aafb90ab2ae59cead5c76ede67956e597f11028",
}

def selected(primary,secondary):
    triggers=[t for t,_,_,r in primary if r is not None and abs(r)>THRESHOLD_MPS]
    out=[]
    for _,start,_,_ in secondary:
        i=bisect_left(triggers,start)-1
        out.append(i>=0 and start-triggers[i]<ACTIVE_NS)
    return out

def select(primary,secondary):
    return [(t,a,b,r if keep else None)
            for (t,a,b,r),keep in zip(secondary,selected(primary,secondary),strict=True)]

def alarms(sources,floor):
    joined=sorted((now,s,v if on else None)
                 for s,rows in enumerate(sources)
                 for now,_,_,v,on in associate(rows,floor))
    latest=[None]*len(sources)
    either=[]; both=[]
    for now,group in groupby(joined,key=lambda x:x[0]):
        fired=False
        for _,s,alarm in group:
            latest[s]=None if alarm is None else (now,1 if alarm>0 else -1)
            fired|=alarm is not None
        if fired:
            either.append(now)
            if all(v is not None and now-v[0]<=CONFIRM_NS for v in latest) and len({v[1] for v in latest})==1:
                both.append(now)
    return either,both

def digest(p):
    return sha256(p.read_bytes()).hexdigest()

def checked_archive(path,pin,out):
    if digest(path)!=pin:raise ValueError("native result archive differs from verified digest")
    with ZipFile(path) as z:
        if z.testzip():raise ValueError("invalid RF2O archive CRC")
        z.extractall(out)
    for line in (out/"SHA256SUMS").read_text().splitlines():
        h,key=line.split()
        if digest(out/key)!=h:raise ValueError("native archive member digest mismatch")

def audit(surface,capture,producer,out):
    checked=out/"measured"
    checked.mkdir(parents=True)
    checked_archive(producer,NATIVE_FILES[surface],checked)
    root=out/"fixture"
    root.mkdir()
    unpack(surface,capture,root)
    if (checked/"benchmark-sha.txt").read_text().strip()!=BENCH or (checked/"rf2o-sha.txt").read_text().strip()!=RF2O:
        raise ValueError("native producer revision mismatch")
    rec=json.loads((root/"recording/recording.json").read_text())
    anchor,end=rec["motion_start_ns"],rec["motion_end_ns"]
    start,floor=anchor+32*NS,anchor+30*NS
    if (end-start)!=10*NS or rec.get("command_prelude_s")!=32:
        raise ValueError("wrong capture maneuver window")
    wheels,_,clocks=read_events((root/"events/events.csv").read_text())
    orig=json.loads((root/"scan-sources.json").read_text())
    nat=json.loads((checked/"native-sources.json").read_text())
    if nat["mount_snapshot_sha256"]!=orig["mount_snapshot_sha256"] or nat["recording_sha256"]!=orig["recording_sha256"]:
        raise ValueError("sensor lineage mismatch")
    pred={}
    for phase in (0,1):
        bank=[]
        for k in LIDARS:
            s=nat["sources"][k]
            if s["mount"]!=orig["sources"][k]["mount"] or s["raw_count"]!=s["kept_count"] or s["min_period_ns"]!=0:
                raise ValueError("native mount, rate or count mismatch")
            path=checked/f"{k}-phase{phase}.csv"
            for repeat in (1,2,3):
                if digest(checked/f"{k}-phase{phase}-{repeat}.csv")!=digest(path):
                    raise ValueError("producer not repeatable")
            # Exact archive/inner manifest already verified. Verify local relationship between supports.
            import csv
            with path.open() as f:
                supports=[(int(r["start_ns"]),int(r["end_ns"])) for r in csv.DictReader(f)]
            if len(supports)!=(s["raw_count"]-phase)//2 or any(
                a>=b or (i and supports[i-1][1]>=a) for i,(a,b) in enumerate(supports)):
                raise ValueError("invalid native pair intervals")
            pairs=read_native(path,supports,s["mount"]["planar_mount"])
            rows=[x for x in residual_rows(pairs,wheels,clocks) if floor<=x[1]<x[2]<end and x[0]<end]
            if not rows:raise ValueError("no acquired pair")
            bank.append(rows)
        def mask(fn,primary):
            rows=[r.copy() for r in bank]
            k=1-primary
            job=fn(rows[primary],rows[k])
            rows[k]=[(t,a,b,v if keep else None)
                    for (t,a,b,v),keep in zip(rows[k],job,strict=True)]
            return rows,(len([x for x in rows[primary] if x[1]>=start])+
                         sum(keep and b[1]>=start for keep,b in zip(job,rows[k],strict=True)))
        nominal_jobs=sum(sum(a>=start for _,a,_,_ in k) for k in bank)
        modes={"always_dual":(bank,nominal_jobs)}
        for primary in (0,1):
            modes[f"main_{primary}_only"]=mask(lambda a,b:[False]*len(b),primary)
            modes[f"main_{primary}_trigger"]=mask(selected,primary)
        pred[str(phase)]={k:dict(attempts=n,eligible_by_lidar=[sum(r[1]>=start and r[3] is not None for r in t) for t in rows],
                                 emissions=[[x for x in lst if start<=x<end] for lst in alarms(rows,floor)])
                          for k,(rows,n) in modes.items()}
    # Contact truth is read only after all scheduling and predictions.
    ts,flags=labels_from_capture(root/"native-material/material.jsonl")
    episodes=episodes_from(ts,flags,start,end)
    expected=0 if surface=="nominal" else 4
    if len(episodes)!=expected:raise ValueError("wrong native contact population")
    for modes in pred.values():
        for v in modes.values():
            v["scores"]=[]
            for lst in v["emissions"]:
                v["scores"].append(dict(outside_alarms=sum(not any(a<=t<b for a,b in episodes) for t in lst),
                    first_alarm_offset_ns=[min((t-a for t in lst if a<=t<b),default=None) for a,b in episodes]))
    return dict(surface=surface,capture_sha=ARCHIVES[surface][1],producer_sha=NATIVE_FILES[surface],
                motion_start_ns=start,episodes=episodes,phases=pred)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("surface",choices=NATIVE_FILES)
    for x in ("capture","producer","out"):p.add_argument(x,type=Path)
    a=p.parse_args()
    r=audit(a.surface,a.capture,a.producer,a.out)
    (a.out/"report.json").write_text(json.dumps(r,sort_keys=True,indent=2,allow_nan=False)+"\n")
