"""Offline fixture design from the archived, level-only replay; not an estimator."""
import json, sys, hashlib
from pathlib import Path
from itertools import groupby
import numpy as np
from support_force import measure
from partial_support import records
dat=Path(sys.argv[1])
meta=json.loads((dat/'report.json').read_text())
a,b=meta['phase_bounds_ns']['clockwise_arc']
stamp=[];feet=[];xy=[];loads=[]
for row in records(dat/'material_samples.jsonl'):
    if row['stamp_ns']>b:break
    stamp.append((row['stamp_ns']-a)//1_000_000);feet.append(row['leg'])
    xy.append(row['terrain_pos'][:2]);n=measure(row)[1];loads.append(n is not None and n>=1.)
stamp=np.array(stamp);feet=np.array(feet);xy=np.array(xy);loads=np.array(loads)
mask=(stamp>=1700)&(stamp<2400)&loads
candidate=set()
for xy0,leg in zip(xy[mask],feet[mask]):
    cx,cy=map(int,np.rint(xy0*100))
    for dx in [-2,0,2]:
        for dy in [-2,0,2]:candidate.add((cx+dx,cy+dy,str(leg)))
def hits(c,w,h):
    return (abs(xy[:,0]-c[0])<w)&(abs(xy[:,1]-c[1])<h)
out=[]
for x,y,k in sorted(candidate):
    c=(x/100,y/100)
    for w,h in [(4,4),(4,6),(6,4),(5,5),(6,6)]:
        dx=w/100;dy=h/100
        wide=hits(c,dx+.019,dy+.019)
        if (wide&(feet!=k)).any() or (wide&(stamp<1300)).any():continue
        center=hits(c,dx-.013,dy-.013)&(feet==k)
        ts=stamp[center&mask]
        run=max((sum(1 for _ in rows) for _,rows in groupby(enumerate(ts),lambda entry:entry[1]-entry[0])),default=0)
        if run < 35: continue
        first=int(stamp[wide].min())
        # Favor the smallest disturbance, then a long supported overlap for margin.
        out.append((w*h,-min(125,run),int((wide&loads).sum()),x,y,w,h,k,run,first,int(ts[0]),int(ts[-1])))
assert out
best=min(out)
_,_,nt,x,y,w,h,foot,run,first,lo,hi=best
print(json.dumps(dict(candidates=len(out),bounds_m=[(x-w)/100,(x+w)/100,(y-h)/100,(y+h)/100],foot=foot,run_ms=run,first_inside_guard_ms=first,phase_samples=[lo,hi],total_loaded_near_pocket=nt,other_feet_near=0,flat_capture=(dat/'capture-commit.txt').read_text().strip(),tape_sha256=hashlib.file_digest((dat/'material_samples.jsonl').open('rb'),'sha256').hexdigest()),indent=2,sort_keys=True))
