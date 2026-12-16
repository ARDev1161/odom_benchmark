"""Screen a pocket geometry on the flat design tape, never on fault results."""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from support_force import measure

root=Path(sys.argv[1])
radius=.013
margin=.009
phase=(1700,2400)
capture=(root/'capture-commit.txt').read_text().strip()
assert capture=='975449afb0c6c2db8f32b16a3f3c4f88ba321d56'
f=root/'material_samples.jsonl'
digest=hashlib.file_digest(f.open('rb'),'sha256').hexdigest()
assert digest=='7967c073e88f72dc3d8a8d3d5248604603869464d5274039d1c29d2a47f91307'
a,b=json.loads((root/'report.json').read_text())['phase_bounds_ns']['clockwise_arc']
rows={}
for line in f.open():
    r=json.loads(line)
    if r['stamp_ns']>b: break
    # Report cadence, clearance, reported flat load; never invent gap samples.
    force = measure(r)[1]
    rows.setdefault(r['leg'],[]).append(((r['stamp_ns']-a)//1_000_000,*r['terrain_pos'],r['clearance_m'],force if force is not None else np.nan))
rows={k:np.array(v) for k,v in rows.items()}
def run_starts(ts):
    if len(ts)==0: return []
    return np.split(ts,np.flatnonzero(np.diff(ts)!=1)+1)
out=[]
for foot,r in sorted(rows.items()):
    t,x,y,z,c,n=r.T
    oth=np.concatenate([v for k,v in rows.items() if k!=foot])
    loaded=(t>=phase[0])&(t<phase[1])&(n>=1)
    both=np.concatenate([v[(v[:,5]>=1),0] for k,v in rows.items() if k!=foot])
    loaded &= np.isin(t,both)
    centers=set()
    for i,j in np.rint(r[loaded,1:3]*100).astype(int):
        centers.update((i+dx,j+dy) for dx in range(-4,5,2) for dy in range(-4,5,2))
    for i,j in sorted(centers):
        for w,h in [(4,4),(4,6),(5,5),(6,4),(5,7),(7,5),(6,6),(7,7),(8,8)]:
            wx,hy=w/100,h/100
            cx,cy=i/100,j/100
            d=np.minimum(wx-abs(x-cx),hy-abs(y-cy))
            inside=(d>=radius+margin)&loaded
            eligible=[q for q in run_starts(t[inside]) if len(q)>=35]
            if not eligible: continue
            if ((abs(oth[:,1]-cx)<=wx+radius+margin)&(abs(oth[:,2]-cy)<=hy+radius+margin)).any(): continue
            near=(d>=-(radius+margin))
            if (near&(t<1300)).any(): continue
            # Guard the entire evaluation phase, but a baseline foot can
            # cross the edge while above the plane. Do not call this a
            # fault-world clearance guarantee.
            edge=(abs(d)<radius+margin)&(abs(x-cx)<=wx+radius+margin)&(abs(y-cy)<=hy+radius+margin)
            low=edge&(t>=phase[0])&(t<phase[1])&(c<.003)
            best=max(eligible,key=len)
            out.append(dict(foot=foot,bounds_m=[(i-w)/100,(i+w)/100,(j-h)/100,(j+h)/100],edge_low_ms=int(low.sum()),interior_loaded_ms=len(best),from_ms=int(best[0]),to_ms=int(best[-1]),area_cm2=4*w*h))
out.sort(key=lambda d:(d['edge_low_ms'],d['area_cm2'],-d['interior_loaded_ms'],d['foot'],d['bounds_m']))
old_r=rows['leg_r1']
t,x,y,z,c,n=old_r.T
d=np.minimum(.04-abs(x+.23),.04-abs(y-.34))
old_edge=(abs(d)<radius+margin)&(abs(x+.23)<=.04+radius+margin)&(abs(y-.34)<=.04+radius+margin)
old=dict(edge_low_ms=int((old_edge&(t>=phase[0])&(t<phase[1])&(c<.003)).sum()))
# Hold out the previously exercised right-front foot entirely.
choice=next(d for d in out if d['foot']!='leg_r1' and not d['edge_low_ms'])
print(json.dumps(dict(source_sha256=digest,phase_ms=phase,guard_m=radius+margin,passing_preselection=len(out),zero_low_edge=sum(d['edge_low_ms']==0 for d in out),previous=old,selected=choice,best=out[:12]),sort_keys=True,indent=2))
