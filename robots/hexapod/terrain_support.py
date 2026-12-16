"""Evaluation-only terrain fixture and paired native per-foot grading."""
from collections import Counter
from itertools import groupby
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from material_setup import instrument_world
from partial_support import FEET, NS, PHASE, records, transport_score
from support_force import measure

X0,X1,Y0,Y1 = -.27,-.19,.30,.38
RADIUS = .013
HALF = 50.
DEPTH = .045
WINDOW = range(1700*NS,2400*NS,NS)

def terrains(mode):
    if mode not in ('flat','recess'):raise ValueError("unsupported terrain arm")
    return {'collision':(X0,X1,Y0,Y1,-DEPTH if mode=='recess' else 0.),
        'terrain_west':(-HALF,X0,-HALF,HALF,0.),
        'terrain_east':(X1,HALF,-HALF,HALF,0.),
        'terrain_south':(X0,X1,-HALF,Y0,0.),
        'terrain_north':(X0,X1,Y1,HALF,0.)}

def world(source,mode):
    root=ET.fromstring(instrument_world(source,False))
    link=root.find("world/model[@name='ground_plane']/link[@name='link']")
    for e in (*link.findall('collision'),*link.findall('visual')):
        link.remove(e)
    for name,(x0,x1,y0,y1,z) in terrains(mode).items():
        for tag in ('collision','visual'):
            e=ET.SubElement(link,tag,name=name if tag=='collision' else name+'_visible')
            ET.SubElement(e,'pose').text=f'{(x0+x1)/2:.8f} {(y0+y1)/2:.8f} {z-.25:.8f} 0 0 0'
            b=ET.SubElement(ET.SubElement(e,'geometry'),'box')
            ET.SubElement(b,'size').text=f'{x1-x0:.8f} {y1-y0:.8f} 0.5'
    return ET.tostring(root,encoding='unicode')

def height(p,mode):
    if len(p)!=3 or not all(math.isfinite(v) for v in p):return None
    x,y,_=p
    if not (-HALF+RADIUS<x<HALF-RADIUS and -HALF+RADIUS<y<HALF-RADIUS):return None
    if mode=='flat':return 0.
    if X0+RADIUS<x<X1-RADIUS and Y0+RADIUS<y<Y1-RADIUS:return -DEPTH
    if not (X0-RADIUS<=x<=X1+RADIUS and Y0-RADIUS<=y<=Y1+RADIUS):return 0.
    return None

def qualifying(a,b):
    if set(a)!=FEET or set(b)!=FEET:return "unknown",[]
    ai={k:measure(v)[1] for k,v in a.items()}
    bi={k:measure(v)[1] for k,v in b.items()}
    if any(n is None for f in (ai,bi) for n in f.values()):return "unknown",[]
    if max(ai.values())<1 or max(bi.values())<1:return "no_support",[]
    proves=[]; edge=False
    for foot in sorted(FEET):
        if ai[foot]<1 or b[foot]['state']!='no_floor_report':continue
        p=b[foot]['terrain_pos']; z=height(p,'recess')
        edge|=z is None
        if z==-DEPTH and p[2]-RADIUS-z>.003:proves.append(foot)
    return ("partial",proves) if proves else ("edge_or_open" if edge else "still_supported",[])

def load(d,mode):
    meta=json.loads((d/'report.json').read_text())
    if meta['route']!='holdout' or meta['errors']:raise ValueError('incomplete capture')
    frame_start,frame_end=meta['phase_bounds_ns'][PHASE]
    if frame_start+WINDOW.stop>frame_end:raise ValueError('invalid capture window')
    sdf=ET.parse(d/'eval-world.sdf')
    actual=sdf.findall("world/model[@name='ground_plane']/link/collision")
    if {x.get('name') for x in actual}!=set(terrains(mode)):raise ValueError('terrain mismatch')
    for x in actual:
        px,py,pz,*rpy=map(float,x.findtext('pose').split())
        sx,sy,sz=map(float,x.findtext('geometry/box/size').split())
        v=terrains(mode)[x.get('name')]
        if any(rpy) or not all(abs(c-w)<1e-6 for c,w in zip((px-sx/2,px+sx/2,py-sy/2,py+sy/2,pz+sz/2),v)):
            raise ValueError('terrain dimensions mismatch')
    def selected():
        for x in records(d/'material_samples.jsonl'):
            if x['stamp_ns']-frame_start in WINDOW:
                if x['force_n']!=0:raise ValueError('unexpected non-terrain force')
                yield x
    frames={}
    for t,rows in groupby(selected(),lambda r:r['stamp_ns']-frame_start):
        values=list(rows); by_leg={r['leg']:r for r in values}
        if len(values)!=6 or set(by_leg)!=FEET or t in frames:raise ValueError("invalid frame")
        frames[t]=by_leg
    truth=[r['message']['pose']['pose']['position'] for r in records(d/'truth.jsonl')
           if r['stamp_ns']-frame_start in WINDOW]
    if len(truth)<8: raise ValueError('insufficient truth samples')
    travel=math.hypot(truth[-1]['x']-truth[0]['x'],truth[-1]['y']-truth[0]['y'])
    fk={r['stamp_ns']-frame_start:r['velocity_m_s'] is not None for r in records(d/'predictions.jsonl')
        if r['stamp_ns']-frame_start in WINDOW}
    return frames,fk,travel,transport_score(d)

def reports(a,b):
    af,afk,atravel,at=load(a,'flat');bf,bfk,btravel,bt=load(b,'recess')
    count=Counter(); run=Counter(); longest=Counter(); qualified=[]
    for t in WINDOW:
        status,feet=qualifying(af.get(t,{}),bf.get(t,{})); count[status]+=1
        for foot in FEET:
            run[foot]=run[foot]+1 if foot in feet else 0
            longest[foot]=max(longest[foot],run[foot])
        if feet:qualified.append(t)
    def fk_stats(fk):
        # FK and native tape are exact simulation-clock stamps. No future joins.
        q=[v for t,v in fk.items() if t in qualified]
        return {'ticks':len(fk),'valid':sum(fk.values()),'qualified_ticks':len(q),'qualified_valid':sum(q)}
    return dict(frame_counts=count,max_consecutive_ms=longest,certified_partial=(
        max(longest.values())>=20 and count['unknown']==0 and min(atravel,btravel)>=.01),
        flat=dict(fk=fk_stats(afk),planar_travel_m=atravel,transport=at),
        recess=dict(fk=fk_stats(bfk),planar_travel_m=btravel,transport=bt))

def main():
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='cmd',required=True)
    w=s.add_parser('world');w.add_argument('path',type=Path);w.add_argument('mode',choices=('flat','recess'))
    q=s.add_parser('report');q.add_argument('flat',type=Path);q.add_argument('recess',type=Path)
    a=p.parse_args()
    if a.cmd=='world':a.path.write_text(world(a.path.read_text(),a.mode))
    else:print(json.dumps(reports(a.flat,a.recess),sort_keys=True,indent=2,allow_nan=False))
if __name__=='__main__':main()
