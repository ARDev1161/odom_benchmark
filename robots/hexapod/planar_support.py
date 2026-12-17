"""Frozen M11 Gazebo fixture and conservative offline evidence gate."""
import argparse
from itertools import groupby
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from partial_support import records, PHASE, NS
from support_force import FEET, measure

WINDOW=range(2250*NS,2950*NS,NS)
TARGET='leg_l1'
X0,X1,Y0,Y1=.01,.11,.05,.15
GUARD=.023

def mesh(arm):
    if arm not in ('flat','recess'): raise ValueError(arm)
    xyz=[f'v {x} {y} 0' for y in (-5,Y0,Y1,5) for x in (-5,X0,X1,5)]
    # DART ignores a submesh when imported normals do not match its vertices.
    xyz.append('vn 0 0 1')
    for y in range(3):
        for x in range(3):
            if (x,y)==(1,1) and arm=='recess': continue
            a=y*4+x+1
            xyz.extend([f'f {a}//1 {a+1}//1 {a+5}//1',f'f {a}//1 {a+5}//1 {a+4}//1'])
    return '\n'.join(xyz)+'\n'

def world(path, arm, out):
    root=ET.parse(path)
    elem=root.find("world/model[@name='ground_plane']/link")
    collision,=elem.findall("collision")
    assert collision.attrib['name']=='collision'
    assert collision.find('geometry/plane') is not None
    out.write_text(mesh(arm))
    for shape in [collision,*elem.findall("visual")]:
        g=shape.find('geometry'); g.clear()
        ET.SubElement(ET.SubElement(g,'mesh'),'uri').text=out.resolve().as_uri()
    root.write(path,encoding='unicode')

def grade(qualified,fk,flat_m,recess_m,unknown):
    stamps=set(qualified)
    longest=max((sum(1 for _ in group) for good,group in groupby(t in stamps for t in WINDOW) if good),default=0)
    times=sorted(fk)
    cadence=len(times)==35 and all(18*NS<=b-a<=22*NS for a,b in zip(times,times[1:]))
    return dict(certified_partial=cadence and sum(fk.values())>=34 and min(flat_m,recess_m)>=.01 and unknown==0 and longest>=20,
                qualified_ms=len(qualified),longest_ms=longest,control_fk_valid=sum(fk.values()),
                control_fk_ticks=len(fk),unknown_ms=unknown,flat_m=flat_m,recess_m=recess_m)

def fixture(d,arm):
    assert (d/'ground.obj').read_text()==mesh(arm)
    cs=ET.parse(d/'eval-world.sdf').findall("world/model[@name='ground_plane']/link/collision")
    assert len(cs)==1 and cs[0].attrib['name']=='collision'
    assert cs[0].findtext('geometry/mesh/uri').endswith('/ground.obj')
    meta=json.loads((d/'report.json').read_text())
    assert meta['route']=='holdout' and not meta['errors']
    start,end=meta['phase_bounds_ns'][PHASE]
    assert start+WINDOW.stop<=end
    def inside(row):return row['stamp_ns']-start in WINDOW
    frames={}
    for t,ds in groupby(filter(inside,records(d/'material_samples.jsonl')),lambda r:r['stamp_ns']-start):
        rows=list(ds); by={r['leg']:r for r in rows}
        assert t not in frames and len(rows)==6 and set(by)==FEET
        frames[t]=by
    truth=[r['message']['pose']['pose']['position'] for r in records(d/'truth.jsonl') if inside(r)]
    assert len(truth)>=8
    travel=math.hypot(truth[-1]['x']-truth[0]['x'],truth[-1]['y']-truth[0]['y'])
    fk={r['stamp_ns']-start:r['velocity_m_s'] is not None for r in records(d/'predictions.jsonl') if inside(r)}
    return frames,travel,fk

def load_frame(rows):
    if set(rows)!=FEET:return None
    out={}
    for leg,r in rows.items():
        if not (r['foreign_contacts']==0 and r['force_n']==0 and len(r['terrain_pos'])==3 and all(map(math.isfinite,r['terrain_pos']))):
            return None
        _,n=measure(r)
        if n is None or any(len(p[1])!=3 or abs(p[1][2])<.9 for p in r['points']):return None
        out[leg]=n
    return out

def compare(flat,recess):
    a,da,fka=fixture(flat,'flat'); b,db,fkb=fixture(recess,'recess')
    qualified=[]; unknown=0
    for t in WINDOW:
        la=load_frame(a.get(t,{}));lb=load_frame(b.get(t,{}))
        if la is None or lb is None:
            unknown+=1;continue
        row=b[t][TARGET]; x,y,_=row['terrain_pos']
        if (X0+GUARD<=x<=X1-GUARD and Y0+GUARD<=y<=Y1-GUARD and
            la[TARGET]>=1 and row['state']=='no_floor_report' and not row['points'] and
            any(la[leg]>=1 and lb[leg]>=1 for leg in FEET-{TARGET})):
            qualified.append(t)
    return dict(grade(qualified,fka,da,db,unknown),recess_fk_valid=sum(fkb.values()),
                recess_fk_ticks=len(fkb),qualified_recess_fk_ticks=sum(t in fkb for t in qualified),
                qualified_recess_fk_valid=sum(fkb.get(t,False) for t in qualified))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    sub=p.add_subparsers(dest='op',required=True)
    w=sub.add_parser('world');w.add_argument('path',type=Path);w.add_argument('arm');w.add_argument('obj',type=Path)
    r=sub.add_parser('report');r.add_argument('flat',type=Path);r.add_argument('recess',type=Path)
    a=p.parse_args()
    if a.op=='world':world(a.path,a.arm,a.obj)
    else:print(json.dumps(compare(a.flat,a.recess),indent=2,sort_keys=True,allow_nan=False))
