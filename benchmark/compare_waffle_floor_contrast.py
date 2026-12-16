"""Compare complete holdout outputs without assuming matched trajectories."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

def normalized(text):
    tree=ET.fromstring(text)
    maps=tree.findall('.//albedo_map')
    hits=[e for e in maps if Path(e.text or '').name=='floor_texture.png']
    if len(hits)!=1:raise ValueError('unique floor texture URI required')
    hits[0].text='floor_texture.png'
    return ET.tostring(tree)

def compare(a,b,c,d,sdf_a,sdf_b):
    if a['source']!=b['source'] or not a['source']:
        raise ValueError('capture source differs')
    if (a['arm'],b['arm'],c['arm'],d['arm'])!=('stock','weak','stock','weak'):
        raise ValueError('capture arms differ')
    if a['seed']!=71 or b['seed']!=71 or any(r['pairs']<500 or r['travel_m']<5 for r in (a,b)):
        raise ValueError('capture did not qualify')
    h=c['stock_sha256']
    if not h or c['used_sha256']!=h or d['stock_sha256']!=h or not d['used_sha256'] or d['used_sha256']==h:
        raise ValueError('texture provenance mismatch')
    if normalized(sdf_a)!=normalized(sdf_b):
        raise ValueError('world files differ beyond the texture path')
    if not 0<=b['native_frame_std_p50']<a['native_frame_std_p50']:
        raise ValueError('native images did not confirm weaker contrast')
    return dict(contrast_verified=True,shared_timestamps_assumed=False,stock=a,weak=b)

def read(root):
    e=root/'evidence'
    q=json.loads((e/'floor-contrast.json').read_text())
    q['source']=(e/'source-revision.txt').read_text().strip()
    return q,json.loads((e/'texture-transform.json').read_text()),(e/'world.sdf').read_text()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stock',type=Path);p.add_argument('weak',type=Path)
    z=p.parse_args()
    a,c,s=read(z.stock); b,d,t=read(z.weak)
    print(json.dumps(compare(a,b,c,d,s,t),sort_keys=True,indent=2))
