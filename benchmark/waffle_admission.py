"""Validate acquisition-time Waffle replay material without manufacturing flow."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

ORDER = {k:i for i,k in enumerate(('wheel','imu','flow','clock'))}

def verify(source, pairs):
    counts = Counter(dict.fromkeys(ORDER, 0))
    last = (0,-1)
    timestamps = {}
    flows = {}
    table = csv.DictReader(source)
    if table.fieldnames != ['stamp_ns','kind','v0','v1']:
        raise ValueError('wrong raw schema')
    for row in table:
        kind = row['kind']
        t = int(row['stamp_ns'])
        x,y = float(row['v0']),float(row['v1'])
        if kind not in ORDER or t <= 0 or not all(map(math.isfinite,(x,y))):
            raise ValueError('invalid source row')
        order=(t,ORDER[kind])
        if order <= last or t <= timestamps.get(kind,0):
            raise ValueError('unsorted or duplicate acquisition stamps')
        last=order
        timestamps[kind]=t
        counts[kind]+=1
        if kind=='flow':
            flows[t]=(x,y)
    if min(counts[k] for k in ('wheel','imu','clock'))<5:
        raise ValueError('missing non-camera source')
    pair_counts=Counter()
    accepted={}
    last=0
    for p in pairs:
        a,b=p['start_ns'],p['stamp_ns']
        if type(a) is not int or type(b) is not int or not last<a<b:
            raise ValueError('invalid or overlapping acquired pair')
        last=b
        reason=p['reason']
        pair_counts[reason]+=1
        if reason=='ok':
            accepted[b]=(p['vx'],p['vy'])
    if not pair_counts or flows!=accepted:
        raise ValueError('flow rows do not match accepted acquired pairs')
    return dict(counts=dict(counts),pairs=dict(pair_counts),
                time_axis='simulation acquisition stamps, not receipt time')

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('root',type=Path)
    ap.add_argument('arm',choices=['stock','weak','medium'])
    args=ap.parse_args()
    root=args.root
    with (root/'raw.csv').open() as raw, (root/'raw.flow.jsonl').open() as pairs:
        result=verify(raw,map(json.loads,pairs))
    route=json.loads((root/'route-result.json').read_text())
    if not route['success'] or (route['world'],route['route'])!=('office','lower_loop') or sum(result['pairs'].values())<500:
        raise ValueError('wrong or insufficient qualifying capture')
    if args.arm=='stock' and result['counts']['flow']<10:
        raise ValueError('nominal flow stream missing')
    print(json.dumps(dict(arm=args.arm,**result),sort_keys=True))
