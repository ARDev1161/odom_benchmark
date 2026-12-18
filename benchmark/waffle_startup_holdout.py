"""Score the frozen acquisition-time startup holdout, not estimator output."""
import argparse
import json
import math
from collections import Counter
from pathlib import Path

from waffle_floor_contrast import audit

def startup(rows, truth):
    out = audit(rows)
    if not truth or any(b['stamp_ns'] <= a['stamp_ns'] for a,b in zip(truth,truth[1:])):
        raise ValueError('missing or nonmonotonic truth')
    xyz = [tuple(r['xyz'][:2]) for r in truth]
    if any(len(p)!=2 or not all(math.isfinite(x) for x in p) for p in xyz):
        raise ValueError('invalid truth XY')
    first_motion = next((s['stamp_ns'] for p,s in zip(xyz,truth) if math.dist(p,xyz[0]) >= .02),None)
    accepted = [r['stamp_ns'] for r in rows if r['reason']=='ok']
    first = accepted[0] if accepted else None
    sustained = next((a for a,b,c in zip(accepted,accepted[1:],accepted[2:])
                      if max(b-a,c-b) <= 250_000_000), None)
    out.update(first_accepted_ns=first, sustained_start_ns=sustained,
               first_motion_truth_ns=first_motion,
               startup_rejections=dict(Counter(r['reason'] for r in rows if first is None or r['stamp_ns']<first)),
               accepted_first_3s=sum(t<=3_000_000_000 for t in accepted),
               accepted_first_10s=sum(t<=10_000_000_000 for t in accepted))
    return out

def read(path):
    with path.open() as fp:
        return [json.loads(line) for line in fp]

def velocity_or_unmatched(truth, rows):
    from evaluate_flow import velocity
    try:
        return velocity(truth,rows)
    except ValueError as e:
        if str(e) != 'too few matched actual pairs':
            raise
        return None

def main():
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    args=p.parse_args()
    r=args.root
    flow=read(r/'raw.flow.jsonl')
    truth=read(r/'truth.jsonl')
    out=startup(flow,truth)
    out['all_accepted_velocity']=velocity_or_unmatched(truth,flow)
    out['startup_accepted_velocity']=velocity_or_unmatched(truth,[x for x in flow if x['stamp_ns']<=10_000_000_000])
    print(json.dumps(out,sort_keys=True,allow_nan=False))
if __name__=='__main__':
    main()
