"""Benchmark-only floor texture perturbation and native camera coverage."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np

def attenuate(image, factor=.15):
    if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("8-bit three-channel texture required")
    if not np.isfinite(factor) or not 0 < factor <= 1:
        raise ValueError("contrast factor outside (0, 1]")
    return np.rint(128 + factor * (image.astype(np.float32) - 128)).astype(np.uint8)

def wrap(shell):
    prefix = 'export GZ_SIM_RESOURCE_PATH='
    if shell.count(prefix) != 1 or shell.count('python3 benchmark/flow_world.py ') != 1:
        raise ValueError('unexpected capture wrapper')
    command = 'python3 benchmark/waffle_floor_contrast.py texture "$out/floor_texture.png" "${M11_FLOOR_CONTRAST:?}"\n'
    return shell.replace(prefix,command+prefix)

def audit(rows):
    times=[]
    counts=Counter()
    accepted=[]
    for r in rows:
        a,b=r['start_ns'],r['stamp_ns']
        if a>=b or (times and a<=times[-1]):
            raise ValueError('camera pairs overlap or are out of order')
        if not times:times.append(a)
        times.append(b)
        counts[r['reason']]+=1
        if r['reason']=='ok':accepted.append(b)
    if not times:raise ValueError('no acquired pairs')
    points=[times[0],*accepted,times[-1]]
    return dict(pairs=sum(counts.values()),accepted=len(accepted),counts=dict(counts),
                accepted_fraction=len(accepted)/sum(counts.values()),
                longest_output_pause_ns=max(b-a for a,b in zip(points,points[1:])))

def reporting(root, arm):
    from evaluator import load
    from evaluate_flow import velocity
    from waffle_flow_thread_budget import camera_frames
    route=json.loads((root/'route-result.json').read_text())
    if not route['success'] or (route['world'],route['route'])!=('office','lower_loop'):
        raise ValueError('wrong or failed physical capture')
    tr=load(root/'truth.jsonl')
    xy=np.array([r['xyz'][:2] for r in tr])
    distance=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum())
    rows=load(root/'raw.flow.jsonl')
    a=audit(rows)
    if a['pairs']<500 or distance<5:
        raise ValueError('insufficient native interval count or measured movement')
    variance=[float(im.std()) for i,(_,im) in enumerate(camera_frames(root/'sensors')) if i%16==0]
    if not variance:raise ValueError('no native frames for contrast check')
    a.update(arm=arm,seed=71,travel_m=distance,frame_count_sampled=len(variance),
             native_frame_std_p50=float(np.median(variance)),
             velocity=None,velocity_unavailable=None)
    try:
        a['velocity']=velocity(tr,rows)
    except ValueError as ex:
        if str(ex)!='too few matched actual pairs':raise
        a['velocity_unavailable']=str(ex)
    (root/'floor-contrast.json').write_text(json.dumps(a,sort_keys=True,indent=2)+'\n')
    print(json.dumps(a,sort_keys=True))

if __name__=='__main__':
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='action',required=True)
    w=s.add_parser('wrap');w.add_argument('stock',type=Path);w.add_argument('output',type=Path)
    for cmd in ('texture','report'):
        x=s.add_parser(cmd);x.add_argument('path',type=Path);x.add_argument('arm',choices=('stock','weak','medium') if cmd=='texture' else ('stock','weak'))
    a=p.parse_args()
    if a.action=='wrap':a.output.write_text(wrap(a.stock.read_text()))
    elif a.action=='texture':
        import cv2
        im=cv2.imread(str(a.path),cv2.IMREAD_COLOR)
        if im is None:raise SystemExit('texture missing')
        before=hashlib.sha256(a.path.read_bytes()).hexdigest()
        factor={'stock':1.,'weak':.15,'medium':.45}[a.arm]
        if a.arm!='stock' and not cv2.imwrite(str(a.path),attenuate(im,factor)):raise SystemExit('texture write failed')
        (a.path.parent/'texture-transform.json').write_text(json.dumps(dict(arm=a.arm,contrast_factor=factor,stock_sha256=before,used_sha256=hashlib.sha256(a.path.read_bytes()).hexdigest()),sort_keys=True)+'\n')
    else:reporting(a.path,a.arm)
