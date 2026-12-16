"""Independent evaluator, annotations never passed to observe()."""
from collections import Counter
import json,math
from pathlib import Path
import sys
from passive_range import RATE_NS,WHEEL_NS,rotate,dot,wheel_dwell,label_contact
from range_association import observe,geometry,PROFILES

def load(path,stem):
    return [json.loads(s) for s in (path/(stem+'.jsonl')).read_text().splitlines()]

def score(path,profile):
    raw=load(path,'range_observations')
    truth=load(path,'range_surface_truth')
    base={r['stamp_ns']:r for r in load(path,'truth')}
    wheel=load(path,'wheel_kinematics')
    contact=load(path,'wheel_support_eval')
    n,front=geometry(profile)
    assert len(raw)==len(truth)==1200 and all(w['stamp_ns']==i*WHEEL_NS for i,w in enumerate(wheel))
    vals={}
    for three in (False,True):
        count=3 if three else 2
        key=str(count)
        frames=[]; prev=None
        for i,(r,t) in enumerate(zip(raw,truth,strict=True)):
            stamp=r['stamp_ns']
            assert stamp==t['stamp_ns']==2_000_000+i*RATE_NS and stamp in base
            assert set(r)=={'stamp_ns','imu_quat_wxyz','range_m'}
            x,reason=observe(r['imu_quat_wxyz'],r['range_m'],profile,three)
            labels=t['geom_names'][:count]
            on_wall=all(x=='range_reflector' for x in labels)
            q=r['imu_quat_wxyz']
            actual=dot(n,base[stamp]['position'])
            error=x-actual if x is not None else None
            flags=dict(stamp_ns=stamp,reason=reason,labels=labels,wall_all=on_wall,error=error,
                       velocity_error=None,wheel_admitted=False,disagrees=False,pair_is_wall=None)
            if prev is not None and x is not None and prev[0] is not None:
                assert stamp-prev[-1]==RATE_NS
                end=stamp//WHEEL_NS
                ws=wheel[(stamp-RATE_NS)//WHEEL_NS:end]
                assert len(ws)==5
                v=(x-prev[0])/(RATE_NS*1e-9)
                flags['velocity_error']=v-(actual-prev[3])/(RATE_NS*1e-9)
                flags['pair_is_wall']=on_wall and prev[1]
                if wheel_dwell(wheel,end) and all(w['articulated_xyz_m_s'] is not None for w in ws):
                    wv=sum(dot(n,rotate(prev[2],w['articulated_xyz_m_s'])) for w in ws)/len(ws)
                    flags.update(wheel_admitted=True,disagrees=abs(v-wv)>.08,support=label_contact(contact[end]))
            prev=x,on_wall,q,actual,stamp
            frames.append(flags)
        windows=dict(all=(0,12000),track=(3500,4000),fault=(4000,4250),release=(4250,5000))
        out={}
        for tag,(lo,hi) in windows.items():
            f=[r for r in frames if lo*1_000_000<=r['stamp_ns']<hi*1_000_000]
            accepted=[r for r in f if r['error'] is not None]
            nonwall=[r for r in accepted if not r['wall_all']]
            pair=[r for r in f if r['velocity_error'] is not None]
            out[tag]=dict(samples=len(f),wall_hits=sum(r['wall_all'] for r in f),
                accepted=len(accepted),accepted_wall=len(accepted)-len(nonwall),
                accepted_nonwall=len(nonwall),accepted_floor=sum('floor' in r['labels'] for r in nonwall),
                types_nonwall=dict(Counter('/'.join(x or 'MISS' for x in r['labels']) for r in nonwall)),
                rejected=dict(Counter(r['reason'] for r in f if r['error'] is None)),
                max_abs_accepted_error_m=max((abs(r['error']) for r in accepted),default=None),
                wall_xy_rmse_m=math.sqrt(sum(r['error']**2 for r in accepted if r['wall_all'])/(len(accepted)-len(nonwall))) if len(accepted)>len(nonwall) else None,
                pairs=len(pair), wall_pairs=sum(r['pair_is_wall'] for r in pair),
                wheel_flags=dict(Counter(r['support'] for r in pair if r['wheel_admitted'] and r['disagrees'])),
                max_abs_pair_velocity_error_m_s=max((abs(r['velocity_error']) for r in pair),default=None))
        vals[key]=out
    return vals

if __name__=='__main__':
    p=Path(sys.argv[1])
    print(json.dumps({name:score(p/name,'association_'+name.split('-')[1])
                      for name in ('nominal-wall','slip-wall','nominal-panel')},sort_keys=True,indent=2,allow_nan=False))
