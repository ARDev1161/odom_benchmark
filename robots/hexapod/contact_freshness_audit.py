"""Report causal age of the most recent admitted contact-FK event; no estimator changes."""
import csv
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile
import argparse

ARTIFACTS={
  'moving':(16672388317,'311a555e112505304b5de29f195962b1dbc1fe7d52b3cfb6aa4ddac364647ac6'),
  'standing':(16595738504,'b4e42aff324f74e94da8b70bb29344de6f32458933d8fc6ca2a9f2ac3000d15e'),
}
CORE='db342075f18622782e7d81c15d06bf6eef229229'
REPLAY_FK_PERIOD=20_000_000

def age_series(stamps, support):
    assert sorted(set(stamps))==stamps and sorted(set(support))==support
    at=0
    newest=None
    for t in stamps:
        while at<len(support) and support[at]<=t:
            newest=support[at]; at+=1
        yield None if newest is None else t-newest

def analyze(path,case):
    n,d=ARTIFACTS[case]
    assert hashlib.sha256(path.read_bytes()).hexdigest()==d
    with ZipFile(path) as z:
        assert z.testzip() is None
        dossier=json.loads(z.read('physical-core.json'))
        assert dossier['core_commit']==CORE
        p=dossier['physical']['pulse']
        result={}
        for arm,a in dossier['arms'].items():
            events=z.read(f'{arm}/events.csv')
            assert hashlib.sha256(events).hexdigest()==a['events_sha256']
            es=list(csv.DictReader(events.decode().splitlines()))
            support=[int(e['stamp_ns']) for e in es if e['source']=='contact']
            grid=[int(e['stamp_ns']) for e in es if e['source']=='clock']
            assert all(t-s==REPLAY_FK_PERIOD for s,t in zip(grid,grid[1:]))
            # The source replay ends at trigger + 700 ms inclusive on a 20 ms grid.
            # Pinned per-arm counts and, for standing, exact offsets double-check alignment.
            trigger=grid[-1]-700_000_000
            if case=='moving':
                trigger = {"control": 5_159_000_000, "pulse": 5_161_000_000}[arm]
            per={}
            for b,bmeta in a['backends'].items():
                slug=b.replace('.','_')
                summary=json.loads(z.read(f'{arm}/{slug}.json'))
                contact=summary['sources']['contact']
                assert contact['accepted']==contact['attempted']==len(support)
                rs=[json.loads(l) for l in z.read(f'{arm}/{slug}.jsonl').splitlines()]
                assert [r['stamp_ns'] for r in rs]==grid
                rows=[(t-trigger,r['valid'],age) for t,r,age in zip(grid,rs,age_series(grid,support))
                      if -200_000_000<=t-trigger<=700_000_000]
                assert len(rows)==bmeta['clock_ticks'] and sum(ok for _,ok,_ in rows)==bmeta['valid_ticks']
                air=[(t,age) for t,ok,age in rows if ok and p['airborne_start_ns']<=t<=p['airborne_last_ns']]
                recontact=p['recontact_ns']
                arrival=next((t for t,state,age in rows if state and age==0 and t>=recontact),None)
                if case=='moving':
                    assert arrival-recontact==bmeta['first_valid_delay_after_recontact_ns']
                else:
                    assert arrival==bmeta['first_core_valid_after_recontact_ns']
                per[b]={'core_valid_all':sum(ok for _,ok,_ in rows),
                        'same_tick_contact_valid_all':sum(ok and age==0 for _,ok,age in rows),
                        'core_valid_in_matched_air_window':[dict(t_ns=t,age_ns=age) for t,age in air],
                        'same_tick_contact_valid_in_matched_air_window':sum(age==0 for _,age in air),
                        'same_tick_contact_resume_after_matched_recontact_ns':arrival-recontact}
            result[arm]=per
        return {'id':n,'art_sha256':d,'arms':result}

if __name__=='__main__':
    assert list(age_series([1,2,3,4],[2,4]))==[None,0,1,0]
    pa=argparse.ArgumentParser()
    pa.add_argument('moving',type=Path);pa.add_argument('standing',type=Path);a=pa.parse_args()
    print(json.dumps({c:analyze(getattr(a,c),c) for c in ARTIFACTS},indent=2,sort_keys=True))
