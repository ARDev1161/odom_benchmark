"""Offline prototype; consumes aligned recordings, publishes nothing."""
from bisect import bisect_left
from dataclasses import asdict, dataclass
import argparse
import json
import math

Vec = tuple[float, float, float]
G = 9.80665

@dataclass(frozen=True)
class Sample:
    t: float
    force: Vec
    gravity: Vec | None  # physical downward acceleration, expressed in the same axes
    clipped: bool | None = None

@dataclass(frozen=True)
class Wheel:
    t: float
    vx: float

@dataclass(frozen=True)
class Event:
    start_s: float
    ready_s: float
    label: str
    delta_v: Vec | None  # m/s in base_link, towards the robot's velocity change
    wheel_delta_vx: float | None
    reason: str

@dataclass(frozen=True)
class Truth:
    onset: float
    label: str
    direction: Vec | None = None

def _monotonic(times):
    return all(math.isfinite(t) for t in times) and all(a < b for a,b in zip(times,times[1:]))

def _vector(v):
    return v is not None and len(v)==3 and all(math.isfinite(x) for x in v)

def _linear(s):
    if not _vector(s.force) or not _vector(s.gravity):
        return None
    if not 9.0 <= math.hypot(*s.gravity) <= 10.5:
        return None
    return tuple(f+g for f,g in zip(s.force,s.gravity))

def detect(imu, wheels, mode="imu_wheels"):
    if mode not in ("imu_only","imu_wheels"):
        raise ValueError("invalid detection mode")
    if not _monotonic([s.t for s in imu]):
        return []
    wt = [w.t for w in wheels]
    wheel_usable = (bool(wt) and _monotonic(wt)
                    and all(math.isfinite(w.vx) for w in wheels))
    acc=[_linear(s) for s in imu]
    events=[]
    i=1
    while i<len(imu)-1:
        a=acc[i]
        if a is None or math.hypot(*a)<1.2:
            i+=1
            continue
        start=i
        last=i
        i+=1
        # Keep both lobes of an impulse; never join across a missing interval.
        while i<len(imu):
            if imu[i].t-imu[i-1].t>.018 or acc[i] is None or imu[i].t-imu[last].t>.026:
                break
            if math.hypot(*acc[i])>=.7:
                last=i
            i+=1
        end=min(last+1,len(imu)-1)
        lo=start-1
        ready=min(i,len(imu)-1)
        t0,t1=imu[start].t,imu[last].t
        if (i==len(imu) or end<=start or
            any(acc[k] is None or imu[k].clipped is not False for k in range(lo,end+1)) or
            any(imu[k].t-imu[k-1].t>.018 for k in range(lo+1,ready+1))):
            events.append(Event(t0,imu[ready].t,"uncertain",None,None,"invalid_or_truncated_imu"))
            continue
        delta=[0.,0.,0.]
        xy,z=0.,0.
        for k in range(lo+1,end+1):
            a,b=acc[k-1],acc[k]
            dt=(imu[k].t-imu[k-1].t)*.5
            for j in range(3):
                delta[j]+=(a[j]+b[j])*dt
            xy+=(math.hypot(*a[:2])+math.hypot(*b[:2]))*dt
            z+=(abs(a[2])+abs(b[2]))*dt
        changed=None
        matched=False
        completion=imu[ready].t
        if mode=="imu_wheels" and wheel_usable:
            pre=bisect_left(wt,imu[lo].t)-1
            post=bisect_left(wt,imu[end].t)
            if (pre>=0 and post<len(wheels) and imu[lo].t-wt[pre]<=.025
                    and wt[post]-imu[end].t<=.025):
                matched=True
                changed=wheels[post].vx-wheels[pre].vx
                completion=max(completion,wt[post])
        if mode=="imu_wheels" and not matched:
            label,why="uncertain","wheel_window_unavailable"
        elif z>1.8*xy:
            label,why="terrain","vertical_dominant"
        elif xy>2.*z and math.hypot(*delta[:2])>=.04:
            # Smooth repeatable wheel deceleration is only suggestive. Do not
            # classify a brief stationary push as braking or require wheel motion.
            braking=(matched and t1-t0>=.16 and abs(delta[0])>2*abs(delta[1])
                     and abs(changed-delta[0])<.07 and abs(wheels[pre].vx)>=.12
                     and delta[0]*wheels[pre].vx<0
                     and abs(wheels[post].vx)<abs(wheels[pre].vx))
            label,why=("braking","long_correlated_deceleration") if braking else (
                "probable_impact","horizontal_transient")
        else:
            label,why="uncertain","mixed_axis_or_small_net_impulse"
        events.append(Event(t0,completion,label,tuple(delta),changed,why))
    return events

def fixtures():
    cases={
        "front_impact":([(-5.,0.,0.)],.050,.28,-.10,"probable_impact",(-1.,0.,0.)),
        "side_impact":([(0.,5.,0.)],.050,.23,0.,"probable_impact",(0.,1.,0.)),
        "stationary_push":([(0.,-4.,0.)],.055,0.,0.,"probable_impact",(0.,-1.,0.)),
        "bump":([(0.2,0.,5.),(0.2,0.,-4.)],.025,.23,0.,"terrain",None),
        "pothole":([(0.1,0.,-4.),(0.1,0.,5.)],.025,.23,0.,"terrain",None),
        "mixed_curb":([(-4.,0.,4.)],.050,.23,-.12,"uncertain",None),
        "braking":([(-1.7,0.,0.)],.230,.50,-1.7*.230,"braking",None),
        "steady":([],0.050,.23,0.,"none",None),
    }
    rows={}
    for name,(lobes,width,v0,dv,expected,axis) in cases.items():
        t0=.250
        imu=[]
        for i in range(201):
            t=i*.005
            k=math.floor((t-t0+1e-12)/width)
            a=lobes[k] if 0<=k<len(lobes) else (0.,0.,0.)
            imu.append(Sample(t,(a[0],a[1],a[2]+G),(0.,0.,-G),False))
        wheels=[Wheel(j*.010-.002,v0+dv*max(0.,min(1.,(j*.010-.002-t0)/(width*max(1,len(lobes)))))) for j in range(101)]
        rows[name]=(imu,wheels,Truth(t0,expected,axis))
    return rows

def score(rows):
    report={}
    for mode in ("imu_only","imu_wheels"):
        errors=[]
        delays=[]
        misses=false=0
        cases={}
        for name,(imu,wheels,truth) in rows.items():
            predicted=detect(imu,wheels,mode)
            alarms=[e for e in predicted if e.label=="probable_impact"]
            correct=[e for e in alarms if abs(e.start_s-truth.onset)<=.04 and truth.direction is not None]
            false+=len(alarms)-min(1,len(correct))
            if truth.direction is not None:
                if not correct:
                    misses+=1
                else:
                    e=correct[0]
                    dot=sum(a*b for a,b in zip(e.delta_v,truth.direction))
                    errors.append(math.degrees(math.acos(max(-1.,min(1.,dot/math.hypot(*e.delta_v))))))
                    delays.append((e.ready_s-truth.onset)*1000)
            cases[name]=[asdict(e) for e in predicted]
        report[mode]={"missed_impacts":misses,"false_impacts":false,
            "direction_error_max_deg":max(errors,default=None),
            "delay_max_ms":max(delays,default=None),"cases":cases}
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument("--synthetic",action="store_true")
    group.add_argument("--recording",help="Sensor-only JSON, timestamps in seconds and frame equal to base_link.")
    a=p.parse_args()
    if a.synthetic:
        result=score(fixtures())
    else:
        with open(a.recording,encoding="utf-8") as f:
            d=json.load(f)
        if d["frame"]!="base_link":
            p.error("recording requires calibrated base_link transform")
        imu=[Sample(**x) for x in d["imu"]]
        wheels=[Wheel(**x) for x in d.get("wheels",[])]
        result={mode:[asdict(e) for e in detect(imu,wheels,mode)] for mode in ("imu_only","imu_wheels")}
    print(json.dumps(result,indent=2,allow_nan=False))

if __name__=="__main__":
    main()
