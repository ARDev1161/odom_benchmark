"""Select fixed blackout windows without estimator output or simulator truth."""
from bisect import bisect_left
import csv
import math

SECOND = 1_000_000_000
DURATION = 2 * SECOND
SEPARATION = 5 * SECOND


def _series(points):
    t, vals = zip(*points)
    if any(b <= a for a,b in zip(t,t[1:])) or not all(map(math.isfinite, vals)):
        raise ValueError("invalid measured input series")
    area = [0.]
    breaks = [0]
    for a,b,v in zip(t,t[1:],vals):
        area.append(area[-1] + v*(b-a)/SECOND)
        breaks.append(breaks[-1] + (b-a>100_000_000))
    return t, vals, area, breaks


def _window(series, start, end):
    t,v,p,g = series
    i,j = (bisect_left(t, x) for x in (start, end))
    def at(x,k):
        if k < len(t) and t[k] == x:
            return p[k], k
        if not 0 < k < len(t):
            raise ValueError("not bracketed")
        return p[k-1]+v[k-1]*(x-t[k-1])/SECOND, k-1
    try:
        a,lo=at(start,i)
        b,_=at(end,j)
        return b-a if g[j] == g[lo] else None
    except ValueError:
        return None


def select_turns(clock, gyro, wheel):
    wz = _series(gyro)
    vx = _series(wheel)
    abs_wz = _series([(t, abs(v)) for t,v in gyro])
    options = []
    for t in clock:
        if t < clock[0] + 2*SECOND or t+DURATION+3*SECOND > clock[-1]:
            continue
        signed = _window(wz,t,t+DURATION)
        travel = _window(vx,t,t+DURATION)
        if signed is not None and travel is not None and travel >= .15:
            options.append((t,signed,_window(abs_wz,t,t+DURATION)))
    lefts = sorted(((t,a) for t,a,mag in options if a>=.45),key=lambda x:-x[1])
    rights = sorted(((t,a) for t,a,mag in options if a<=-.45),key=lambda x:x[1])
    straights = sorted(((t,a) for t,a,mag in options if mag is not None and mag<=.08),key=lambda x:abs(x[1]))
    for lt,la in lefts:
        for rt,ra in rights:
            if abs(lt-rt)<SEPARATION:
                continue
            for st,sa in straights:
                if min(abs(st-lt),abs(st-rt))>=SEPARATION:
                    return [("left",lt,la),("right",rt,ra),("straight",st,sa)]
    raise ValueError("no nonoverlapping left/right/straight windows with measured motion")


def from_events(path):
    with path.open(newline="") as f:
        clock,gyro,wheel=[],[],[]
        for r in csv.DictReader(f):
            t=int(r["stamp_ns"])
            if r["source"]=="clock":
                clock.append(t)
            elif r["source"]=="imu":
                gyro.append((t,float(r["wz"])))
            elif r["source"]=="wheel":
                wheel.append((t,float(r["vx"])))
    return select_turns(clock, gyro, wheel)
