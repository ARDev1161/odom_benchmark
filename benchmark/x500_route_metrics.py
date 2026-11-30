"""Evaluator-only acceptance of actual flight along shared waypoint corridors."""
import math
from routes import catalog,length
def distance_segment(p,a,b):
    d=[b[i]-a[i] for i in range(2)]
    u=max(0.,min(1.,sum((p[i]-a[i])*d[i] for i in range(2))/sum(x*x for x in d)))
    return math.dist(p,[a[i]+u*d[i] for i in range(2)])
def evaluate(truth,flight):
    points=catalog()["routes"][flight["world"]][flight["route"]]["points"]
    planned=length(points)
    if [t["goal_xy"] for t in flight["targets"]]!=points[1:]:
        raise ValueError("controller targets differ from common route")
    # Actual model trajectory is checked after landing, never fed to PX4.
    # Require all waypoints in order, actual flight near nominal altitude,
    # and limited cross-track distance on each segment.
    z0=truth[0]["xyz"][2]
    airborne=[r for r in truth if r["xyz"][2]>=z0+.95]
    if not airborne:return dict(pass_route=False,reason="no airborne trajectory")
    cursor=0;hits=[];cross=[];travel=0.
    for a,b in zip(airborne,airborne[1:]):travel+=math.dist(a["xyz"][:2],b["xyz"][:2])
    for i,p in enumerate(points):
        start=cursor
        while cursor<len(airborne) and math.dist(airborne[cursor]["xyz"][:2],p)>.45:cursor+=1
        if cursor==len(airborne):break
        row=airborne[cursor]
        hits.append(dict(index=i,goal=p,stamp_ns=row["stamp_ns"],error_m=math.dist(row["xyz"][:2],p)))
        if i:
            cross.extend(distance_segment(r["xyz"][:2],points[i-1],p) for r in airborne[start:cursor+1])
    max_cross=max(cross,default=None)
    ok=len(hits)==len(points) and .9*planned<=travel<=1.35*planned and max_cross is not None and max_cross<=.65
    return dict(pass_route=ok,planned_length_m=planned,actual_travel_m=travel,waypoints=hits,
                max_cross_track_m=max_cross,airborne_samples=len(airborne),truth_only_evaluation=True)
