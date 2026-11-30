"""Shared fixed waypoint route contract, usable by Nav2 or PX4.
Conservative static horizontal clearance; actual dynamics require simulation.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from worlds import build,NAMES

def catalog():return json.loads(Path(__file__).with_name("routes.json").read_text())
def segments(points):
    return list(zip(points,points[1:]))
def length(points):return sum(math.dist(a,b) for a,b in segments(points))
def dense_segment(a,b,step=.10):
    n=max(1,math.ceil(math.dist(a,b)/step))
    return [(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]
def validate_route(world,route,clearance):
    points=route["points"]
    if len(points)<6 or points[0]!=[0,0] or points[-1]!=[0,0] or length(points)<35:
        raise ValueError("expected long closed route from origin")
    if any(len(p)!=2 or not all(math.isfinite(x) for x in p) for p in points):
        raise ValueError("invalid point")
    if any(math.dist(a,b)<.5 for a,b in segments(points)):raise ValueError("short segment")
    allowed=set(route.get("allowed_traversable",[]))
    if not allowed<=({"low_friction_patch"} if world=="outdoor_course" else set()):
        raise ValueError("invalid traversable exemption")
    obstacles=[]
    for m in ET.fromstring(build(world)).findall(".//world/model"):
        name=m.attrib["name"]
        c=m.find("link/collision/geometry/box/size")
        if c is None or name=="floor" or name in allowed:continue
        x,y,z,*r=map(float,m.findtext("pose").split())
        sx,sy,sz=map(float,c.text.split())
        # Conservative bound for tilted obstacle.
        if any(r):sx=sy=math.hypot(sx,sy)
        obstacles.append((name,x,y,sx/2,sy/2))
    minimum=math.inf
    for a,b in segments(points):
        for x,y in dense_segment(a,b,.05):
            if max(abs(x),abs(y))+clearance>12:raise ValueError("floor edge")
            for name,cx,cy,hx,hy in obstacles:
                d=math.hypot(max(0,abs(x-cx)-hx),max(0,abs(y-cy)-hy))
                minimum=min(minimum,d)
                if d<clearance:raise ValueError(f"{world}: clearance {d:.3f} to {name} at {x:.2f},{y:.2f}")
    return {"length_m":round(length(points),3),"minimum_obstacle_clearance_m":round(minimum,3),"waypoints":len(points)}
def validate_all():
    c=catalog()
    if set(c["routes"])!=set(NAMES):raise ValueError("world coverage")
    out={}
    for world,routes in c["routes"].items():
        if not 2<=len(routes)<=4:raise ValueError("route count")
        out[world]={k:validate_route(world,r,c["shared_clearance_m"]) for k,r in routes.items()}
    return out
def main():
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    result=validate_all();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+"\n");print(json.dumps(result),flush=True)
if __name__=="__main__":main()
