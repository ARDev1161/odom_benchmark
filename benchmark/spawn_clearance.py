"""A/B control for pinned Waffle initial wheel-floor interpenetration.

Compute the spawn lift from collision geometry only. Never read reference
trajectory, sensor data, or a fitted optical scale to select the lift.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

CLEARANCE_M=.001

def pose(node):
    p=node.find("pose")
    if p is None:return [0.]*6
    if p.get("relative_to") or p.get("degrees") or p.get("rotation_format"):
        raise ValueError("unexpected SDF pose convention")
    v=[float(x) for x in p.text.split()]
    if len(v)!=6 or not all(math.isfinite(x) for x in v):raise ValueError("pose")
    return v

def aligned(p):
    if any(abs(x)>1e-12 for x in p[3:]):raise ValueError("expected aligned frame")
    return p

def positive(node,path):
    v=float(node.findtext(path))
    if not math.isfinite(v) or v<=0:raise ValueError("geometry")
    return v

def apply(root,control):
    if control not in ("original","lifted"):raise ValueError("control")
    world=root.find("world")
    model=world.find("model[@name='turtlebot3_waffle_pi']")
    floor=world.find("model[@name='floor']")
    if model is None or floor is None:raise ValueError("pinned fixture")
    original=aligned(pose(model))
    if abs(original[2])>1e-12:raise ValueError("unexpected spawn height")
    fl=floor.find("link");fc=fl.find("collision")
    dims=[float(x) for x in fc.findtext("geometry/box/size").split()]
    if len(dims)!=3 or min(dims)<=0:raise ValueError("floor box")
    floor_top=sum(aligned(pose(n))[2] for n in (floor,fl,fc))+.5*dims[2]
    bounds={}
    for side in ("left","right"):
        w=model.find(f"link[@name='wheel_{side}_link']")
        c=w.find("collision")
        wp=aligned(pose(w));cp=pose(c)
        r=positive(c,"geometry/cylinder/radius")
        length=positive(c,"geometry/cylinder/length")
        # Vertical projection of the rotated cylinder's extent.
        az=math.cos(cp[3])*math.cos(cp[4])
        dz=r*math.sqrt(max(0.,1-az*az))+.5*length*abs(az)
        bounds[w.get("name")]=wp[2]+cp[2]-dz
        caster=model.find(f"link[@name='caster_back_{side}_link']")
        cc=caster.find("collision")
        if any(abs(x)>1e-12 for x in pose(cc)[:3]):raise ValueError("offset caster collision")
        bounds[caster.get("name")]=pose(caster)[2]-positive(cc,"geometry/sphere/radius")
    base=model.find("link[@name='base_link']")
    bc=base.find("collision[@name='base_collision']")
    if bc is not None:
        bp,cp=aligned(pose(base)),aligned(pose(bc))
        dims=[float(x) for x in bc.findtext("geometry/box/size").split()]
        bounds["base_collision"]=bp[2]+cp[2]-.5*dims[2]
    lift=max(0.,floor_top-min(bounds.values())+CLEARANCE_M)
    if not .005<=lift<=.025:raise ValueError("unexpected support geometry")
    new=original.copy()
    if control=="lifted":
        new[2]=lift
        p=model.find("pose")
        if p is None:p=ET.Element("pose");model.insert(0,p)
        p.text=" ".join(map(str,new))
    return dict(control=control,floor_top_m=floor_top,collision_bottoms_model_m=bounds,
                initial_penetration_m=max(0.,floor_top-(original[2]+min(bounds.values()))),
                spawn_before_m=original[2],spawn_after_m=new[2],calculated_lift_m=lift,
                clearance_m=CLEARANCE_M,truth_input=False)

def main():
    p=argparse.ArgumentParser();p.add_argument("--world",type=Path,required=True);p.add_argument("--control",choices=("original","lifted"),required=True);a=p.parse_args()
    root=ET.parse(a.world).getroot();report=apply(root,a.control)
    if a.control=="lifted":
        ET.indent(root);a.world.write_text(ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n")
    a.world.with_name("spawn-control.json").write_text(json.dumps(report,indent=2)+"\n")
    print("SPAWN_CLEARANCE",json.dumps(report,allow_nan=False),flush=True)
if __name__=="__main__":main()
