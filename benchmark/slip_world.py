"""Explicit SDF friction changes for a short actual physics experiment.
Friction parameters are treatments, not proof of physical slip.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from flow_world import make
from turtlebot3 import assert_imu_origin

ANGULAR_ACCEL_LIMIT_RAD_S2=2.0

PROFILES={"dry":(1.,1.,1.),"low":(.10,1.,1.),"asymmetric":(1.,.08,1.)}
def configure(root,profile,*,legacy_unlimited=False):
    floor,left,right=PROFILES[profile]
    world=root.find("world")
    model=world.find("model[@name='turtlebot3_waffle_pi']")
    assert_imu_origin(model)
    drive=model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    if drive is None:raise ValueError("missing pinned drive")
    if not legacy_unlimited:
        for tag,value in (("max_angular_acceleration",ANGULAR_ACCEL_LIMIT_RAD_S2),("min_angular_acceleration",-ANGULAR_ACCEL_LIMIT_RAD_S2)):
            if drive.find(tag) is not None:raise ValueError("unexpected upstream angular limit")
            ET.SubElement(drive,tag).text=str(value)
    def friction(node,value):
        surface=node.find("surface")
        if surface is None:surface=ET.SubElement(node,"surface")
        f=surface.find("friction")
        if f is None:f=ET.SubElement(surface,"friction")
        ode=f.find("ode")
        if ode is None:ode=ET.SubElement(f,"ode")
        for name in ("mu","mu2"):
            e=ode.find(name)
            if e is None:e=ET.SubElement(ode,name)
            e.text=str(value)
    collisions=world.findall("model[@name='floor']/link/collision")
    if len(collisions)!=1:raise ValueError("floor collision")
    friction(collisions[0],floor)
    for name,v in (("wheel_left_link",left),("wheel_right_link",right)):
        collisions=model.findall(f"link[@name='{name}']/collision")
        if len(collisions)!=1:raise ValueError("wheel collision")
        friction(collisions[0],v)
    return dict(profile=profile,floor_mu=floor,left_mu=left,right_mu=right,
        treatment="SDF ODE friction parameters; verify actual contact slip from reference",
        imu_mount_m=[0.,0.,0.],wheel_radius_m=.033,track_m=.287,
        yaw_rotation_mount="identity",
        angular_accel_limit_rad_s2=None if legacy_unlimited else ANGULAR_ACCEL_LIMIT_RAD_S2)
def main():
    p=argparse.ArgumentParser();p.add_argument("--upstream",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True);p.add_argument("--profile",choices=PROFILES,required=True);p.add_argument("--seed",type=int,default=0);p.add_argument("--legacy-unlimited",action="store_true",help="historical control only");a=p.parse_args()
    make(a.upstream,a.output,True,"calibration_arena",True,311+a.seed)
    root=ET.parse(a.output).getroot();meta=configure(root,a.profile,legacy_unlimited=a.legacy_unlimited)
    ET.indent(root);a.output.write_text(ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n")
    a.output.with_name("slip_treatment.json").write_text(json.dumps(dict(meta,seed=a.seed),indent=2)+"\n")
if __name__=="__main__":main()
