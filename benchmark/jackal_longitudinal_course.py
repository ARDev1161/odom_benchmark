"""Opt-in Gazebo-only longitudinal Jackal capture. No estimation or robot I/O."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from worlds import box

ARMS = ("flat", "incline", "downhill")
SEED = 83
RAMP_LENGTH = 4.
SLOPE = math.radians(6)
RAMP_START = 1.05
DURATION = 12.0
PROFILE = ((0.,0.),(1.5,0.),(2.5,.4),(6.8,.4),(7.6,0.),
           (8.5,0.),(9.5,.3),(10.5,.3),(11.,0.),(DURATION,0.))

def approach(elapsed):
    for (a,u),(b,v) in zip(PROFILE,PROFILE[1:]):
        if a <= elapsed < b:
            return u+(v-u)*(elapsed-a)/(b-a)
    return 0.

def spawn_z(arm):
    if arm not in ARMS:
        raise ValueError("unknown longitudinal capture arm")
    return .15 + (RAMP_LENGTH * math.sin(SLOPE) if arm == "downhill" else 0.)

def install(path, arm):
    if arm not in ARMS:
        raise ValueError("unknown longitudinal capture arm")
    root=ET.parse(path)
    world=root.getroot().find("world")
    if world is None or world.get("name")!="calibration_arena" or world.find("model[@name='longitudinal_ramp']") is not None:
        raise ValueError("expected an untouched calibration arena")
    if arm=="flat":
        return
    theta=SLOPE
    length,width,height=RAMP_LENGTH,2.4,.22
    if arm == "downhill":
        high=length*math.sin(theta)
        start=-2.
        box(world,"descent_deck",((start+RAMP_START)/2,0.,high/2),
            (RAMP_START-start,width,high),"0.49 0.49 0.43 1",friction=1.)
        center=(RAMP_START+(length*math.cos(theta)-height*math.sin(theta))/2,
                0.,(high-height*math.cos(theta))/2)
        box(world,"longitudinal_ramp",center,(length,width,height),"0.49 0.49 0.43 1",
            rotation=(0.,theta,0.),friction=1.)
        ET.indent(root)
        root.write(path,encoding="utf-8",xml_declaration=True)
        return
    # The uphill top face starts exactly at floor level. Its thickness
    # lies underneath the floor at entry; no step is introduced there.
    center=(RAMP_START+(length*math.cos(theta)+height*math.sin(theta))/2,
            0.,(length*math.sin(theta)-height*math.cos(theta))/2)
    box(world,"longitudinal_ramp",center,(length,width,height),"0.49 0.49 0.43 1",
        rotation=(0.,-theta,0.),friction=1.)
    ET.indent(root)
    root.write(path,encoding="utf-8",xml_declaration=True)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("arm",choices=ARMS)
    p.add_argument("sdf",type=Path)
    a=p.parse_args()
    install(a.sdf,a.arm)
