"""Controlled simulator diagnosis only: physical inertia and caster friction.

No estimator calibration, no truth input, and no claim that uniform shapes are
the real TurtleBot's measured inertias. Each variant changes just one factor.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

CONTROLS=("original","wheel_inertia","caster_inertia","caster_friction","wheel_and_caster_inertia","angular_accel_limit")

def moments(link):
    i=link.find("inertial")
    return {k:float(i.findtext("inertia/"+k)) for k in ("ixx","iyy","izz","ixy","ixz","iyz")}

def set_moments(link, diag):
    i=link.find("inertial/inertia")
    for k,v in zip(("ixx","iyy","izz","ixy","ixz","iyz"),(*diag,0.,0.,0.)):
        i.find(k).text=str(v)

def set_friction(link, value):
    c=link.find("collision")
    s=c.find("surface")
    if s is None:s=ET.SubElement(c,"surface")
    f=s.find("friction")
    if f is None:f=ET.SubElement(s,"friction")
    ode=f.find("ode")
    if ode is None:ode=ET.SubElement(f,"ode")
    for k in ("mu","mu2"):
        e=ode.find(k)
        if e is None:e=ET.SubElement(ode,k)
        e.text=str(value)

def apply(root, control):
    if control not in CONTROLS:raise ValueError("unknown control")
    model=root.find(".//model[@name='turtlebot3_waffle_pi']")
    if model is None:raise ValueError("expected pinned Waffle Pi")
    report={}
    for side in ("left","right"):
        wheel=model.find(f"link[@name='wheel_{side}_link']")
        caster=model.find(f"link[@name='caster_back_{side}_link']")
        if wheel is None or caster is None:raise ValueError("missing contact links")
        m=float(wheel.findtext("inertial/mass"))
        r=float(wheel.findtext("collision/geometry/cylinder/radius"))
        length=float(wheel.findtext("collision/geometry/cylinder/length"))
        # Inertia frame and cylinder frame have equal rotation; their z axes
        # coincide. Verify the pinned frame before replacing moments.
        ip=[float(x) for x in wheel.findtext("inertial/pose").split()]
        cp=[float(x) for x in wheel.findtext("collision/pose").split()]
        if ip!=cp or min(m,r,length)<=0:raise ValueError("wheel frame/geometry changed")
        transverse=m*(3*r*r+length*length)/12
        axial=.5*m*r*r
        before=moments(wheel)
        if control in ("wheel_inertia","wheel_and_caster_inertia"):
            set_moments(wheel,(transverse,transverse,axial))
        report[wheel.get("name")]=dict(mass_kg=m,radius_m=r,length_m=length,
            before=before,after=moments(wheel),uniform_cylinder_reference=[transverse,transverse,axial],
            original_axial_ratio=before["izz"]/axial)
        m=float(caster.findtext("inertial/mass"))
        r=float(caster.findtext("collision/geometry/sphere/radius"))
        uniform=.4*m*r*r
        before=moments(caster)
        if control in ("caster_inertia","wheel_and_caster_inertia"):
            set_moments(caster,(uniform,uniform,uniform))
        if control=="caster_friction":set_friction(caster,.01)
        report[caster.get("name")]=dict(mass_kg=m,radius_m=r,before=before,after=moments(caster),
            uniform_sphere_reference=uniform,original_inertia_ratio=before["izz"]/uniform,
            caster_mu_override=.01 if control=="caster_friction" else None)
    drive=model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    if drive is None:raise ValueError("missing pinned drive")
    if control=="angular_accel_limit":
        for tag,value in (("max_angular_acceleration",2.),("min_angular_acceleration",-2.)):
            if drive.find(tag) is not None:raise ValueError("unexpected existing angular limit")
            ET.SubElement(drive,tag).text=str(value)
    return dict(control=control,links=report,angular_acceleration_limit_rad_s2=2. if control=="angular_accel_limit" else None,
        scope="controlled model sensitivity, not hardware calibration or production change")

def main():
    p=argparse.ArgumentParser();p.add_argument("--world",type=Path,required=True)
    p.add_argument("--control",choices=CONTROLS,required=True);a=p.parse_args()
    root=ET.parse(a.world).getroot()
    report=apply(root,a.control)
    if a.control!="original":
        ET.indent(root);a.world.write_text(ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n")
    a.world.with_name("contact-control.json").write_text(json.dumps(report,indent=2)+"\n")
    print("CONTACT_MODEL_CONTROL",json.dumps(report),flush=True)
if __name__=="__main__":main()
