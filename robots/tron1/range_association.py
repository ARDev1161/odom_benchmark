"""Offline-only three-point surface geometry trial; no truth in observation."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from passive_range import dot, rotate

PROFILES={'association_wall':(-13,3.8,2_000_000),
          'association_panel':(-13,3.8,2_000_000)}
MOUNTS=((.24,-.12,0.),(.24,.12,0.),(.24,0.,.2))
AXES=((1.,0.,0.),(1.,0.,0.),(math.cos(math.radians(12)),0.,math.sin(math.radians(12))))
SENSOR_NAMES=('wall_range_a','wall_range_b','wall_range_c')

def geometry(profile):
    a,front,_=PROFILES[profile]; angle=math.radians(a)
    return (math.cos(angle),math.sin(angle),0.),front

def fixture_xml(path,profile):
    node=ET.parse(path).getroot()
    compiler=node.find('compiler')
    compiler.set('meshdir',str((path.parent/compiler.get('meshdir')).resolve()))
    n,front=geometry(profile)
    world=node.find('worldbody')
    def panel(name,offset,z,half_h,half_w):
        xyz=[n[0]*(offset+.05),n[1]*(offset+.05),z]
        ET.SubElement(world,'geom',name=name,type='box',size=f'.05 {half_w} {half_h}',
                      pos=' '.join(map(str,xyz)),euler=f'0 0 {math.radians(PROFILES[profile][0])}',
                      contype='0',conaffinity='0',rgba='.6 .7 .8 1')
    panel('range_reflector',front,1.5,1.5,7.)
    if profile=='association_panel':
        panel('nearer_parallel_panel',2.65,1.5,1.5,7.)
    base=world.find("body[@name='base_Link']")
    for name,mount,axis in zip(SENSOR_NAMES,MOUNTS,AXES,strict=True):
        ET.SubElement(base,'site', name=name,pos=' '.join(map(str,mount)),zaxis=' '.join(map(str,axis)))
        ET.SubElement(node.find('sensor'),'rangefinder',name=name,site=name)
    return ET.tostring(node,encoding='unicode')

def observe(q,ds,profile,three):
    n,front=geometry(profile)
    if len(q)!=4 or len(ds)!=3 or not math.isclose(math.hypot(*q),1,abs_tol=1e-6):
        raise ValueError('invalid observation')
    count=3 if three else 2
    pts=[]
    for m,a,d in zip(MOUNTS[:count],AXES[:count],ds[:count],strict=True):
        if not .05 < d < 7.:
            return None,'range'
        direction=rotate(q,a)
        if dot(n,direction)<.5:
            return None,'incidence'
        pts.append(np.asarray(rotate(q,m))+d*np.asarray(direction))
    xs=[dot(n,p) for p in pts]
    if three:
        cross=np.cross(pts[1]-pts[0],pts[2]-pts[0])
        area=np.linalg.norm(cross)
        if area<.025:
            return None,'degenerate'
        if abs(dot(n,cross))/area < math.cos(math.radians(12)):
            return None,'normal'
    if max(xs)-min(xs) > (.01 if three else .005):
        return None,'spread'
    return front-sum(xs)/count,'accepted'
