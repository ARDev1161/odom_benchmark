"""Opt-in Waffle Pi downward-camera pilot, no physics changes to common floor."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import random
from turtlebot3 import compose, MODEL_PATH
from worlds import NAMES

WIDTH, HEIGHT, HFOV = 320, 240, 1.2
# Body frame, horizontal virtual flow sensor at camera origin.
MOUNT_X, MOUNT_Z, FLOOR_DISTANCE = .17, .09, .10

def full_texture(world,output,seed):
    # One plane, one deterministic unique texture. No collisions or geometry
    # changes. Avoid millions of visual entities for long trajectories.
    import cv2
    import numpy as np
    rng=np.random.default_rng(seed)
    size=4096
    low=rng.integers(95,180,(1024,1024),dtype=np.uint8)
    texture=cv2.resize(low,(size,size),interpolation=cv2.INTER_LINEAR)
    # Fine speckle plus independent high contrast features (roughly 1–4 cm).
    for _ in range(85000):
        x,y=map(int,rng.integers(0,size,2))
        w,h=map(int,rng.integers(1,5,2))
        cv2.rectangle(texture,(x,y),(min(size-1,x+w),min(size-1,y+h)),
                      int(rng.integers(20,235)),-1)
    path=output.with_name("floor_texture.png").resolve()
    if not cv2.imwrite(str(path),cv2.cvtColor(texture,cv2.COLOR_GRAY2BGR)):
        raise RuntimeError("texture write failed")
    # Remove only old non-collision floor tiles. A flat texture overlay
    # leaves floor, obstacles, friction patches and ramp physics untouched.
    for model in list(world.findall("model")):
        if model.get("name","").startswith("tile_"):world.remove(model)
    model=ET.SubElement(world,"model",name="flow_full_texture")
    ET.SubElement(model,"static").text="true"
    link=ET.SubElement(model,"link",name="texture")
    v=ET.SubElement(link,"visual",name="plane")
    ET.SubElement(v,"pose").text="0 0 .002 0 0 0"
    plane=ET.SubElement(ET.SubElement(v,"geometry"),"plane")
    ET.SubElement(plane,"normal").text="0 0 1"
    ET.SubElement(plane,"size").text="24 24"
    mat=ET.SubElement(v,"material")
    ET.SubElement(mat,"ambient").text="1 1 1 1"
    ET.SubElement(mat,"diffuse").text="1 1 1 1"
    metal=ET.SubElement(ET.SubElement(mat,"pbr"),"metal")
    ET.SubElement(metal,"albedo_map").text=str(path)
    ET.SubElement(metal,"metalness").text="0"
    ET.SubElement(metal,"roughness").text="1"

def make(upstream, output, textured=True, name="calibration_arena", full=False, seed=311):
    root=ET.fromstring(compose(name,upstream/MODEL_PATH))
    world=root.find("world")
    robot=world.find("model[@name='turtlebot3_waffle_pi']")
    link=robot.find("link[@name='base_link']")
    sensor=ET.fromstring(f"""<sensor name="down_flow" type="camera">
      <pose>{MOUNT_X} 0 {MOUNT_Z} 0 1.5707963267948966 0</pose>
      <always_on>true</always_on><update_rate>20</update_rate>
      <topic>down_flow/image</topic><gz_frame_id>down_flow</gz_frame_id>
      <camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{WIDTH}</width>
      <height>{HEIGHT}</height><format>R8G8B8</format></image>
      <clip><near>0.015</near><far>2</far></clip></camera></sensor>""")
    link.append(sensor)
    if textured and full:
        full_texture(world,output,seed)
    elif textured:
        # Deterministic unregistered floor texture, only for this pilot. One
        # static link with many non-collision visuals, no map fed to producer.
        model=ET.SubElement(world,"model",name="flow_texture")
        ET.SubElement(model,"static").text="true"
        ground=ET.SubElement(model,"link",name="texture")
        rng=random.Random(311)
        for i in range(40):
            for j in range(40):
                x=-.4+i*.045+rng.uniform(-.009,.009)
                y=-.4+j*.045+rng.uniform(-.009,.009)
                w,h=rng.uniform(.012,.026),rng.uniform(.012,.026)
                value=rng.uniform(.04,.34)
                v=ET.SubElement(ground,"visual",name=f"dot_{i}_{j}")
                ET.SubElement(v,"pose").text=f"{x} {y} .003 0 0 0"
                ET.SubElement(ET.SubElement(ET.SubElement(v,"geometry"),"box"),"size").text=f"{w} {h} .001"
                mat=ET.SubElement(v,"material")
                for tag in ("ambient","diffuse"):
                    ET.SubElement(mat,tag).text=f"{value} {value} {value} 1"
    ET.indent(root)
    output.write_text(ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--upstream",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--blank",action="store_true")
    p.add_argument("--world",choices=NAMES,default="calibration_arena")
    p.add_argument("--full-texture",action="store_true")
    p.add_argument("--texture-seed",type=int,default=311)
    a=p.parse_args();make(a.upstream,a.output,not a.blank,a.world,a.full_texture,a.texture_seed)
