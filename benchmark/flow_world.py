"""Opt-in Waffle Pi downward-camera pilot, no physics changes to common floor."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import random
from turtlebot3 import compose, MODEL_PATH

WIDTH, HEIGHT, HFOV = 320, 240, 1.2
# Body frame, horizontal virtual flow sensor at camera origin.
MOUNT_X, MOUNT_Z, FLOOR_DISTANCE = .17, .09, .10

def make(upstream, output, textured=True):
    root=ET.fromstring(compose("calibration_arena",upstream/MODEL_PATH))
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
    if textured:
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
    a=p.parse_args();make(a.upstream,a.output,not a.blank)
