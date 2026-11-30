"""Official PX4 X500 with additional evaluator-only pose publisher."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
from worlds import build,NAMES
def compose(world,model_file):
    root=ET.fromstring(build(world));w=root.find("world")
    for plugin,system in (("air-pressure","AirPressure"),("magnetometer","Magnetometer")):
        ET.SubElement(w,"plugin",filename="gz-sim-"+plugin+"-system",name="gz::sim::systems::"+system)
    ET.SubElement(w,"gravity").text="0 0 -9.8"
    ET.SubElement(w,"magnetic_field").text="6e-06 2.3e-05 -4.2e-05"
    ET.SubElement(w,"atmosphere",type="adiabatic")
    ET.SubElement(w.find("spherical_coordinates"),"world_frame_orientation").text="ENU"
    m=ET.parse(model_file).getroot().find("model")
    if m is None or m.attrib.get("name")!="x500":raise ValueError("expected official X500")
    m.set("name","x500_0");ET.SubElement(m,"pose").text="0 0 0.25 0 0 0"
    p=ET.SubElement(m,"plugin",filename="gz-sim-pose-publisher-system",name="gz::sim::systems::PosePublisher")
    for k,v in {"publish_link_pose":"false","publish_sensor_pose":"false","publish_collision_pose":"false","publish_visual_pose":"false","publish_nested_model_pose":"false","publish_model_pose":"true","use_pose_vector_msg":"true","update_frequency":"50","static_publisher":"false"}.items():ET.SubElement(p,k).text=v
    w.append(m);ET.indent(root)
    return ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n"
def main():
    p=argparse.ArgumentParser();p.add_argument("--world",choices=NAMES,required=True);p.add_argument("--model",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();a.output.write_text(compose(a.world,a.model))
if __name__=="__main__":main()
