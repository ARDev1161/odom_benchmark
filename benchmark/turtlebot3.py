"""Compose pinned upstream Waffle Pi into each of the common SDF worlds."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from worlds import NAMES, build

REVISION="45633014a14e8f438495b532a723e4ad45cbbd31"
MODEL_PATH="turtlebot3_gazebo/models/turtlebot3_waffle_pi/model.sdf"

def assert_imu_origin(model):
    """Check the pinned model's actual sensor pose, not the joint anchor.

    Default link pose is model-relative; sensor pose is link-relative.
    An SDF joint pose is child-link-relative and does not locate the sensor.
    Fail closed on a changed frame/pose instead of guessing a lever arm.
    """
    for link_name in ("base_footprint", "base_link", "imu_link"):
        link=model.find(f"link[@name='{link_name}']")
        if link is None:
            raise ValueError("missing pinned frame "+link_name)
        node=link.find("pose")
        if node is not None and (node.get("relative_to") or
                [float(x) for x in node.text.split()] != [0.]*6):
            raise ValueError("changed pinned frame "+link_name)
    imu=model.find("link[@name='imu_link']/sensor[@name='tb3_imu']")
    if imu is None or imu.get("type")!="imu":
        raise ValueError("missing pinned IMU sensor")
    node=imu.find("pose")
    if node is not None and (node.get("relative_to") or
            [float(x) for x in node.text.split()] != [0.]*6):
        raise ValueError("changed pinned IMU pose")
    joint=model.find("joint[@name='imu_joint']")
    if (joint is None or joint.get("type")!="fixed" or
            joint.findtext("parent")!="base_link" or joint.findtext("child")!="imu_link"):
        raise ValueError("changed pinned IMU joint")
    return (0.,0.,0.)


def compose(name, model_file):
    root=ET.fromstring(build(name))
    world=root.find("world")
    model=ET.parse(model_file).getroot().find("model")
    if model is None or model.get("name")!="turtlebot3_waffle_pi":
        raise ValueError("expected official Waffle Pi model")
    # Upstream model and drive stay unchanged; only add evaluator truth.
    # No truth or simulator odom bridged into the estimator.
    plugin=ET.SubElement(model,"plugin",filename="gz-sim-pose-publisher-system",name="gz::sim::systems::PosePublisher")
    for key,value in {
        "publish_link_pose":"false","publish_sensor_pose":"false",
        "publish_collision_pose":"false","publish_visual_pose":"false",
        "publish_nested_model_pose":"false","publish_model_pose":"true",
        "use_pose_vector_msg":"true","update_frequency":"50",
        "static_publisher":"false"}.items():
        ET.SubElement(plugin,key).text=value
    world.append(model)
    ET.indent(root)
    return ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n"

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--upstream",type=Path,required=True)
    p.add_argument("--world",choices=NAMES,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    model=a.upstream/MODEL_PATH
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(compose(a.world,model))
    a.output.with_suffix(".manifest.json").write_text(json.dumps({
        "upstream":"ROBOTIS-GIT/turtlebot3_simulations","revision":REVISION,
        "model_sha256":hashlib.sha256(model.read_bytes()).hexdigest(),
        "world_sha256":hashlib.sha256(a.output.read_bytes()).hexdigest(),
        "robot":"turtlebot3","world":a.world},indent=2)+"\n")
if __name__=="__main__":main()
