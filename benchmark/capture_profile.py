"""Validate the physical downward-camera variant without reading evaluator truth.
Only fixture identity and acquisition metadata, never derived motion.
"""
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def evidence(root,meta,robot,profile,world):
    if profile not in ("nominal","downward_camera"):
        raise ValueError("unknown capture profile")
    counts=meta.get("counts",{})
    camera=counts.get("/down_flow/image",0)
    if profile=="nominal":
        if camera or (root/"floor_texture.png").exists():
            raise ValueError("downward-camera capture mislabeled nominal")
        return {}
    if robot!="turtlebot3" or type(camera) is not int or camera<20:
        raise ValueError("downward-camera physical stream missing")
    frames=meta.get("frames",{}).get("/down_flow/image",[])
    if len(frames)!=1 or not frames[0]:
        raise ValueError("downward-camera frame identity")
    paths=["world.sdf","floor_texture.png"]
    if any(not (root/p).is_file() or (root/p).stat().st_size==0 for p in paths):
        raise ValueError("missing textured fixture")
    try:
        w=ET.parse(root/"world.sdf").getroot().find("world")
        if w is None or w.get("name")!=world:
            raise ValueError("fixture world identity")
        model=w.find("model[@name='turtlebot3_waffle_pi']")
        if model is None:raise ValueError("fixture robot missing")
        s=model.findall("link/sensor[@name='down_flow']")
        if len(s)!=1 or s[0].get("type")!="camera" or s[0].findtext("topic")!="down_flow/image":
            raise ValueError("fixture camera identity")
        texture=w.find("model[@name='flow_full_texture']")
        if texture is None:raise ValueError("full-route textured fixture missing")
        maps=texture.findall(".//albedo_map")
        if len(maps)!=1 or Path(maps[0].text or "").name!="floor_texture.png":
            raise ValueError("fixture texture identity")
    except ET.ParseError as e:
        raise ValueError("invalid generated SDF") from e
    return {p:sha(root/p) for p in paths}
