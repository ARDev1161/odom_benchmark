"""Prepare only a throwaway Hexapod simulator checkout and floor SDF."""
import argparse
import re
from pathlib import Path
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape, quoteattr

from contact_capture import LEGS, patch_xacro


def instrument_xacro(source, plugin, output, low_mu, pulse_mode=None):
    source = patch_xacro(source)
    if low_mu:
        old = "<mu1>1.5</mu1>\n    <mu2>1.5</mu2>"
        if source.count(old) != 1:
            raise ValueError("expected pinned experiment foot-friction values")
        source = source.replace(old, "<mu1>0.05</mu1>\n    <mu2>0.05</mu2>")
    params = [f"<output>{escape(str(output))}</output>"]
    if pulse_mode is not None:
        if pulse_mode not in ("control", "pulse"):
            raise ValueError("invalid unloading arm")
        if '<origin xyz="0 0 0" rpy="0 0 0"/>\n      <geometry><sphere radius="0.013"/></geometry>' not in source:
            raise ValueError("expected pinned 13 mm foot-pad sphere at link origin")
        schedule = escape(str(output.with_name("pulse_schedule.txt")))
        params.extend((f"<pulse_schedule>{schedule}</pulse_schedule>",
                       f"<enable_pulse>{str(pulse_mode == 'pulse').lower()}</enable_pulse>"))
    for leg in LEGS:
        params.extend((f"<{leg}_link>{leg}_foot</{leg}_link>",
                       f"<{leg}_collision>{leg}_foot_collision_collision</{leg}_collision>"))
    tag = ('<gazebo><plugin name="m11::HexapodMaterialSlip" filename='
           + quoteattr(str(plugin)) + '>' + "".join(params) + '</plugin></gazebo>')
    if source.count("</robot>") != 1:
        raise ValueError("expected pinned xacro robot root")
    source = source.replace("</robot>", tag + "\n</robot>")
    ET.fromstring(source)
    return source


def instrument_world(source, low_mu):
    # Installed empty.sdf documents gz CLI --flags in a comment; libsdformat
    # accepts them but strict XML parsers reject embedded double hyphens.
    root = ET.fromstring(re.sub(r'<!--.*?-->', '', source, flags=re.S))
    world = root.find("world[@name='empty']")
    ground = world.find("model[@name='ground_plane']")
    link = ground.find("link[@name='link']")
    floor = link.find("collision[@name='collision']")
    if (ground.findtext("static") != "true" or
            [float(x) for x in floor.findtext("geometry/plane/normal", "").split()] != [0., 0., 1.]
            or any(any(float(s) != 0 for s in e.findtext("pose", "").split())
                   for e in (ground, link, floor))):
        raise ValueError("expected stationary world-aligned ground plane")
    if low_mu:
        if floor.find("surface") is not None:
            raise ValueError("unexpected existing floor surface")
        ode = ET.SubElement(ET.SubElement(ET.SubElement(floor, "surface"), "friction"), "ode")
        for axis in ("mu", "mu2"):
            ET.SubElement(ode, axis).text = "0.05"
    return ET.tostring(root, encoding="unicode")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("xacro", "installed_empty_world", "test_world", "plugin", "samples"):
        p.add_argument(name, type=Path)
    p.add_argument("surface", choices=("nominal", "low_mu"))
    p.add_argument("--pulse-mode", choices=("control", "pulse"))
    a = p.parse_args()
    low_mu = a.surface == "low_mu"
    model = instrument_xacro(a.xacro.read_text(), a.plugin.resolve(strict=True), a.samples.resolve(), low_mu, a.pulse_mode)
    world = instrument_world(a.installed_empty_world.read_text(), low_mu)
    a.xacro.write_text(model)
    a.test_world.write_text(world)


if __name__ == "__main__":
    main()
