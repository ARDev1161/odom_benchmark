"""Evaluation-only contact audit for the single-cylinder R100 mecanum approximation."""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import re
from xml.sax.saxutils import escape, quoteattr
import xml.etree.ElementTree as ET

SIDE = {"front_left": -1, "front_right": 1, "rear_left": 1, "rear_right": -1}
SIGN = 0.05  # descriptive m/s threshold; never a production detector
GZ_NS = "http://gazebosim.org/schema"


def parse_native(sdf):
    # libsdformat print can preserve namespaced extensions without adding xmlns.
    # Retain every raw byte on disk; this wrapper is for read-only XML audit.
    body = re.sub(r"^\s*<\?xml[^?]*\?>", "", sdf, count=1)
    return ET.fromstring(f'<audit xmlns:gz="{GZ_NS}">{body}</audit>').find("sdf")


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def unit(a):
    scale = math.sqrt(dot(a, a))
    if scale <= 1e-12:
        raise ValueError("degenerate direction")
    return tuple(v/scale for v in a)


def project(v, w, origin, point, normal, drive):
    if any(len(a) != 3 or not all(map(math.isfinite, a)) for a in (v, w, origin, point, normal, drive)):
        raise ValueError("missing/invalid same-step contact or body state")
    n = unit(normal)
    if abs(n[2]) < .9:
        raise ValueError("non-top floor normal")
    if n[2] < 0:
        n = tuple(-x for x in n)
    d = unit(tuple(x-dot(drive, n)*y for x, y in zip(drive, n)))
    t = cross(n, d)
    r = tuple(x-y for x, y in zip(point, origin))
    s = tuple(x+y for x, y in zip(v, cross(w, r)))
    return dot(d, s), dot(t, s)


def audit(urdf, sdf):
    """Read both expanded robot XMLs; report conversion, not proof of physics enforcement."""
    generated = ET.fromstring(urdf)
    model = parse_native(sdf).find("model")
    if model is None or len([e for e in model.findall("link") if "roller" in e.get("name", "").lower()]):
        raise ValueError("expected a single model without explicit roller links")
    if model.find("link[@name='base_link']") is None:
        raise ValueError("no base frame for the configured axes")
    result = {}
    for wheel, side in SIDE.items():
        link = wheel + "_wheel_link"
        collisions = model.findall(f"link[@name='{link}']/collision")
        if len(collisions) != 1 or collisions[0].find("geometry/cylinder") is None:
            raise ValueError(f"{wheel}: expected exactly one cylindrical native collision")
        declaration = generated.find(f"gazebo[@reference='{link}']/collision/surface/friction/ode")
        axis = declaration.find("fdir1")
        if (declaration.findtext("mu") is None or float(declaration.findtext("mu")) != 1.0
                or float(declaration.findtext("mu2")) != 0.0
                or axis.get(f"{{{GZ_NS}}}expressed_in") != "base_link"
                or [float(x) for x in axis.text.split()] != [1., side, 0.]):
            raise ValueError(f"{wheel}: upstream anisotropic approximation changed")
        collision = collisions[0]
        native = collision.find("surface/friction/ode")
        native_axis = native.find("fdir1") if native is not None else None
        result[wheel] = {"link": link, "collision": collision.attrib["name"],
                         "declared_base_link_dir": [1, side, 0],
                         "native_fdir_frame": native_axis.get(f"{{{GZ_NS}}}expressed_in") if native_axis is not None else None,
                         "native_ode_xml": ET.tostring(native, encoding="unicode") if native is not None else None}
    return result


def setup(xacro, urdf, sdf, world, plugin, samples, surface):
    axes = audit(urdf.read_text(), sdf.read_text())
    xacro_text = xacro.read_text()
    if xacro_text.count("</robot>") != 1:
        raise ValueError("expected one generated robot root")
    sensors = []
    for wheel, fields in axes.items():
        sensors.append(f'<gazebo reference={quoteattr(fields["link"])}>'
                       f'<sensor name="{wheel}_floor_audit" type="contact"><always_on>true</always_on>'
                       f'<contact><collision>{escape(fields["collision"])}</collision></contact></sensor></gazebo>')
    params = [f'<output>{escape(str(samples))}</output>']
    for wheel, fields in axes.items():
        for field in ("link", "collision"):
            params.append(f'<{wheel}_{field}>{escape(fields[field])}</{wheel}_{field}>')
    system = ('<gazebo><plugin name="m11::RidgebackMaterialSlip" filename=' + quoteattr(str(plugin))
              + '>' + ''.join(params) + '</plugin></gazebo>')
    edited = xacro_text.replace("</robot>", "\n".join(sensors+[system, "</robot>"]))
    ET.fromstring(edited)
    root = ET.parse(world)
    floor = root.find("world/model[@name='floor']")
    collision = floor.find("link[@name='link']/collision[@name='collision']")
    pose = [float(x) for x in floor.findtext("pose").split()]
    if (floor.findtext("static") != "true" or pose[3:] != [0., 0., 0.]
            or collision.find("geometry/box") is None or collision.find("pose") is not None
            or floor.find("link/pose") is not None):
        raise ValueError("expected static, world-aligned box floor")
    if surface == "low_mu":
        ode = collision.find("surface/friction/ode")
        for prop in ("mu", "mu2"):
            if float(ode.findtext(prop)) != 1.:
                raise ValueError("unexpected nominal floor friction")
            ode.find(prop).text = "0.05"
    xacro.write_text(edited)
    root.write(world, encoding="utf-8", xml_declaration=True)
    (samples.parent/"model-audit.json").write_text(json.dumps(axes, indent=2)+"\n")


def quantile(x, p):
    ordered = sorted(x)
    if not ordered:
        return None
    return ordered[min(len(ordered)-1, math.ceil(p*len(ordered))-1)]


def summarize(samples, motion):
    counts = defaultdict(Counter)
    driven, free = defaultdict(list), defaultdict(list)
    last_tick = {}
    previous_contact = {}
    with samples.open() as f:
        for line in f:
            row = json.loads(line)
            wheel, tick = row["leg"], int(row["tick"])
            if wheel not in SIDE or tick <= last_tick.get(wheel, -1):
                raise ValueError(f"unexpected or nonmonotonic sample: {wheel} {tick}")
            last_tick[wheel] = tick
            stamp = int(row["stamp_ns"])
            if not motion[0] <= stamp <= motion[1]:
                continue
            counts[wheel][row["state"]] += 1
            if row["state"] not in ("contact", "contact_no_twist"):
                continue
            persist = previous_contact.get(wheel) == tick-1
            previous_contact[wheel] = tick
            points = []
            for p, n in row["points"]:
                try:
                    points.append(project(row.get("linear", []), row.get("angular", []),
                                          row.get("origin", []), p, n, row.get("drive", [])))
                except ValueError:
                    continue
            if not points:
                counts[wheel]["contact_without_usable_point"] += 1
            elif persist:
                counts[wheel]["persistent_valid"] += 1
                driven[wheel].append(max(abs(d) for d, _ in points))
                free[wheel].append(max(abs(v) for _, v in points))
    return {w: {"states": dict(counts[w]), "drive_p50_m_s": quantile(driven[w], .5),
                "drive_p95_m_s": quantile(driven[w], .95),
                "free_p95_m_s": quantile(free[w], .95),
                "drive_gt_0_05_m_s": sum(v>SIGN for v in driven[w])} for w in SIDE}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    cmd = p.add_subparsers(dest="cmd", required=True)
    s = cmd.add_parser("setup")
    for name in ("xacro", "urdf", "sdf", "world", "plugin", "samples"):
        s.add_argument(name, type=Path)
    s.add_argument("surface", choices=("nominal", "low_mu"))
    e = cmd.add_parser("score")
    e.add_argument("recording", type=Path)
    e.add_argument("samples", type=Path)
    args = p.parse_args()
    if args.cmd == "setup":
        setup(args.xacro, args.urdf, args.sdf, args.world, args.plugin.resolve(strict=True),
              args.samples.resolve(), args.surface)
        return
    path = args.recording
    report = json.loads((path/"recording.json").read_text())
    motion = [report["motion_start_ns"], report["motion_end_ns"]]
    if any(x is None for x in motion) or motion[1] <= motion[0]:
        raise ValueError("recording did not start a valid control window")
    result = summarize(args.samples, motion)
    result_path = path/"material-score.json"
    result_path.write_text(json.dumps(result, indent=2)+"\n")
    print(result_path.read_text())
    if any(v["states"].get("persistent_valid", 0)<100 for v in result.values()):
        raise ValueError("insufficient native persistent wheel/floor contact; not a slip measurement")


if __name__ == "__main__":
    main()
