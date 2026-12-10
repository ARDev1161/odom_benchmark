"""Offline, contact-conditioned Go2 foot-center velocity hypotheses; no truth input."""

import argparse
from bisect import bisect_right
import json
from pathlib import Path
from xml.dom import minidom
from xml.etree import ElementTree as ET

import numpy as np

LEGS = ("lf", "rf", "lh", "rh")
ARMS = ("exact", "fresh", "fresh_two")
CONTACT_MAX_NS = 4_000_000  # one nominal /joint_states period
JOINT_GAP_NS = 8_000_000
IMU_MAX_NS = 12_000_000
XACRO = "http://www.ros.org/wiki/xacro"


def read(path):
    with path.open() as source:
        return [json.loads(line) for line in source]


def vec(s):
    return np.array([float(x) for x in s.split()])


def rotation(axis, theta):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(theta) * k + (1 - np.cos(theta)) * (k @ k)


def origin(node):
    o = node.find("origin")
    x, y, z = np.eye(3)
    r, p, w = vec(o.get("rpy", "0 0 0"))
    return vec(o.get("xyz", "0 0 0")), rotation(z, w) @ rotation(y, p) @ rotation(x, r)


def pinned_geometry(directory):
    """Expand just the leg xacros, preserving their real attachments and IMU joint."""
    import xacro
    robot = ET.parse(directory / "unitree_go2_robot.xacro").getroot()
    # The remaining top-level includes are unrelated sensors, meshes and plugins.
    keep = [robot.find(f"joint[@name='{j}']") for j in ("floating_base", "imu_joint")]
    calls = robot.findall(f"{{{XACRO}}}leg")
    if any(x is None for x in keep) or sorted(c.get("name") for c in calls) != sorted(LEGS):
        raise ValueError("unexpected pinned base/leg expansion")
    for name in ("const.xacro", "leg.xacro"):
        keep.extend(ET.parse(directory / name).getroot())
    ET.register_namespace("xacro", XACRO)
    body = "".join(ET.tostring(node, encoding="unicode") for node in keep + calls)
    body = body.replace(f' xmlns:xacro="{XACRO}"', "")
    body = body.replace("$(find unitree_go2_description)", str(directory.parent.resolve()))
    doc = minidom.parseString(f'<robot xmlns:xacro="{XACRO}" name="go2">{body}</robot>')
    xacro.process_doc(doc)
    return ET.fromstring(doc.toxml())


def from_urdf(robot):
    def joint(name, parent, child, kind):
        n = robot.find(f"joint[@name='{name}']")
        if (n is None or n.get("type") != kind or n.find("parent").get("link") != parent
                or n.find("child").get("link") != child):
            raise ValueError(f"unexpected joint: {name}")
        t, r = origin(n)
        axis = vec(n.find("axis").get("xyz")) if kind == "revolute" else None
        if axis is not None and not np.isclose(np.linalg.norm(axis), 1):
            raise ValueError(f"nonunit joint axis: {name}")
        return name, t, r, axis

    base = joint("floating_base", "base_link", "trunk", "fixed")
    imu = joint("imu_joint", "trunk", "imu_link", "fixed")
    chains, centers = {}, {}
    for leg in LEGS:
        links = ["trunk"] + [f"{leg}_{n}_link" for n in ("hip", "upper_leg", "lower_leg", "foot")]
        chain = [base]
        for section, parent, child in zip(("hip", "upper_leg", "lower_leg", "foot"), links, links[1:]):
            chain.append(joint(f"{leg}_{section}_joint", parent, child,
                               "fixed" if section == "foot" else "revolute"))
        foot = robot.find(f"link[@name='{links[-1]}']")
        collisions = foot.findall("collision")
        if len(collisions) != 1 or collisions[0].find("geometry/sphere") is None:
            raise ValueError(f"unexpected collision geometry: {leg}")
        centers[leg] = origin(collisions[0])[0]
        chains[leg] = chain

    def foot_center(leg, q):
        pos, orient = np.zeros(3), np.eye(3)
        for name, t, r, axis in chains[leg]:
            pos = pos + orient @ t
            orient = orient @ r
            if axis is not None:
                orient = orient @ rotation(axis, float(q[name]))
        result = pos + orient @ centers[leg]
        if not np.all(np.isfinite(result)):
            raise ValueError("nonfinite FK")
        return result

    return foot_center, base[2] @ imu[2]


def support_at(rows, stamp, max_age):
    i = bisect_right(rows, (stamp, True)) - 1
    if i >= 0 and rows[i][1] and stamp - rows[i][0] <= max_age:
        return stamp - rows[i][0]
    return None


def point_velocity(current, previous, omega, delta_ns):
    """Stationary center approximation: v_base = -(dr/dt + omega × r)."""
    return -((np.asarray(current) - previous) / (delta_ns / 1e9) + np.cross(omega, current))


def estimate(joints, imu, events, fk, imu_to_base=None):
    if imu_to_base is None:
        imu_to_base = np.eye(3)
    if {r["frame"] for r in joints} != {"base_link"} or {r["frame"] for r in imu} != {"imu_link"}:
        raise ValueError("unexpected sensor frames")
    stamps = [r["stamp_ns"] for r in imu]
    contacts = {leg: [] for leg in LEGS}
    for e in events:
        contacts[e["leg"]].append((e["stamp_ns"], e["floor_pairs"] > 0))
    for ts in [stamps, [r["stamp_ns"] for r in joints],
               *([t for t, _ in seq] for seq in contacts.values())]:
        if any(b <= a for a, b in zip(ts, ts[1:])):
            raise ValueError("non-increasing source timestamps")

    for previous, current in zip(joints, joints[1:]):
        stamp = current["stamp_ns"]
        delta = stamp - previous["stamp_ns"]
        i = bisect_right(stamps, stamp) - 1
        imu_age = stamp - stamps[i] if i >= 0 else None
        ages = {leg: support_at(contacts[leg], stamp, CONTACT_MAX_NS) for leg in LEGS}
        result = dict(stamp_ns=stamp, joint_delta_ns=delta, imu_age_ns=imu_age,
                      foot_age_ns=ages, candidates=dict.fromkeys(ARMS), per_foot={})
        if delta > JOINT_GAP_NS:
            result["status"] = "joint_gap"
        elif imu_age is None or imu_age > IMU_MAX_NS:
            result["status"] = "imu_unknown"
        else:
            omega = imu_to_base @ np.asarray(imu[i]["gyro"])
            if not np.all(np.isfinite(omega)):
                raise ValueError("nonfinite gyro")
            for leg, age in ages.items():
                if age is not None:
                    result["per_foot"][leg] = point_velocity(
                        fk(leg, current["position"]), fk(leg, previous["position"]), omega, delta
                    ).tolist()
            v = result["per_foot"]
            exact = [value for leg, value in v.items() if ages[leg] == 0]
            result["status"] = "ok" if v else "support_unknown"
            for arm, values, minimum in (
                ("exact", exact, 1), ("fresh", list(v.values()), 1), ("fresh_two", list(v.values()), 2)
            ):
                if len(values) >= minimum:
                    result["candidates"][arm] = np.median(values, axis=0).tolist()
        yield result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("upstream_urdf", "joints", "imu", "contacts", "output"):
        cli.add_argument(name, type=Path)
    a = cli.parse_args()
    fk, imu_to_base = from_urdf(pinned_geometry(a.upstream_urdf))
    rows = estimate(read(a.joints), read(a.imu), read(a.contacts), fk, imu_to_base)
    with a.output.open("w") as output:
        for r in rows:
            output.write(json.dumps(r, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
