"""Offline Hexapod foot-center velocity candidate from measured signals only."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from contact_capture import LEGS, floor_points

BODY = "base_link"
EVAL_PERIOD_NS = 20_000_000
MAX_JOINT_AGE_NS = 20_000_000
MAX_GYRO_AGE_NS = 20_000_000
MAX_FOOT_AGE_NS = 20_000_000
MIN_FEET = 2
MAX_FOOT_SPEED_M_S = 2.0


def axis_rotation(axis, q):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if not np.isfinite(norm) or norm <= 0:
        raise ValueError("invalid joint axis")
    x, y, z = axis = axis / norm
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(q) * skew + (1 - np.cos(q)) * (skew @ skew)


def parse_chain(model, root, tip):
    parents = {}
    for node in model.findall("joint"):
        child = node.find("child").attrib["link"]
        if child in parents:
            raise ValueError(f"duplicate parent for {child}")
        parents[child] = node
    chain = []
    seen = set()
    while tip != root:
        if tip in seen or tip not in parents:
            raise ValueError(f"invalid chain from {root} to {tip}")
        seen.add(tip)
        n = parents[tip]
        kind = n.attrib["type"]
        if kind not in ("fixed", "revolute", "continuous"):
            raise ValueError(f"unhandled joint type {kind}")
        origin = n.find("origin")
        attrs = origin.attrib if origin is not None else {}
        xyz = np.array(list(map(float, attrs.get("xyz", "0 0 0").split())))
        rpy = np.array(list(map(float, attrs.get("rpy", "0 0 0").split())))
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz, rpy]).all():
            raise ValueError("invalid joint origin")
        r = (axis_rotation([0, 0, 1], rpy[2]) @ axis_rotation([0, 1, 0], rpy[1])
             @ axis_rotation([1, 0, 0], rpy[0]))
        axis_node = n.find("axis")
        axis = None if kind == "fixed" else np.array(list(map(float,
            axis_node.attrib["xyz"].split() if axis_node is not None else ["1", "0", "0"])))
        if axis is not None:
            if axis.shape != (3,) or not np.isfinite(axis).all() or not np.linalg.norm(axis) > 0:
                raise ValueError("invalid joint axis")
            axis /= np.linalg.norm(axis)
        chain.append((None if kind == "fixed" else n.attrib["name"], xyz, r, axis))
        tip = n.find("parent").attrib["link"]
    return chain[::-1]


def model_chains(model):
    frames = parse_chain(model, "base_footprint", BODY)
    if len(frames) != 1 or frames[0][0] is not None or not (
            np.array_equal(frames[0][1], np.zeros(3)) and np.array_equal(frames[0][2], np.eye(3))):
        raise ValueError("expected coincident base_footprint and base_link")
    chains = {}
    for leg in LEGS:
        pad = f"{leg}_foot"
        link = model.find(f"./link[@name='{pad}']")
        if link is None or link.find("./collision/geometry/sphere") is None:
            raise ValueError(f"missing spherical pad {pad}")
        origin = link.find("./collision/origin")
        if origin is None or list(map(float, origin.attrib["xyz"].split())) != [0., 0., 0.]:
            raise ValueError(f"pad center must match link origin: {pad}")
        chain = parse_chain(model, BODY, pad)
        if {name for name, *_ in chain if name} != {f"{leg}_{joint}" for joint in ("coxa", "femur", "tibia")}:
            raise ValueError(f"unexpected measured joint chain {pad}")
        chains[leg] = chain
    return chains


def foot_velocity(chain, measured, omega):
    """Body velocity that would keep this foot's center instantaneously fixed."""
    p, r, axes = np.zeros(3), np.eye(3), []
    for name, offset, origin, axis in chain:
        p = p + r @ offset
        r = r @ origin
        if name is not None:
            q, dq = measured[name]
            axes.append((p, r @ axis, dq))
            r = r @ axis_rotation(axis, q)
    jacobian_velocity = sum((dq * np.cross(axis, p - pivot) for pivot, axis, dq in axes),
                            start=np.zeros(3))
    return -jacobian_velocity - np.cross(omega, p)


def stream(rows):
    stamps = [r["stamp_ns"] for r in rows]
    if any(not isinstance(t, int) or t <= 0 for t in stamps) or any(
            a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError("non-increasing or invalid input timestamps")
    return stamps, rows


def latest(series, stamp, max_age):
    stamps, rows = series
    i = bisect_right(stamps, stamp) - 1
    return rows[i] if i >= 0 and stamp - stamps[i] <= max_age else None


def read(path):
    with path.open() as source:
        return [json.loads(line) for line in source]


def xyz(d):
    return np.array([d[k] for k in "xyz"], dtype=float)


def estimates(chains, joint_rows, imu_rows, contact_rows, *, include_support=False):
    joints = stream(joint_rows)
    if not joint_rows:
        raise ValueError("missing joint stream")
    gyro = stream(imu_rows)
    grouped = {leg: [] for leg in LEGS}
    for row in contact_rows:
        leg = row["leg"]
        grouped[leg].append(dict(row, positive=floor_points(leg, row["pairs"]) > 0))
    contacts = {leg: stream(rows) for leg, rows in grouped.items()}
    # Fixed simulator-clock grid; no reference timestamps enter production.
    for t in range(EVAL_PERIOD_NS, joint_rows[-1]["stamp_ns"] + 1, EVAL_PERIOD_NS):
        j = latest(joints, t, MAX_JOINT_AGE_NS)
        row = {"stamp_ns": t, "frame": BODY, "gyro_z_rad_s": None, "gyro_age_ns": None,
               "joint_age_ns": None, "contact_age_ns": {}, "out_of_bounds": [], "velocity_m_s": None}
        if include_support:
            row["support_velocity_m_s"] = {}
        if j is None:
            yield row
            continue
        row["joint_age_ns"] = t - j["stamp_ns"]
        m = j["message"]
        if m["header"]["frame_id"] != BODY:
            raise ValueError("unexpected joint frame")
        names, position, velocity = m["name"], m["position"], m["velocity"]
        if len(set(names)) != len(names) or len(names) != len(position) or len(names) != len(velocity):
            raise ValueError("incomplete or duplicate measured joint position/velocity")
        if not np.isfinite([position, velocity]).all():
            raise ValueError("nonfinite joint position/velocity")
        measured = dict(zip(names, zip(position, velocity)))
        w = latest(gyro, t, MAX_GYRO_AGE_NS)
        if w is not None:
            row["gyro_age_ns"] = t - w["stamp_ns"]
            imu = w["message"]
            omega = xyz(imu["angular_velocity"])
            if imu["header"]["frame_id"] != BODY or not np.isfinite(omega).all():
                raise ValueError("invalid base_link gyro")
            row["gyro_z_rad_s"] = float(omega[2])
            candidates = []
            for leg, chain in chains.items():
                event = latest(contacts[leg], t, MAX_FOOT_AGE_NS)
                if event is None or not event["positive"]:
                    continue  # Unknown support, including a more recent empty event.
                row["contact_age_ns"][leg] = t - event["stamp_ns"]
                v = foot_velocity(chain, measured, omega)
                if np.isfinite(v).all() and np.linalg.norm(v) <= MAX_FOOT_SPEED_M_S:
                    candidates.append(v)
                    if include_support:
                        row["support_velocity_m_s"][leg] = v.tolist()
                else:
                    row["out_of_bounds"].append(leg)
            if len(candidates) >= MIN_FEET:
                row["velocity_m_s"] = np.median(candidates, axis=0).tolist()
        yield row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "joints", "imu", "contacts", "predictions"):
        p.add_argument(name, type=Path)
    p.add_argument("--include-support", action="store_true", help="offline confidence study only")
    a = p.parse_args()
    chains = model_chains(ET.parse(a.urdf).getroot())
    rows = list(estimates(chains, read(a.joints), read(a.imu), read(a.contacts),
                          include_support=a.include_support))
    a.predictions.write_text("".join(json.dumps(row, allow_nan=False) + "\n" for row in rows))


if __name__ == "__main__":
    main()
