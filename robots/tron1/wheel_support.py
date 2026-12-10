"""Measure rolling support in the pinned MuJoCo fixture, for evaluation only."""
import argparse
import json
import math
from itertools import zip_longest
from pathlib import Path

WHEEL_NAMES = ("wheel_L_Joint", "wheel_R_Joint")
SIDES = ("left", "right")


class SupportProbe:
    def __init__(self, model):
        import mujoco
        import numpy as np

        self.mj, self.np = mujoco, np
        self.floor = model.geom("floor").id
        self.base = model.body("base_Link").id
        self.wheels = {}
        self.geometry = []
        for side, letter, name in zip(SIDES, ("L", "R"), WHEEL_NAMES):
            j = model.joint(name)
            g = model.geom(f"wheel_{letter}_collision")
            axis = j.axis.tolist()
            radius_m = float(g.size[0])
            if (int(j.type[0]) != mujoco.mjtJoint.mjJNT_HINGE
                    or int(g.type[0]) != mujoco.mjtGeom.mjGEOM_CYLINDER
                    or int(g.bodyid[0]) != int(j.bodyid[0])
                    or axis != [0.0, 1.0, 0.0]
                    or not math.isclose(radius_m, .127, abs_tol=1e-9)):
                raise ValueError(f"unexpected pinned wheel geometry: {name}")
            self.wheels[g.id] = (side, j.id, int(g.bodyid[0]))
            self.geometry.append(dict(joint=name, axis=axis, radius_m=radius_m))
        self.point_jac = np.zeros((3, model.nv))
        self.contact_wrench = np.zeros(6)

    def read(self, model, data, stamp_ns):
        # This is physical simulator truth for evaluation, never a sensor.
        out = dict(stamp_ns=stamp_ns, left=None, right=None,
                   base_tilt_rad=math.acos(max(-1., min(1., float(data.xmat[self.base, 8])))))
        for i in range(data.ncon):
            c = data.contact[i]
            if self.floor not in (c.geom1, c.geom2) or c.efc_address < 0:
                continue
            wheel = c.geom2 if c.geom1 == self.floor else c.geom1
            if wheel not in self.wheels:
                continue
            self.mj.mj_contactForce(model, data, i, self.contact_wrench)
            load_n = field_nonnegative(float(self.contact_wrench[0]))
            if load_n == 0.0:
                continue
            side, joint, body = self.wheels[wheel]
            self.mj.mj_jac(model, data, self.point_jac, None, c.pos, body)
            v = self.point_jac @ data.qvel
            normal = c.frame[:3]
            tangential = v - normal * float(normal @ v)
            slip = field_nonnegative(float(self.np.linalg.norm(tangential)))
            axis_z = field_nonnegative(abs(float(data.xaxis[joint, 2])))
            tilt = math.asin(min(1., abs(axis_z)))
            if out[side] is None:
                out[side] = dict(normal_load_n=0., max_slip_m_s=0., axle_tilt_rad=tilt)
            item = out[side]
            item["normal_load_n"] += load_n
            item["max_slip_m_s"] = max(item["max_slip_m_s"], slip)
        return out


def field_nonnegative(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError("invalid evaluator scalar")
    return value


def percentile95(values):
    if not values:
        return None
    return sorted(values)[(95*len(values)+99)//100-1]


def score(summary, sensors, evaluator):
    names = summary["joint_names"]
    if any(names.count(n) != 1 for n in WHEEL_NAMES):
        raise ValueError("missing or duplicate wheel joint")
    geometry = summary["wheel_geometry"]
    if (len(geometry) != 2 or [row["joint"] for row in geometry] != list(WHEEL_NAMES)
            or any(row["axis"] != [0, 1, 0] or row["radius_m"] != .127 for row in geometry)):
        raise ValueError("wrong pinned wheel geometry")
    wheel_indices = [names.index(n) for n in WHEEL_NAMES]
    phases = {}
    previous = -1
    first = None
    for meas, reference in zip_longest(sensors, evaluator):
        if meas is None or reference is None:
            raise ValueError("unequal evaluator and measurement streams")
        stamp = meas["stamp_ns"]
        if type(stamp) is not int or stamp <= previous or stamp != reference["stamp_ns"]:
            raise ValueError("unaligned or non-increasing timestamps")
        previous = stamp
        first = stamp if first is None else first
        section = (stamp - first)//3_000_000_000
        a = phases.setdefault(f"{section*3}_{(section+1)*3}s", dict(
            samples=0, support_counts=dict(neither=0, left_only=0, right_only=0, both=0),
            spin_abs_peak_m_s=dict(left=0., right=0.), max_base_tilt_rad=0.,
            dual_slips=[], axle_tilts=[]))
        a["samples"] += 1
        a["max_base_tilt_rad"] = max(a["max_base_tilt_rad"], field_nonnegative(reference["base_tilt_rad"]))
        support = []
        if len(meas["dq"]) != len(names):
            raise ValueError("wrong joint-rate arity")
        for side, index, wheel in zip(SIDES, wheel_indices, geometry):
            peak = field_nonnegative(abs(meas["dq"][index])*wheel["radius_m"])
            a["spin_abs_peak_m_s"][side] = max(a["spin_abs_peak_m_s"][side], peak)
            obj = reference[side]
            if obj is not None:
                if field_nonnegative(obj["normal_load_n"]) <= 0:
                    raise ValueError("contact must carry positive force")
                support.append(field_nonnegative(obj["max_slip_m_s"]))
                a["axle_tilts"].append(field_nonnegative(obj["axle_tilt_rad"]))
        key = ("both" if len(support) == 2 else "neither" if not support else
               "right_only" if reference["left"] is None else "left_only")
        a["support_counts"][key] += 1
        if key == "both":
            a["dual_slips"].append(max(support))
    if not phases:
        raise ValueError("no matched samples")
    for a in phases.values():
        slips = a.pop("dual_slips")
        a["dual_support_max_contact_slip_m_s"] = max(slips, default=None)
        a["dual_support_p95_contact_slip_m_s"] = percentile95(slips)
        a["supported_max_axle_tilt_rad"] = max(a.pop("axle_tilts"), default=None)
    return dict(estimator_input=False, phases=phases)


def records(file):
    for line in file:
        yield json.loads(line)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    a = p.parse_args()
    with (a.capture / "sensors.jsonl").open() as meas, (a.capture / "wheel_support_eval.jsonl").open() as reference:
        report = score(json.loads((a.capture / "summary.json").read_text()),
                       records(meas), records(reference))
    if list(report["phases"]) != ["0_3s", "3_6s", "6_9s", "9_12s"] or not all(
            phase["samples"] == 1500 and phase["support_counts"]["both"] > 0
            for phase in report["phases"].values()):
        raise ValueError("expected 500 Hz and some dual wheel support in each scenario phase")
    encoded = json.dumps(report, allow_nan=False)
    (a.capture / "wheel_support_report.json").write_text(encoded+"\n")
    print("TRON1_WHEEL_SUPPORT_AUDIT", encoded)


if __name__ == "__main__":
    main()
