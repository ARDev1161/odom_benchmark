"""Optional simulation-only, surveyed-plane range observation."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from wheel_kinematics import cross

PROFILES = {"square": (0, 3.25, 0), "oblique": (25, 3.75, 4_000_000),
            "holdout_flat": (17, 4.3, 6_000_000),
            "holdout_raised": (17, 4.3, 6_000_000)}
RATE_NS = 10_000_000
WHEEL_NS = 2_000_000
MOUNTS = ((.24, -.12, 0.), (.24, .12, 0.))
SENSOR_NAMES = ("wall_range_a", "wall_range_b")


def geometry(profile):
    degrees, front, _ = PROFILES[profile]
    yaw = math.radians(degrees)
    return (math.cos(yaw), math.sin(yaw), 0.), front


def ray_axis(profile):
    elevation = math.radians(24) if profile == "holdout_raised" else 0.
    return math.cos(elevation), 0., math.sin(elevation)


def fixture_xml(path, profile):
    """Return a new scene string; no edit or asset copy in the vendor checkout."""
    model = ET.parse(path).getroot()
    compiler = model.find("compiler")
    compiler.set("meshdir", str((path.parent / compiler.get("meshdir")).resolve()))
    n, front = geometry(profile)
    # A 10 cm thick box; its near face is the surveyed plane. It cannot
    # collide and is a stock ray target, not an actor controlled by truth.
    pos = [v * (front + .05) for v in n[:2]] + [1.5]
    ET.SubElement(model.find("worldbody"), "geom", name="range_reflector",
                  type="box", size=".05 7 1.5", pos=" ".join(map(str, pos)),
                  euler=f"0 0 {math.radians(PROFILES[profile][0])}",
                  contype="0", conaffinity="0", rgba=".6 .7 .8 1")
    base = model.find("worldbody/body[@name='base_Link']")
    for name, pos in zip(SENSOR_NAMES, MOUNTS, strict=True):
        ET.SubElement(base, "site", name=name, pos=" ".join(map(str, pos)), zaxis=" ".join(map(str, ray_axis(profile))))
        ET.SubElement(model.find("sensor"), "rangefinder", name=name, site=name)
    return ET.tostring(model, encoding="unicode")


def rotate(q, v):
    u = q[1:]
    c = cross(u, v)
    return [x + 2 * (q[0] * y + z) for x, y, z in zip(v, c, cross(u, c), strict=True)]


def dot(a, b):
    return sum(x*y for x, y in zip(a, b, strict=True))


def projected_position(q, distances, profile):
    """Project robot origin along the surveyed normal from ranges + measured IMU."""
    if len(q) != 4 or not math.isclose(math.hypot(*q), 1, abs_tol=1e-6):
        raise ValueError("invalid IMU quaternion")
    n, front = geometry(profile)
    incidence = dot(n, rotate(q, ray_axis(profile)))
    if incidence < .5 or len(distances) != 2 or not all(0.05 < d < 7 for d in distances):
        return None
    projected = [front - dot(n, rotate(q, mount)) - d * incidence
                 for d, mount in zip(distances, MOUNTS, strict=True)]
    if abs(projected[0] - projected[1]) > .005:
        return None
    return sum(projected) / len(projected)


def wheel_dwell(wheels, end):
    """Frozen #134 wheel-agreement baseline at the range completion tick."""
    window = wheels[max(0, end-10):end+1]
    return len(window) == 11 and all(w["articulated_xyz_m_s"] is not None and
                                    w["left_right_delta_m_s"] <= .15 for w in window)


def compare(rays, wheels, profile):
    """Causal, sparse comparison against wheel projection held across each interval."""
    n, _ = geometry(profile)
    if any(w["stamp_ns"] != i*WHEEL_NS for i, w in enumerate(wheels)):
        raise ValueError("unexpected wheel clock")
    out = []
    phase = PROFILES[profile][2]
    previous = None
    for i, row in enumerate(rays):
        stamp = row["stamp_ns"]
        if set(row) != {"stamp_ns", "imu_quat_wxyz", "range_m"} or stamp != phase + i*RATE_NS:
            raise ValueError("unexpected range fields or clock")
        q = row["imu_quat_wxyz"]
        p = projected_position(q, row["range_m"], profile)
        if previous is not None and p is not None and previous[0] is not None:
            start = (stamp - RATE_NS)//WHEEL_NS
            end = stamp//WHEEL_NS
            values = [w["articulated_xyz_m_s"] for w in wheels[start:end]]
            if len(values) != RATE_NS//WHEEL_NS:
                raise ValueError("wheel interval unavailable")
            rv = (p - previous[0]) / (RATE_NS * 1e-9)
            # Interval attitude approximation from the previous endpoint only:
            # no future quaternion and no truth; adequate only for this pilot.
            wv = (sum(dot(n, rotate(previous[1], v)) for v in values) / len(values)
                  if all(v is not None for v in values) else None)
            out.append(dict(stamp_ns=stamp, range_normal_m_s=rv, wheel_normal_m_s=wv,
                            baseline_dwell=wheel_dwell(wheels, end),
                            disagrees=abs(rv - wv) > .08 if wv is not None else None))
        previous = p, q
    return out


def label_contact(row):
    supports = [row[side] for side in ("left", "right")]
    if all(s is not None and s["normal_load_n"] > 0 for s in supports):
        slip = [s["max_slip_m_s"] for s in supports]
        if min(slip) >= .08:
            return "both_slipping"
        if max(slip) < .08:
            return "both_low_slip"
    return "other"


def audit_fast_clock(decisions, wheels, contacts, profile, lo, hi):
    """For audit, hold the last range comparison up to the next scheduled ray."""
    by_stamp = {d["stamp_ns"]: d for d in decisions}
    phase = PROFILES[profile][2]
    report = {label: dict(baseline_admitted=0, had_comparison=0, flagged=0)
              for label in ("both_slipping", "both_low_slip", "other")}
    for i in range(lo*1_000_000//WHEEL_NS, hi*1_000_000//WHEEL_NS):
        if not wheel_dwell(wheels, i):
            continue
        stamp = i * WHEEL_NS
        d = by_stamp.get(stamp - (stamp-phase) % RATE_NS)
        row = report[label_contact(contacts[i])]
        row["baseline_admitted"] += 1
        row["had_comparison"] += d is not None and d["disagrees"] is not None
        row["flagged"] += d is not None and d["disagrees"] is True
    return report


def evaluate(decisions, wheels, truth, contacts, profile):
    """Score only after causal construction; no truth enters compare()."""
    n, _ = geometry(profile)
    if not len(wheels) == len(truth) == len(contacts) or any(
            t["stamp_ns"] != i*WHEEL_NS or c["stamp_ns"] != i*WHEEL_NS
            for i, (t, c) in enumerate(zip(truth, contacts, strict=True))):
        raise ValueError("unaligned evaluator clock")
    result = {}
    for lo, hi in ((3500, 4000), (4000, 4250), (4250, 5000)):
        planned = [ns for ns in range(PROFILES[profile][2], hi*1_000_000, RATE_NS)
                   if ns >= lo*1_000_000]
        pair = [d for d in decisions if lo*1_000_000 <= d["stamp_ns"] < hi*1_000_000]
        range_errors, wheel_errors = [], []
        labels = {"both_slipping": [0, 0], "both_low_slip": [0, 0], "other": [0, 0]}
        admitted = {label: [0, 0] for label in labels}
        for d in pair:
            i = d["stamp_ns"] // WHEEL_NS
            j = i - RATE_NS // WHEEL_NS
            tr = dot(n, [b - a for a, b in zip(truth[j]["position"], truth[i]["position"], strict=True)]) / (RATE_NS * 1e-9)
            label = label_contact(contacts[i])
            labels[label][0] += 1
            labels[label][1] += d["disagrees"] is True
            if d["baseline_dwell"]:
                admitted[label][0] += 1
                admitted[label][1] += d["disagrees"] is True
            range_errors.append((d["range_normal_m_s"] - tr)**2)
            if d["wheel_normal_m_s"] is not None:
                wheel_errors.append((d["wheel_normal_m_s"] - tr)**2)
        rms = lambda errors: math.sqrt(sum(errors) / len(errors)) if errors else None
        result[f"{lo}:{hi}"] = dict(planned=len(planned), valid_range=len(pair),
            comparable_wheel=len(wheel_errors), labels_n_flagged=labels,
            baseline_admitted_n_flagged=admitted,
            fast_clock=audit_fast_clock(decisions, wheels, contacts, profile, lo, hi),
            range_rmse_m_s=rms(range_errors), wheel_rmse_m_s=rms(wheel_errors))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("profile", choices=PROFILES)
    a = p.parse_args()
    def load(name):
        return [json.loads(line) for line in (a.capture / (name + ".jsonl")).read_text().splitlines()]
    wheels = load("wheel_kinematics")
    d = compare(load("range_observations"), wheels, a.profile)
    (a.capture / "range_comparison.jsonl").write_text("".join(json.dumps(row, allow_nan=False) + "\n" for row in d))
    result = evaluate(d, wheels, load("truth"), load("wheel_support_eval"), a.profile)
    (a.capture / "range_score.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
