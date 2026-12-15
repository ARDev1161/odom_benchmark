"""Evidence-only capture of native Hexapod Gazebo foot–floor contacts."""
from bisect import bisect_right
import json
import os
from pathlib import Path
import re
from statistics import median
import sys

LEGS = tuple(f"leg_{side}{i}" for side in ("l", "r") for i in (1, 2, 3))
MAX_AGE_NS = 35_000_000
FLOOR = ["ground_plane", "link", "collision"]
TERRAIN = ("terrain_west", "terrain_east", "terrain_south", "terrain_north")


def patch_xacro(source):
    # Harmonic Contact::Load reads contact/topic; outer sensor/topic is ignored.
    pattern = r'</contact>(\s*<topic>contact/\$\{leg\}</topic>)'
    replacement = r'<topic>/contact/${leg}</topic></contact>\1'
    result, count = re.subn(pattern, replacement, source)
    if count != 1 or source.count("<topic>/contact/${leg}</topic>"):
        raise ValueError("expected the single pinned upstream foot contact macro")
    return result


def floor_points(leg, pairs, terrain=False):
    floors = [FLOOR] + ([FLOOR[:2] + [name] for name in TERRAIN] if terrain else [])
    foot = ["Hexapod_Robot", f"{leg}_foot", f"{leg}_foot_collision_collision"]
    count = 0
    for first, second, n in pairs:
        a, b = first.split("::")[-3:], second.split("::")[-3:]
        if (a == foot and b in floors) or (b == foot and a in floors):
            count += n
    return count


def align(rows, imu_times, joint_times):
    imu_times = sorted(set(imu_times))
    joint_times = sorted(set(joint_times))

    def age(times, stamp):
        i = bisect_right(times, stamp) - 1
        if i >= 0 and stamp - times[i] <= MAX_AGE_NS:
            return stamp - times[i]
        return None

    return [dict(row, imu_age_ns=age(imu_times, row["stamp_ns"]),
                 joints_age_ns=age(joint_times, row["stamp_ns"])) for row in rows]


def subscribe(node, output):
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from ros_gz_interfaces.msg import Contacts
    terrain = os.environ.get("M11_HEXAPOD_TERRAIN") == "1"
    latest, seen, rejected = (dict.fromkeys(LEGS, 0) for _ in range(3))

    def record(msg, leg):
        s = msg.header.stamp
        stamp = s.sec * 1_000_000_000 + s.nanosec
        if stamp <= latest[leg]:
            rejected[leg] += 1
            return
        latest[leg] = stamp
        seen[leg] += 1
        pairs = [(c.collision1.name, c.collision2.name, len(c.positions)) for c in msg.contacts]
        output.write(json.dumps(dict(leg=leg, stamp_ns=stamp,
                                     floor_points=floor_points(leg, pairs, terrain), pairs=pairs)) + "\n")

    qos = QoSProfile(depth=300, reliability=ReliabilityPolicy.BEST_EFFORT)
    for leg in LEGS:
        node.create_subscription(Contacts, f"/contact/{leg}", lambda m, k=leg: record(m, k), qos)
    return {"seen": seen, "rejected_nonincreasing": rejected}


def report(directory, phase_bounds, transport, motion_phase="forward"):
    def rows(name):
        with (directory / f"{name}.jsonl").open() as file:
            return [json.loads(line) for line in file]

    imu = [x["stamp_ns"] for x in rows("imu")]
    joints = [x["stamp_ns"] for x in rows("joints")]
    positive = [x for x in rows("contacts") if x["floor_points"] > 0
                and any(start <= x["stamp_ns"] < end for start, end in phase_bounds.values())]
    joined = align(positive, imu, joints)
    with (directory / "positive_contacts_causal.jsonl").open("w") as file:
        for row in joined:
            file.write(json.dumps(row) + "\n")

    def stats(subset):
        paired = [r for r in subset if r["imu_age_ns"] is not None and r["joints_age_ns"] is not None]
        return dict(positive_messages=len(subset), paired=len(paired),
                    fraction=len(paired) / max(1, len(subset)),
                    imu_median_age_ms=median(r["imu_age_ns"] for r in paired) / 1e6 if paired else None,
                    joint_median_age_ms=median(r["joints_age_ns"] for r in paired) / 1e6 if paired else None)

    data = {leg: {name: stats([r for r in joined if r["leg"] == leg
                             and start <= r["stamp_ns"] < end])
                  for name, (start, end) in phase_bounds.items()} for leg in LEGS}
    errors = [f"{leg}: fewer than 20 positive floor events or <90% causal pairing during {motion_phase}"
              for leg in LEGS if data[leg].get(motion_phase, {}).get("positive_messages", 0) < 20
              or data[leg][motion_phase]["fraction"] < .90]
    result = dict(legs=data, max_age_ns=MAX_AGE_NS, transport=transport, errors=errors,
                  interpretation="native positive floor collision only; silence unknown, no force or no-slip inference",
                  truth_as_input=False, estimator_run=False)
    (directory / "contact_report.json").write_text(json.dumps(result, indent=2) + "\n")
    print("HEXAPOD_NATIVE_CONTACT", json.dumps(result), flush=True)
    return errors


if __name__ == "__main__":
    path = Path(sys.argv[1])
    path.write_text(patch_xacro(path.read_text()))
