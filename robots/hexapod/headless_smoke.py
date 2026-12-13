#!/usr/bin/env python3
"""Actual Gazebo stand/walk/turn capture, without any odometry estimator."""
import argparse
import json
import math
import os
from contextlib import ExitStack
from pathlib import Path
import time


COMMANDS = (
    ("stand", 3.0, 0.0, 0.0),
    ("forward", 6.0, 0.12, 0.0),
    ("turn", 4.0, 0.0, 0.4),
    ("stop", 2.0, 0.0, 0.0),
)

HOLDOUT_COMMANDS = (
    ("stand", 3.0, 0.0, 0.0),
    ("reverse", 5.0, -0.10, 0.0),
    ("clockwise_arc", 5.0, 0.08, -0.35),
    ("stop", 2.0, 0.0, 0.0),
)
ROUTES = {"nominal": COMMANDS, "holdout": HOLDOUT_COMMANDS}


def angle_error(end, start):
    return math.atan2(math.sin(end - start), math.cos(end - start))


def assess(phases, counts, joint_motion, route="nominal"):
    errors = []
    if any(counts.get(key, 0) < 30 for key in ("truth", "imu", "joints")):
        errors.append("insufficient stamped truth / IMU / joint samples")
    if joint_motion <= 0.02:
        errors.append("joint positions did not change")
    if set(phases) != {p[0] for p in ROUTES[route]}:
        return errors + ["incomplete maneuver phases"]
    if not all(0.02 < pose[2] < 0.26 for pose in phases.values()):
        errors.append("implausible base height")
    if route == "holdout":
        start, reverse, arc = (phases[k] for k in ("stand", "reverse", "clockwise_arc"))
        dx, dy = reverse[0] - start[0], reverse[1] - start[1]
        if -dx * math.sin(start[3]) + dy * math.cos(start[3]) < 0.10:
            errors.append("insufficient reverse displacement")
        if angle_error(arc[3], reverse[3]) > -0.15:
            errors.append("insufficient clockwise yaw")
        if math.hypot(arc[0] - reverse[0], arc[1] - reverse[1]) < 0.10:
            errors.append("insufficient arc translation")
        return errors
    start, forward, turn = (phases[k] for k in ("stand", "forward", "turn"))
    dx, dy = forward[0] - start[0], forward[1] - start[1]
    # Pinned gait maps ROS +linear.x to model -Y; rotate that axis into world.
    if dx * math.sin(start[3]) - dy * math.cos(start[3]) < 0.10:
        errors.append("insufficient forward displacement in initial body frame")
    if angle_error(turn[3], forward[3]) < 0.15:
        errors.append("insufficient positive yaw in turn")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--wall-timeout", type=float, default=210.0)
    parser.add_argument("--route", choices=ROUTES, default="nominal")
    a = parser.parse_args()
    if (
        os.environ.get("M11_HEXAPOD_SIM") != "1"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or os.environ.get("ROS_DOMAIN_ID") != "91"
        or not os.environ.get("GZ_PARTITION", "").startswith("m11-hexapod-")
    ):
        parser.error("run only in the isolated simulator environment from the workflow")

    import rclpy
    import contact_capture
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import Imu, JointState

    a.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("m11_hexapod_smoke")
    cmd = node.create_publisher(Twist, "/cmd_vel", 10)
    counts = dict.fromkeys(("truth", "imu", "joints"), 0)
    rejected = dict.fromkeys(counts, 0)
    stamps, frames, phases, joint_origin = {}, {}, {}, {}
    phase_bounds = {}
    contact_transport = None
    sim_ns = 0
    last_pose = None
    joint_motion = 0.0
    streams = {"/odom_ground_truth": "truth", "/imu": "imu", "/joint_states": "joints"}

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def clock(m):
        nonlocal sim_ns
        sim_ns = max(sim_ns, ns(m.clock))

    node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
    errors = []
    try:
        with ExitStack() as stack:
            if os.environ.get("M11_HEXAPOD_CONTACT_AUDIT") == "1":
                contact_file = stack.enter_context((a.output / "contacts.jsonl").open("w"))
                contact_transport = contact_capture.subscribe(node, contact_file)
            for message_type, (topic, key) in zip((Odometry, Imu, JointState), streams.items()):
                out = stack.enter_context((a.output / f"{key}.jsonl").open("w"))
                def callback(m, key=key, out=out):
                    nonlocal last_pose, joint_motion
                    s = ns(m.header.stamp)
                    if s <= stamps.get(key, 0):
                        rejected[key] += 1
                        return
                    if key == "joints":
                        if len(set(m.name)) < 18 or len(m.name) != len(m.position) or not all(map(math.isfinite, m.position)):
                            rejected[key] += 1
                            return
                        for name, value in zip(m.name, m.position):
                            initial = joint_origin.setdefault(name, value)
                            joint_motion = max(joint_motion, abs(initial - value))
                    elif key == "imu":
                        v, w = m.linear_acceleration, m.angular_velocity
                        if not all(map(math.isfinite, (v.x, v.y, v.z, w.x, w.y, w.z))) or not m.header.frame_id:
                            rejected[key] += 1
                            return
                    else:
                        p, q = m.pose.pose.position, m.pose.pose.orientation
                        if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))) or m.header.frame_id != "odom_ground_truth":
                            rejected[key] += 1
                            return
                        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                        last_pose = (p.x, p.y, p.z, yaw)
                    out.write(json.dumps({"stamp_ns": s, "message": message_to_ordereddict(m)}) + "\n")
                    stamps[key] = s
                    counts[key] += 1
                    frames.setdefault(key, set()).add(m.header.frame_id)
                node.create_subscription(message_type, topic, callback, qos_profile_sensor_data)

            deadline = time.monotonic() + a.wall_timeout
            def loop():
                if time.monotonic() >= deadline:
                    raise TimeoutError("simulator clock or sensor/command readiness timed out")
                rclpy.spin_once(node, timeout_sec=0.05)

            while not (sim_ns > 0 and min(counts.values()) >= 8 and cmd.get_subscription_count()):
                loop()
            for name, duration, v, w in ROUTES[a.route]:
                start = sim_ns
                schedule = None
                if os.environ.get("M11_HEXAPOD_PHYSICAL_PULSE") == "1":
                    from physical_unloading import phase_pulse_window
                    configured = os.environ.get("M11_HEXAPOD_PULSE_PHASE", "stand")
                    if configured not in {p[0] for p in ROUTES[a.route]}:
                        raise RuntimeError("physical pulse phase not in route")
                    schedule = phase_pulse_window(name, configured, start)
                if schedule is not None:
                    first, stop = schedule
                    pending = a.output / "pulse_schedule.tmp"
                    pending.write_text(f"{first} {stop}\n")
                    pending.replace(a.output / "pulse_schedule.txt")
                next_pub = start
                twist = Twist()
                twist.linear.x, twist.angular.z = v, w
                while sim_ns - start < round(duration * 1e9):
                    if sim_ns >= next_pub:
                        cmd.publish(twist)
                        next_pub = sim_ns + 50_000_000
                    loop()
                for key in counts:
                    if abs(sim_ns - stamps.get(key, 0)) > 500_000_000:
                        raise RuntimeError(f"{key} stopped during maneuver {name}")
                phases[name] = last_pose
                phase_bounds[name] = (start, sim_ns)
            errors = assess(phases, counts, joint_motion, a.route)
        if contact_transport is not None:
            errors.extend(contact_capture.report(a.output, phase_bounds, contact_transport,
                                                 motion_phase="reverse" if a.route == "holdout" else "forward"))
    except (RuntimeError, TimeoutError) as exc:
        errors.append(str(exc))
    finally:
        cmd.publish(Twist())
        a.output.joinpath("report.json").write_text(json.dumps({
            "scope": "Gazebo capture only, not odometry A/B acceptance",
            "route": a.route,
            "commands": ROUTES[a.route],
            "samples": counts,
            "phase_bounds_ns": phase_bounds,
            "rejected": rejected,
            "frames": {k: sorted(v) for k, v in frames.items()},
            "maneuver_end_pose_xyzyaw": phases,
            "max_joint_motion_rad": joint_motion,
            "errors": errors,
        }, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
