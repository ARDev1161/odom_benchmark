"""Prepare a local headless world and generated URDF, or capture one actual Gazebo walk."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

PIN = "3f25da71c59a37c96ab7631855962f76d02eff9c"
JOINTS = {
    f"{leg}_{joint}_joint"
    for leg in ("lf", "rf", "lh", "rh")
    for joint in ("hip", "upper_leg", "lower_leg")
}


def command(t, route):
    if route not in ("straight", "figure_s"):
        raise ValueError("unknown simulated route")
    if not 2 <= t < 9:
        return 0., 0.
    yaw = 0.
    if route == "figure_s":
        if 3.5 <= t < 6:
            yaw = .20
        elif 6 <= t < 8.5:
            yaw = -.20
    return .15, yaw


def holdout_command(t):
    """Fixed holdout stimulus (body x, y, yaw rate) in sim time."""
    if 2 <= t < 3.75:
        return .09, .11, 0.
    if 3.75 <= t < 5.25:
        return .09, 0., .26
    if 5.25 <= t < 7:
        return .09, -.11, 0.
    if 7 <= t < 9:
        return .09, 0., -.26
    return 0., 0., 0.


def add_holdout_geometry(world, variant="original"):
    # Static rendered surfaces only: add no collisions or force to the gait.
    boxes = (
        ("2.20 .05 .45 0 0 .30", ".45 .55 .90"),
        ("1.68 -.82 .30 0 0 -.55", ".35 .38 .60"),
        ("1.95 .76 .55 0 0 .85", ".35 .55 1.10"),
        ("3.05 -.42 .70 0 0 -.20", ".38 .56 1.40"),
    )
    if variant == "outage":
        boxes = (
            ("2.18 -.18 .53 0 0 -.40", ".58 .44 1.06"),
            ("1.55 .90 .37 0 0 .55", ".42 .48 .74"),
            ("2.33 .82 .47 0 0 -.70", ".47 .50 .94"),
            ("2.82 -.72 .61 0 0 .23", ".41 .62 1.22"),
        )
    elif variant != "original":
        raise ValueError("unknown rendered holdout geometry")
    for index, (pose, size) in enumerate(boxes):
        model = ET.SubElement(world, "model", name=f"m11_depth_holdout_{index}")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = pose
        link = ET.SubElement(model, "link", name="geometry")
        visual = ET.SubElement(link, "visual", name="surface")
        box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
        ET.SubElement(box, "size").text = size


def pace_outage_capture(world, variant):
    if variant != "outage":
        return None
    rates = world.findall("physics/real_time_factor")
    if len(rates) != 1 or rates[0].text is None or float(rates[0].text) != 1.0:
        raise ValueError("outage capture expected pinned physics real-time factor 1.0")
    # Wall pacing only; the sim-time step and sensor configuration are unchanged.
    rates[0].text = "0.15"
    return .15


def ground_friction(world, lower):
    if not lower:
        return None
    floor = world.find("model[@name='ground_plane']/link[@name='link']/collision[@name='collision']")
    if floor is None or floor.find("geometry/plane") is None or floor.find("surface") is not None:
        raise ValueError("pinned unmodified floor collision changed")
    ode = ET.SubElement(ET.SubElement(ET.SubElement(floor, "surface"), "friction"), "ode")
    for coefficient in ("mu", "mu2"):
        ET.SubElement(ode, coefficient).text = "0.05"
    return .05


def keep_sensor(kind, name, use_depth):
    return kind == "imu" or (use_depth and kind == "rgbd_camera" and name == "d455_rgbd_camera")


def prepare(world_src, urdf, output):
    output.mkdir(parents=True, exist_ok=True)
    world = ET.parse(world_src)
    world_node = world.getroot().find("world[@name='default']")
    if world_node is None:
        raise ValueError("pinned world layout changed")
    use_depth = os.environ.get("GO2_DEPTH_AUDIT", "0") == "1"
    for node in list(world_node):
        if node.tag == "actor" or (
            node.tag == "plugin" and node.get("name", "").endswith(("::NavSat",) if use_depth else ("::Sensors", "::NavSat"))
        ):
            world_node.remove(node)
    ET.SubElement(world_node, "plugin", {
        "filename": "gz-sim-imu-system", "name": "gz::sim::systems::Imu",
    })
    route = os.environ.get("GO2_ROUTE", "straight")
    surface = os.environ.get("GO2_SURFACE", "nominal")
    if surface not in ("nominal", "low_mu") or (surface == "low_mu" and route != "figure_s"):
        raise ValueError("invalid turn challenge surface")
    if route == "depth_holdout":
        if not use_depth:
            raise ValueError("depth holdout requires rendered D455")
        variant = os.environ.get("GO2_DEPTH_GEOMETRY", "original")
        add_holdout_geometry(world_node, variant)
        geometry = {"variant": variant}
        target_rtf = pace_outage_capture(world_node, variant)
        if target_rtf is not None:
            geometry["target_realtime_factor"] = target_rtf
        (output / "depth-geometry.json").write_text(json.dumps(geometry) + "\n")
    coefficient = ground_friction(world_node, surface == "low_mu")
    world.write(output / "headless.sdf", encoding="unicode")
    if route == "figure_s":
        (output / "surface.json").write_text(json.dumps(
            {"surface": surface, "floor_sdf_ode_mu": coefficient, "floor_sdf_ode_mu2": coefficient,
             "meaning": "requested Gazebo ground collision parameters, not measured slip"}) + "\n")

    robot = ET.parse(urdf)
    odom = robot.getroot().find(".//plugin[@name='gz::sim::systems::OdometryPublisher']")
    if odom is None or odom.findtext("odom_topic") != "/odom":
        raise ValueError("pinned reference publisher changed")
    ET.SubElement(odom, "dimensions").text = "3"
    odom.find("odom_topic").text = "/m11_go2_truth"
    kept = []
    for parent in robot.iter():
        for sensor in parent.findall("sensor"):
            if not keep_sensor(sensor.get("type"), sensor.get("name"), use_depth):
                parent.remove(sensor)
            else:
                kept.append(sensor.get("name"))
                # The global Gazebo systems drive these sensors.
                for plugin in sensor.findall("plugin"):
                    sensor.remove(plugin)
    if use_depth and (kept.count("d455_rgbd_camera") != 1 or
                      world_node.find("plugin[@name='gz::sim::systems::Sensors']") is None):
        raise ValueError("pinned D455 sensor or Gazebo rendering system missing")
    robot.write(output / "go2.urdf", encoding="unicode")
    # Avoid OS argv length limits with the expanded robot description. JSON
    # strings are YAML double-quoted scalars; the rest is normal ROS params YAML.
    text = (output / "go2.urdf").read_text()
    (output / "champ-urdf.yaml").write_text(
        "/**:\n  ros__parameters:\n    urdf: " + json.dumps(text) + "\n"
    )


def stream_timing(gaps):
    timing = dict(duplicate_stamps=sum(d == 0 for d in gaps),
                  backwards_stamps=sum(d < 0 for d in gaps),
                  gaps_over_250ms=sum(d > 250_000_000 for d in gaps))
    timing["passes_existing_timing_gate"] = not any(timing.values())
    return timing


def capture(output):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState

    def stamp(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    output.mkdir(parents=True, exist_ok=True)
    streams = {name: [] for name in ("imu", "joints", "truth")}
    route = os.environ.get("GO2_ROUTE", "straight")
    clock = 0

    def add_clock(msg):
        nonlocal clock
        clock = msg.clock.sec * 10**9 + msg.clock.nanosec

    def add(name, msg, row):
        t = stamp(msg.header)
        if t > 0:
            streams[name].append(dict(stamp_ns=t, frame=msg.header.frame_id, **row))

    def vector(v):
        return [v.x, v.y, v.z]

    def joints(msg):
        if len(msg.name) != len(msg.position) or not JOINTS <= set(msg.name):
            return
        p = dict(zip(msg.name, msg.position))
        add("joints", msg, {"position": {k: p[k] for k in sorted(JOINTS)}})

    def truth(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        add("truth", msg, {"xyz": vector(p), "quat_xyzw": [q.x, q.y, q.z, q.w]})

    rclpy.init()
    node = rclpy.create_node("go2_record_probe")
    node.create_subscription(Clock, "/clock", add_clock, qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu/data", lambda m: add(
        "imu", m, {"accel": vector(m.linear_acceleration), "gyro": vector(m.angular_velocity)}
    ), qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", joints, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/reference/go2_truth", truth, qos_profile_sensor_data)
    pub = node.create_publisher(Twist, "/cmd_vel/smooth", 10)
    start = None
    try:
        now = time.monotonic()
        deadline = now + 180
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            ready = clock > 0 and (route == "depth_holdout" or
                                   all(len(v) >= 10 for v in streams.values()))
            if start is None and ready and pub.get_subscription_count() == 1:
                start = clock
            if start is None:
                continue
            t = (clock - start) / 1e9
            msg = Twist()
            if route == "depth_holdout":
                msg.linear.x, msg.linear.y, msg.angular.z = holdout_command(t)
            else:
                msg.linear.x, msg.angular.z = command(t, route)
            pub.publish(msg)
            if t >= 10:
                break
        else:
            raise RuntimeError(f"capture did not complete; stamp={clock}, start={start}, "
                               f"counts={ {k: len(v) for k, v in streams.items()} }")
    finally:
        pub.publish(Twist())
        for name, records in streams.items():
            with (output / f"{name}.jsonl").open("w") as f:
                for v in records:
                    f.write(json.dumps(v) + "\n")
        if start is not None and os.environ.get("GO2_DEPTH_AUDIT", "0") == "1":
            (output / "depth-window.json").write_text(json.dumps(
                {"capture_start_stamp_ns": start}) + "\n")
        node.destroy_node()
        rclpy.shutdown()

    depth_audit = os.environ.get("GO2_DEPTH_AUDIT", "0") == "1"
    if route == "depth_holdout":
        # Recorder retains unmodified companion clocks, but the independent
        # depth/GT evaluator alone decides eligibility for this route.
        return

    def window(name):
        # Depth-only evidence is scoped to motion, not the render startup/warmup.
        low, high, coverage = (2, 9, 6.4) if depth_audit else (1, 10, 7.5)
        selected = [r for r in streams[name] if start + low*1e9 <= r["stamp_ns"] <= start + high*1e9]
        stamps = [r["stamp_ns"] for r in selected]
        if len(stamps) < 30 or stamps[-1] - stamps[0] < coverage*1e9:
            raise ValueError(f"{name}: insufficient timed coverage")
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        timing = stream_timing(gaps)
        if not timing["passes_existing_timing_gate"] and (not depth_audit or name == "truth"):
            raise ValueError(f"{name}: nonmonotonic or gapped stamps: {timing}")
        # When recording an independent depth source, retain and flag the raw
        # companion streams. They are not inputs or qualified FK archives.
        return selected, max(gaps), timing

    imu, imu_gap, imu_timing = window("imu")
    joint, joint_gap, joint_timing = window("joints")
    gt, gt_gap, gt_timing = window("truth")
    if {i["frame"] for i in imu} != {"imu_link"}:
        raise ValueError("unexpected IMU optical/body frame")
    if not all(math.isfinite(x) for i in imu for x in i["accel"] + i["gyro"]):
        raise ValueError("invalid IMU")
    if not all(math.isfinite(x) for j in joint for x in j["position"].values()):
        raise ValueError("invalid joints")
    if not all(math.isfinite(x) for t in gt for x in t["xyz"] + t["quat_xyzw"]):
        raise ValueError("invalid ground truth")
    displacement = math.dist(gt[0]["xyz"][:2], gt[-1]["xyz"][:2])
    if route == "straight" and displacement < 0.25:
        raise ValueError(f"walk did not move 0.25 m: {displacement}")
    min_height = min(r["xyz"][2] for r in gt)
    min_up_z = min(1 - 2 * (r["quat_xyzw"][0]**2 + r["quat_xyzw"][1]**2) for r in gt)
    nominal_upright = min_height >= .13 and min_up_z >= .6
    if route == "straight" and not nominal_upright:
        raise ValueError("simulated body fell or reference height/tilt invalid")
    if max(
        max(j["position"][k] for j in joint) - min(j["position"][k] for j in joint)
        for k in JOINTS
    ) < 0.1:
        raise ValueError("no measured joint motion")
    report = dict(stage="capture-only", upstream=PIN, displacement_m=displacement,
                  capture_start_stamp_ns=start,
                  samples=dict(imu=len(imu), measured_joints=len(joint), reference=len(gt)),
                  largest_gap_ms=dict(imu=imu_gap/1e6, joints=joint_gap/1e6, reference=gt_gap/1e6),
                  reference="Gazebo 3D OdometryPublisher; evaluation only",
                  contacts="unavailable; no fabricated leg odometry")
    if depth_audit:
        report["companion_timing"] = dict(imu=imu_timing, joints=joint_timing, reference=gt_timing)
    if route == "figure_s":
        report["figure_s"] = dict(min_height_m=min_height, min_up_z=min_up_z,
                                  passes_upright_check=nominal_upright)
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--prepare", nargs=2, type=Path, metavar=("WORLD", "URDF"))
    args = parser.parse_args()
    if args.prepare:
        prepare(*args.prepare, args.output)
    else:
        capture(args.output)
