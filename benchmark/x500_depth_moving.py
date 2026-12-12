"""Native depth capture with a continuously commanded Gazebo model, not PX4 flight."""
import json
import math
import re
import subprocess
import time
from pathlib import Path
import numpy as np

from x500_depth_runtime_audit import frozen_temporal_functions
from x500_depth_search_cache import register_depth

def stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

def capture():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node("x500_depth_registration")
    frames, info, poses = {}, {}, []
    def on_image(msg):
        assert (msg.width, msg.height, msg.encoding) == (640, 480, "32FC1")
        assert msg.step >= 4 * msg.width and len(msg.data) == msg.step * msg.height
        assert msg.header.frame_id
        assert stamp(msg.header) > 0
        frames[stamp(msg.header)] = (msg.header.frame_id, np.ndarray(
            (msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
            buffer=bytes(msg.data), strides=(msg.step, 4),
        ).copy())
        while len(frames) > 40:
            frames.pop(next(iter(frames)))

    def on_info(msg):
        assert (msg.width, msg.height) == (640, 480)
        assert msg.header.frame_id and all(np.isfinite(msg.k)) and min(msg.k[0], msg.k[4]) > 0
        info[stamp(msg.header)] = (msg.header.frame_id, np.asarray(msg.k).reshape(3, 3))
        while len(info) > 80:
            info.pop(next(iter(info)))

    def on_truth(msg):
        for transform in msg.transforms:
            t = transform.transform.translation
            q = transform.transform.rotation
            k = stamp(transform.header)
            if k > 0 and (not poses or k > poses[-1][0]):
                poses.append((k, [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))

    def get_pair(after_ns):
        # Selection depends only on image/CameraInfo timestamps, never on evaluator pose.
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            for k in sorted(frames.keys() & info.keys(), reverse=True):
                if k > after_ns:
                    assert frames[k][0] == info[k][0]
                    return k, frames[k][1], info[k][1], frames[k][0]
        raise RuntimeError(f"no synchronized depth/CameraInfo: depth={len(frames)} info={len(info)}")

    node.create_subscription(Image, "/depth_camera", on_image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/camera_info", on_info, qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/model/x500_depth_smoke/pose", on_truth, qos_profile_sensor_data)
    initial = get_pair(0)
    # One continuous velocity setpoint; no per-frame teleport, pause, or stop.
    subprocess.run(["gz", "topic", "-t", "/model/x500_depth_smoke/cmd_vel",
                    "-m", "gz.msgs.Twist", "-p", "linear: {x: 0.16, y: 0.05}, angular: {z: 0.035}"],
                   timeout=8, check=True)
    clock = subprocess.run(["gz", "topic", "-t", "/clock", "-e", "-n", "1"],
                           timeout=8, check=True, text=True, capture_output=True).stdout
    sim = re.search(r"\bsim\s*\{([^}]+)\}", clock)
    assert sim, clock
    fields = {name: int(value) for name, value in re.findall(r"(sec|nsec):\s*(\d+)", sim[1])}
    after_command_ns = fields.get("sec", 0)*1_000_000_000 + fields.get("nsec", 0)
    assert after_command_ns > initial[0], (after_command_ns, initial[0])
    # Start only after a fresh post-command clock observation, never after a buffered image.
    captured = [get_pair(after_command_ns + 350_000_000)]
    for _ in range(8):
        captured.append(get_pair(captured[-1][0] + 440_000_000))
    for pair in captured:
        np.testing.assert_allclose(initial[2], pair[2], rtol=0, atol=1e-10)
        assert initial[3] == pair[3]

    # Finish collecting evaluator-only truth beyond the final image, for interpolation.
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline and (not poses or poses[-1][0] <= captured[-1][0] + 70_000_000):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    np.savez_compressed("smoke/moving-observations.npz", depths_m=np.stack([p[1] for p in captured]),
                        stamps_ns=[p[0] for p in captured], K=initial[2], frame_id=initial[3])
    Path("smoke/moving-evaluator-poses.json").write_text(json.dumps(poses) + "\n")


def score(stamps, estimates, poses, models, *, verify_motion=None):
    from xml.etree import ElementTree as ET

    model = ET.parse(models / "x500_depth/model.sdf")
    include = next(el for el in model.findall("model/include") if el.findtext("uri") == "model://OakD-Lite")
    sensor = ET.parse(models / "OakD-Lite/model.sdf").find("model/link/sensor[@name='StereoOV7251']")
    offsets = [np.fromstring(el.findtext("pose"), sep=" ") for el in (include, sensor)]
    assert all(p.shape == (6,) for p in offsets)
    np.testing.assert_allclose([p[3:] for p in offsets], 0, atol=1e-9)
    a, b, _ = offsets[0][:3] + offsets[1][:3]

    # Prove motion throughout the capture, including bracketing both endpoints.
    active = [row for row in poses if stamps[0] - 140_000_000 <= row[0] <= stamps[-1] + 140_000_000]
    ts = np.array([row[0] for row in active], dtype=np.int64)
    assert len(ts) >= 50 and ts[0] < stamps[0] < stamps[-1] < ts[-1], (len(ts), ts, stamps)
    dt = np.diff(ts) / 1e9
    assert (dt > 0).all() and dt.max() <= .12, (dt.min(), dt.max())
    xyz = np.asarray([row[1] for row in active])
    q = np.asarray([row[2] for row in active])
    np.testing.assert_allclose(q[:, :2], 0, atol=.003)
    np.testing.assert_allclose(xyz[:, 2], 1.2, atol=.004)
    headings = np.unwrap(2 * np.arctan2(q[:, 2], q[:, 3]))
    speeds = np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1) / dt
    yaw_rates = np.diff(headings) / dt
    if verify_motion is None:
        assert .10 < speeds.min() <= speeds.max() < .24, (speeds.min(), speeds.max())
        assert .02 < yaw_rates.min() <= yaw_rates.max() < .05, (yaw_rates.min(), yaw_rates.max())
    else:
        verify_motion(speeds, yaw_rates)
    x, y, yaw = [np.interp(stamps - ts[0], ts - ts[0], v) for v in (xyz[:, 0], xyz[:, 1], headings)]
    optical_world = dict(zip(stamps.tolist(), zip(x + np.cos(yaw)*a - np.sin(yaw)*b,
                                                 y + np.sin(yaw)*a + np.cos(yaw)*b, yaw)))
    errors = []
    rows = []
    for est in estimates:
        if est["status"] != "accepted":
            continue
        x0, y0, h0 = optical_world[est["segment_anchor_ns"]]
        x1, y1, h1 = optical_world[est["stamp_ns"]]
        dx, dy, c, s = x1 - x0, y1 - y0, math.cos(h0), math.sin(h0)
        truth = [s*dx - c*dy, c*dx + s*dy, math.degrees(h1-h0)]
        ex, ez, eh = np.asarray(est["pose"]) - truth
        err = [math.hypot(ex, ez), abs((eh + 180) % 360 - 180)]
        errors.append(err)
        rows.append(dict(timestamp_ns=est["stamp_ns"], anchor_ns=est["segment_anchor_ns"], truth=truth, error=err))
    return dict(kinematic_motion_only=True, px4_controller=False, measured_truth_samples=len(ts),
                truth_max_gap_ms=dt.max()*1000, speed_range_m_s=[speeds.min(), speeds.max()],
                yaw_rate_range_rad_s=[yaw_rates.min(), yaw_rates.max()], accepted=len(errors),
                image_interval_ms=(np.diff(stamps)/1e6).tolist(), error_units=["metres", "degrees"],
                rmse=np.sqrt(np.mean(np.square(errors), axis=0)).tolist() if errors else None, rows=rows)


def main():
    capture()
    _, estimate_sequence = frozen_temporal_functions()
    with np.load("smoke/moving-observations.npz", allow_pickle=False) as obs:
        stamps = obs["stamps_ns"]
        estimates = estimate_sequence(stamps, obs["depths_m"], obs["K"], refine=True, register=register_depth)
    Path("smoke/moving-estimates.json").write_text(json.dumps(estimates, indent=2) + "\n")
    # Load truth only after running the estimator, and don't use truth to choose capture frames.
    truth = json.loads(Path("smoke/moving-evaluator-poses.json").read_text())
    report = score(stamps, estimates, truth, Path("upstream/models/models"))
    with Path("smoke/moving-report.json").open("w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report))
    # This smoke validates motion/source lineage. Accuracy and rejection are outputs, not tuned gates.
    assert any(row["estimate"]["search_evaluations"] > 1 for row in estimates if "estimate" in row)


if __name__ == "__main__":
    main()
