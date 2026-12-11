"""Bounded native depth cadence audit; no PX4 flight or production estimator change."""
import json
import csv
from collections import Counter
import re
import subprocess
import time
from pathlib import Path
import numpy as np

from x500_depth_runtime_audit import frozen_temporal_functions
from x500_depth_search_cache import register_depth
from x500_depth_moving import score

def stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

def retained_indices(stamps, floor_ns=440_000_000):
    indices = []
    for i, stamp_ns in enumerate(stamps):
        if not indices or stamp_ns - stamps[indices[-1]] > floor_ns:
            indices.append(i)
    return indices


def stream_evidence(native, received, camera_info, selected):
    native = dict(native)
    common = sorted(native.keys() & received.keys())
    return dict(
        native_stamps_ns=sorted(native), ros_depth_stamps_ns=sorted(received),
        ros_info_stamps_ns=sorted(camera_info), native_not_seen_by_ros=sorted(native.keys() - received.keys()),
        ros_not_seen_by_native_probe=sorted(received.keys() - native.keys()),
        ros_depth_without_exact_info=sorted(received.keys() - camera_info.keys()),
        common_stamp_ns=common, ros_minus_native_callback_ns=[received[k] - native[k] for k in common],
        retained_pair_ready_ns=[max(received[k], camera_info[k]) for k in selected],
        native_callback_ns=[native[k] for k in sorted(native)],
        ros_depth_callback_ns=[received[k] for k in sorted(received)],
        ros_info_callback_ns=[camera_info[k] for k in sorted(camera_info)],
    )


def capture():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node("x500_depth_registration")
    frames, info, poses = {}, {}, []
    incoming, metadata = {}, {}
    def on_image(msg):
        incoming[stamp(msg.header)] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        assert (msg.width, msg.height, msg.encoding) == (640, 480, "32FC1")
        assert msg.step >= 4 * msg.width and len(msg.data) == msg.step * msg.height
        assert msg.header.frame_id
        assert stamp(msg.header) > 0
        frames[stamp(msg.header)] = (msg.header.frame_id, np.ndarray(
            (msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
            buffer=bytes(msg.data), strides=(msg.step, 4),
        ).copy())
        while len(frames) > 110:
            frames.pop(next(iter(frames)))

    def on_info(msg):
        metadata[stamp(msg.header)] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        assert (msg.width, msg.height) == (640, 480)
        assert msg.header.frame_id and all(np.isfinite(msg.k)) and min(msg.k[0], msg.k[4]) > 0
        info[stamp(msg.header)] = (msg.header.frame_id, np.asarray(msg.k).reshape(3, 3))
        while len(info) > 170:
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
    start = after_command_ns + 350_000_000
    end = start + 2_600_000_000
    # Spin continuously: no sleep, scoring, compression or per-pair time floor.
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if incoming and metadata and poses and min(max(incoming), max(metadata), poses[-1][0]) > end + 140_000_000:
            break
    else:
        raise RuntimeError("bounded ROS capture did not progress past the acquisition window")
    chosen = sorted(k for k in frames.keys() & info.keys() if start <= k <= end)
    assert 3 <= len(chosen) <= 94, (len(chosen), start, end)
    captured = []
    for k in chosen:
        assert frames[k][0] == info[k][0]
        captured.append((k, frames[k][1], info[k][1], frames[k][0]))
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
    with Path("smoke/native-stamps.csv").open() as f:
        native = [tuple(map(int, row)) for row in csv.reader(f) if len(row) == 2 and row[1].isdigit()]
    received, camera_info = ({k: v for k, v in stream.items() if start <= k <= end}
                             for stream in (incoming, metadata))
    evidence = stream_evidence([(k, v) for k, v in native if start <= k <= end],
                               received, camera_info, chosen)
    assert evidence["common_stamp_ns"], "Gazebo/ROS stamp join is empty"
    return evidence


def main():
    evidence = capture()
    _, estimate = frozen_temporal_functions()
    with np.load("smoke/moving-observations.npz", allow_pickle=False) as obs:
        stamps, depths, intrinsic = [obs[key] for key in ("stamps_ns", "depths_m", "K")]
    sparse = retained_indices(stamps)
    gap = len(stamps) // 2
    # Missing-frame control uses the real acquisition stamp, masking only this one
    # image. Omitting it entirely separately audits the unmodified handler's behavior.
    missing = depths.copy()
    missing[gap] = np.nan
    keep = [i for i in range(len(stamps)) if i != gap]
    trial_inputs = [
        ("dense", stamps, depths), ("floor_440ms", stamps[sparse], depths[sparse]),
        ("missing_labeled", stamps, missing), ("missing_unannounced", stamps[keep], depths[keep]),
    ]
    estimates = {name: estimate(ts, images, intrinsic, refine=True, register=register_depth)
                 for name, ts, images in trial_inputs}
    Path("smoke/cadence-estimates.json").write_text(json.dumps(estimates, indent=2) + "\n")
    # Truth is evaluator-only and is only loaded after completing every estimator pass.
    poses = json.loads(Path("smoke/moving-evaluator-poses.json").read_text())
    report = {}
    for name, ts, _ in trial_inputs:
        rows = estimates[name]
        agg = score(ts, rows, poses, Path("upstream/models/models"))
        times = [row["registration_ms"] for row in rows if row["registration_ms"] is not None]
        agg["statuses"] = dict(Counter(row["status"] for row in rows))
        agg["registration_p50_ms"] = float(np.median(times)) if times else None
        agg["registration_max_ms"] = max(times, default=None)
        report[name] = agg
    # Offline projected single-worker FIFO, not measured live end-to-end delay.
    ready = evidence["retained_pair_ready_ns"]
    finished = ready[0]
    projected = []
    for row, arrival in zip(estimates["dense"], ready):
        finished = max(arrival, finished) + round((row["registration_ms"] or 0) * 1e6)
        projected.append((finished - arrival) / 1e6)
    common = {row["timestamp_ns"]: row for row in report["dense"]["rows"]}
    pairs = [(common[r["timestamp_ns"]]["error"], r["error"])
             for r in report["floor_440ms"]["rows"]
             if r["timestamp_ns"] in common and common[r["timestamp_ns"]]["anchor_ns"] == r["anchor_ns"]]
    for key, val in dict(configured_sim_update_rate_hz=30, stress_missing_stamp_ns=int(stamps[gap]),
                         dense_single_worker_fifo_projected_ms=projected, matched_dense_floor_rows=len(pairs),
                         matched_dense_floor_rmse=np.sqrt(np.mean(np.square(pairs), axis=0)).tolist() if pairs else None).items():
        evidence[key] = val
    Path("smoke/cadence-report.json").write_text(json.dumps(dict(stream=evidence, trials=report), indent=2) + "\n")
    print(json.dumps({k: {a: v for a, v in r.items() if a in
                          ("accepted", "statuses", "rmse", "registration_p50_ms")} for k, r in report.items()}))


if __name__ == "__main__":
    main()
