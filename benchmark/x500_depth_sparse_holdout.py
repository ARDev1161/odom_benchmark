"""Simulation-only rendered X500 holdout: measured timestamps, paired sparse A/B."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import subprocess
import time
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from x500_depth_keyframe_replay import archive, exact_match, read_images
from x500_depth_moving import score, stamp
from x500_depth_runtime_audit import frozen_temporal_functions
from x500_depth_search_cache import _kernel, register_depth
from x500_depth_sparse_ab import admitted, choose_fixed, run_paired, verify_models, POSE_KEYS

STRIDES = (4, 8)
MIN_NS = 200_000_000
PHASES = ((.14, .055, .08, 1_600_000_000),
          (.27, -.035, -.095, 1_600_000_000),
          (.16, .08, .045, 1_600_000_000))
CAPTURE_FILES = ("moving-observations.npz", "moving-evaluator-poses.json",
                 "holdout-capture.json", "depth.sdf", "models.commit")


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
        while len(frames) > 350:
            frames.pop(next(iter(frames)))

    def on_info(msg):
        metadata[stamp(msg.header)] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        assert (msg.width, msg.height) == (640, 480)
        assert msg.header.frame_id and all(np.isfinite(msg.k)) and min(msg.k[0], msg.k[4]) > 0
        info[stamp(msg.header)] = (msg.header.frame_id, np.asarray(msg.k).reshape(3, 3))
        while len(info) > 450:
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
    def run_with_callbacks(argv):
        with subprocess.Popen(argv, text=True, stdout=subprocess.PIPE) as proc:
            until = time.monotonic() + 8
            while proc.poll() is None:
                if time.monotonic() > until:
                    proc.kill()
                    raise subprocess.TimeoutExpired(argv, 8)
                rclpy.spin_once(node, timeout_sec=.01)
            stdout, _ = proc.communicate()
            if proc.returncode:
                raise subprocess.CalledProcessError(proc.returncode, argv)
            return stdout

    phases = []
    for x, y, yaw, duration_ns in PHASES:
        # Retain the previous nonzero setting during the transition. This never
        # pauses Gazebo or teleports the model.
        run_with_callbacks(["gz", "topic", "-t", "/model/x500_depth_smoke/cmd_vel",
                        "-m", "gz.msgs.Twist", "-p",
                        f"linear: {{x: {x}, y: {y}}}, angular: {{z: {yaw}}}"])
        clock = run_with_callbacks(["gz", "topic", "-t", "/clock", "-e", "-n", "1"])
        sim = re.search(r"\bsim\s*\{([^}]+)\}", clock)
        assert sim, clock
        fields = {name: int(value) for name, value in re.findall(r"(sec|nsec):\s*(\d+)", sim[1])}
        post_command = fields.get("sec", 0)*1_000_000_000 + fields.get("nsec", 0)
        assert post_command > initial[0]
        phase_end = post_command + duration_ns
        get_pair(phase_end)
        phases.append(dict(post_command_ns=post_command, target=[x, y, yaw], end_ns=phase_end))
    start = phases[0]["post_command_ns"] + 350_000_000
    end = phases[-1]["end_ns"]
    # Spin continuously: no sleep, scoring, compression or per-pair time floor.
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if incoming and metadata and poses and min(max(incoming), max(metadata), poses[-1][0]) > end + 140_000_000:
            break
    else:
        raise RuntimeError("bounded ROS capture did not progress past the acquisition window")
    chosen = sorted(k for k in frames.keys() & info.keys() if start <= k <= end)
    assert 25 <= len(chosen) <= 320, (len(chosen), start, end)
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
    Path("smoke/holdout-capture.json").write_text(json.dumps(dict(
        phases=phases, start_ns=start, end_ns=end,
        depth_callbacks_ns={k: v for k,v in incoming.items() if start <= k <= end},
        info_callbacks_ns={k: v for k,v in metadata.items() if start <= k <= end},
        frames_ns=chosen), indent=2) + "\n")


def selected_inputs(stamps, depths, intrinsic):
    if len(stamps) < 2 or len(stamps) != len(depths) or not (np.diff(stamps) > 0).all():
        raise ValueError("need two or more strictly increasing acquisition stamps")
    idx = choose_fixed(stamps, MIN_NS)
    return stamps[idx], depths[idx], intrinsic


def verify_motion(speeds, yaw_rates):
    # Validate actual evaluator motion, not commands. Unexpected render or model
    # timing is a failed capture, not license to omit samples from the replay.
    assert .08 < speeds.min() < .19 < .23 < speeds.max() < .36, (speeds.min(), speeds.max())
    assert -.13 < yaw_rates.min() < -.05 < .04 < yaw_rates.max() < .13, (yaw_rates.min(), yaw_rates.max())


def package(src, out):
    with ZipFile(out, "w", compression=ZIP_DEFLATED) as z:
        for name in CAPTURE_FILES:
            z.write(src / name, name)
    digest = hashlib.sha256(out.read_bytes()).hexdigest()
    out.with_suffix(".sha256").write_text(f"{digest}  {out.name}\n")
    return digest


def replay(path, sha, models, output, repeats):
    verify_models(models)
    if sha in {
        "3dcb59eaf69804165e728d1bfa4a3e635e5d46189fb7812fa514e08bf18ff30c",
        "201a53cc30f286d671b1cfcc39e931b17d16b563a2c657c7d853574c16c668ea",
    }:
        raise ValueError("the #145/#137 captures are not the holdout")
    z = archive(path, sha)
    if bad := z.testzip():
        raise ValueError(f"artifact CRC failed: {bad}")
    if z.read("models.commit").strip() != b"e05f4312d3f28aa621157610584a4870406cb6d3":
        raise ValueError("wrong model snapshot")
    stamps, depths, K = selected_inputs(*read_images(z, "moving-observations.npz"))
    _kernel()
    for stride in STRIDES:
        register_depth(depths[0], depths[1], K, sample_stride=stride)
    _, estimate = frozen_temporal_functions()
    pairs, arms, timing = run_paired(stamps, depths, K, estimate, repeats, strides=STRIDES)

    # Only now can the evaluator see truth. Do not discard attempts on truth.
    poses = json.loads(z.read("moving-evaluator-poses.json"))
    motion = score(stamps, [], poses, models, verify_motion=verify_motion)
    errors, pair_errors, coverage, profile = {}, {}, {}, {}
    for s, (rows, fits) in arms.items():
        scored = score(stamps, rows, poses, models, verify_motion=verify_motion)
        errors[s] = scored["rows"]
        increments = [
            dict(stamp_ns=int(stamps[b]), segment_anchor_ns=int(stamps[a]),
                 status="accepted", pose=[fit[k] for k in POSE_KEYS])
            for (a, b), fit in zip(pairs, fits, strict=True) if admitted(fit)]
        pair_errors[s] = score(stamps, increments, poses, models, verify_motion=verify_motion)["rows"]
        coverage[s] = dict(accepted_pairs=len(increments), statuses=dict(Counter(r["status"] for r in rows)),
                           accepted_pair_stamps_ns=[r["stamp_ns"] for r in increments],
                           temporal_own_rmse_m_deg=scored["rmse"])
        profile[s] = dict(measurements=len(timing[s]["wall"]), total_cpu_ms=sum(timing[s]["cpu"]),
                          **{f"{k}_p95_ms": float(np.percentile(v, 95)) if v else None
                             for k, v in timing[s].items()})
    result = dict(capture_sha256=sha, repeats=repeats, selection_ns=MIN_NS, selected_stamps_ns=stamps.tolist(),
                  attempted_pair_stamps_ns=[[int(stamps[i]) for i in pair] for pair in pairs],
                  coverage=coverage, motion=motion, profile=profile,
                  sparse_dense_temporal_common=exact_match(errors[8], errors[4]),
                  sparse_dense_increment_common=exact_match(pair_errors[8], pair_errors[4]))
    output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--capture", action="store_true")
    p.add_argument("--archive", type=Path, default=Path("smoke/holdout-inputs.zip"))
    p.add_argument("--sha256")
    p.add_argument("--models", type=Path, default=Path("upstream/models/models"))
    p.add_argument("--output", type=Path, default=Path("smoke/holdout-report.json"))
    p.add_argument("--repeats", type=int, default=2)
    a = p.parse_args()
    if a.repeats < 1:
        p.error("positive repeat count required")
    if a.capture:
        if a.sha256:
            p.error("capture determines the archive digest")
        capture()
        a.sha256 = package(Path("smoke"), a.archive)
    elif not a.sha256:
        p.error("archival replay requires the recorded digest")
    replay(a.archive, a.sha256, a.models, a.output, a.repeats)


if __name__ == "__main__":
    main()
