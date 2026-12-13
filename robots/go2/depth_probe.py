"""Go2 pinned D455 depth transport audit. Never reads odometry or contact truth."""
import argparse
import json
import time
from pathlib import Path

import numpy as np

STRIDE = 4
DEPTH_TOPIC = "/d455/depth_image"
INFO_TOPIC = "/d455/camera_info"


def decode(data, encoding, big_endian, width, height, step):
    encodings = {"32FC1": ("f4", 1.), "16UC1": ("u2", .001)}
    if encoding not in encodings:
        raise ValueError(f"not metric depth: {encoding}")
    kind, scale = encodings[encoding]
    dtype = np.dtype((">" if big_endian else "<") + kind)
    if min(width, height) <= 0 or step < width * dtype.itemsize or len(data) != step * height:
        raise ValueError("invalid depth message dimensions or row stride")
    view = np.ndarray((height, width), dtype=dtype, buffer=data,
                      strides=(step, dtype.itemsize))
    return view[::STRIDE, ::STRIDE].astype(np.float32) * scale


def exact_pairs(images, info, low, high):
    stamps = sorted(t for t in images if low <= t < high)
    pairs = []
    for t in stamps:
        if t not in info:
            continue
        depth, metadata = images[t]
        calib = info[t]
        if (metadata[:2] != calib[:2] or metadata[2] != calib[2] or
                not metadata[2] or not np.isfinite(calib[3]).all() or
                min(calib[3][0], calib[3][4]) <= 0):
            raise ValueError("inconsistent exact-stamp optics metadata")
        pairs.append((t, depth, metadata, calib))
    return stamps, pairs


def save_window(output, images, info):
    summary = json.loads((output / "depth-window.json").read_text())
    start = summary["capture_start_stamp_ns"]
    # Use the declared command window only to label metrics after recording.
    low, high = start + 2_000_000_000, start + 9_000_000_000
    stamps, pairs = exact_pairs(images, info, low, high)
    (output / "depth-capture-timing.json").write_text(json.dumps(dict(
        window_ns=[low, high], image_stamps_ns=stamps,
        info_stamps_ns=sorted(t for t in info if low <= t < high),
        paired_stamps_ns=[p[0] for p in pairs],
    ), indent=2) + "\n")
    if len(pairs) < 60:
        raise ValueError(f"too few exact depth/CameraInfo pairs: {len(pairs)}/{len(stamps)} (need 60)")
    if len(pairs) < .90 * len(stamps):
        raise ValueError(f"insufficient exact CameraInfo pairing {len(pairs)}/{len(stamps)}")
    paired = np.asarray([p[0] for p in pairs], dtype=np.int64)
    period = np.diff(paired) / 1e9
    if period.max() > .35 or paired[-1] - paired[0] < 6.4e9:
        raise ValueError("gapped D455 ROS capture")
    depth = np.stack([p[1] for p in pairs])
    valid = np.isfinite(depth) & (depth > 0.)
    fractions = valid.mean(axis=(1, 2))
    if fractions.min() < .1:
        raise ValueError("insufficient rendered scene coverage")
    ks = np.asarray([p[3][3] for p in pairs], dtype=np.float64)
    if not np.allclose(ks, ks[0], rtol=0, atol=1e-9):
        raise ValueError("intrinsics changed mid-capture")
    domains = set(p[2] for p in pairs)
    if len(domains) != 1:
        raise ValueError("depth geometry or optical frame changed")
    first_last = valid[0] & valid[-1]
    abs_delta = abs(depth[-1][first_last] - depth[0][first_last])
    if len(abs_delta) < .05 * valid[0].size or not np.any(abs_delta > .02):
        raise ValueError("rendered depth did not visibly change during Go2 walk")
    np.savez_compressed(output / "d455-depth.npz", stamp_ns=paired, depth_m=depth,
                        K_full=ks[0].reshape(3, 3), sampling_stride=STRIDE)
    width, height, frame, encoding = next(iter(domains))
    report = dict(
        modality="rendered D455 metric depth, not ground truth or estimated odometry",
        images_in_walk=len(stamps), exact_pairs=len(pairs), width=width, height=height,
        frame=frame, encoding=encoding, decimation_stride=STRIDE,
        paired_hz=float((len(pairs) - 1) / ((paired[-1] - paired[0]) / 1e9)),
        max_gap_ms=float(1000 * period.max()),
        minimum_valid_fraction=float(fractions.min()),
        first_last_overlap_pixels=int(len(abs_delta)),
        first_last_abs_delta_p50_m=float(np.median(abs_delta)),
        first_last_abs_delta_gt_2cm_fraction=float((abs_delta > .02).mean()),
        observed_focal_lengths_px=[float(ks[0, 0]), float(ks[0, 4])],
    )
    (output / "depth-report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("GO2_D455 " + json.dumps(report), flush=True)


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def record(output):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node("m11_go2_depth_probe")
    images, info = {}, {}

    def image(m):
        timestamp = stamp(m)
        if timestamp > 0:
            if timestamp in images:
                raise ValueError("duplicate depth timestamp")
            images[timestamp] = (decode(m.data, m.encoding, m.is_bigendian,
                                         m.width, m.height, m.step),
                                 (m.width, m.height, m.header.frame_id, m.encoding))

    def optics(m):
        timestamp = stamp(m)
        if timestamp > 0:
            info[timestamp] = (m.width, m.height, m.header.frame_id, tuple(m.k))

    node.create_subscription(Image, DEPTH_TOPIC, image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, INFO_TOPIC, optics, qos_profile_sensor_data)
    ready = output / "depth-ready"
    stop = output / "depth-stop"
    deadline = time.monotonic() + 240
    try:
        while not stop.exists() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if not ready.exists() and len(images.keys() & info.keys()) >= 3:
                ready.touch()
            if len(images) > 1500 or len(info) > 1500:
                raise ValueError("depth capture exceeded bounded buffer")
        if not stop.exists():
            raise TimeoutError(f"D455 recorder timed out: {len(images)=}, {len(info)=}")
        save_window(output, images, info)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("output", type=Path)
    record(args.parse_args().output)
