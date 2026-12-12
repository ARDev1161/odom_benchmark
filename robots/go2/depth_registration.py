"""Benchmark-only relative Go2 body increments from D455 depth pairs."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from zipfile import ZipFile

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

CAPTURE_SHA = "dbec49585dffced2176278bbcf600ca7507d95c2a81eec349099e8fff394a3c9"
MOUNT = np.array([.28, 0., .062])
AXES = ("x", "y", "z", "roll", "pitch", "yaw")
RADIUS = .12
WEAK_RATIO = .03
WEAK_AXIS_PROJECTION = .05
LIMIT_M = .02
LIMIT_RAD = np.deg2rad(1.)


def unproject(depth, k, stride):
    # Optical (right, down, forward) to modeled zero-RPY link (front, left, up).
    j, i = np.indices(depth.shape)
    d = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan)
    p = np.stack([d, -(i * stride - k[0, 2]) * d / k[0, 0],
                  -(j * stride - k[1, 2]) * d / k[1, 1]], axis=-1) + MOUNT
    dx1 = p[1:-1, 2:] - p[1:-1, 1:-1]
    dx2 = p[1:-1, 1:-1] - p[1:-1, :-2]
    dy1 = p[2:, 1:-1] - p[1:-1, 1:-1]
    dy2 = p[1:-1, 1:-1] - p[:-2, 1:-1]
    n = np.cross(dx1 + dx2, dy1 + dy2)
    scale = np.linalg.norm(n, axis=-1)
    ok = (scale > 1e-10)
    for edge in (dx1, dx2, dy1, dy2):
        ok &= np.linalg.norm(edge, axis=-1) < RADIUS
    return p[1:-1, 1:-1][ok], n[ok] / scale[ok, None]


def fit(target, moving):
    p, normal = target
    q, moving_normal = moving
    r, t = Rotation.identity(), np.zeros(3)
    invalid = np.zeros(6, dtype=bool)
    if min(len(p), len(q)) < 120:
        return t, r, invalid
    tree = cKDTree(p)
    for _ in range(16):
        pos = r.apply(q) + t
        dist, idx = tree.query(pos)
        n = normal[idx]
        residual = np.einsum("ij,ij->i", n, pos - p[idx])
        ok = (dist < RADIUS) & (np.abs(residual) < .05)
        ok &= np.abs(np.einsum("ij,ij->i", n, r.apply(moving_normal))) > .9
        if np.count_nonzero(ok) < max(120, len(q) * .25):
            return t, r, invalid
        n, residual = n[ok], residual[ok]
        # Rotation columns normalized to one metre lever arm.
        a = np.column_stack((n, np.cross(pos[ok], n)))
        weight = np.sqrt(np.minimum(1., .015 / np.maximum(1e-12, np.abs(residual))))
        u, s, vt = np.linalg.svd(a * weight[:, None], full_matrices=False)
        strong = s > WEAK_RATIO * s[0]
        valid = np.sum(vt[~strong] ** 2, axis=0) < WEAK_AXIS_PROJECTION ** 2
        step = -vt[strong].T @ ((u[:, strong].T @ (weight * residual)) / s[strong])
        if np.linalg.norm(step) < 1e-6:
            return t, r, valid
        drv = Rotation.from_rotvec(step[3:])
        t, r = drv.apply(t) + step[:3], drv * r
    return t, r, invalid  # do not admit nonconvergence


def paired_fit(a, b, *, diagnostics=False):
    t, r, valid = fit(a, b)  # current frame into previous: camera/body motion
    reverse_t, reverse_r, reverse_valid = fit(b, a)
    same_t, same_r = -reverse_r.inv().apply(reverse_t), reverse_r.inv()
    consistency = np.r_[np.abs(t - same_t) < LIMIT_M,
                         np.abs((r * same_r.inv()).as_rotvec()) < LIMIT_RAD]
    # Require support in the reverse frame for the same named axis too.
    geometry = valid & reverse_valid
    result = t, r, geometry & consistency
    return (*result, geometry) if diagnostics else result


def evaluate(stamps, fits, truth):
    ts = np.array([row["stamp_ns"] for row in truth], dtype=np.int64)
    if np.any(np.diff(ts) <= 0) or stamps[0] < ts[0] or stamps[-1] > ts[-1]:
        raise ValueError("reference must strictly bracket all depth samples")
    origin = ts[0]
    ref = (ts - origin) / 1e9
    query = (stamps - origin) / 1e9
    xyz = np.array([row["xyz"] for row in truth])
    xyz = np.column_stack([np.interp(query, ref, xyz[:, i]) for i in range(3)])
    rot = Slerp(ref, Rotation.from_quat([row["quat_xyzw"] for row in truth]))(query)
    reference_t = rot[:-1].inv().apply(np.diff(xyz, axis=0))
    reference_r = rot[:-1].inv() * rot[1:]
    est = np.array([np.r_[t, r.as_rotvec()] for t, r, _, _ in fits])
    ref = np.column_stack((reference_t, reference_r.as_rotvec()))
    valid = np.array([v for _, _, v, _ in fits])

    def score(sel, axis):
        if not sel.any():
            return {"pairs": 0}
        factor = 100. if axis < 3 else 180. / np.pi
        delta = (est[sel, axis] - ref[sel, axis]) * factor
        zero = ref[sel, axis] * factor
        return {"pairs": int(sel.sum()), "units": "cm" if axis < 3 else "deg",
                "rmse": float(np.sqrt(np.mean(delta ** 2))),
                "zero_rmse": float(np.sqrt(np.mean(zero ** 2)))}

    geometry = np.array([g for _, _, _, g in fits])
    common = np.all(valid, axis=1)
    forward_yaw = np.all(valid[:, [0, 5]], axis=1)
    return {"candidate_pairs": len(fits), "all_axes": int(common.sum()),
            "planar_xy_yaw": int(np.all(valid[:, [0, 1, 5]], axis=1).sum()),
            "geometry_supported_in_both_fits": dict(zip(AXES, geometry.sum(axis=0).tolist())),
            "rejected_by_consistency_after_geometry": dict(zip(AXES, (geometry & ~valid).sum(axis=0).tolist())),
            "forward_yaw_common": {AXES[i]: score(forward_yaw, i) for i in (0, 5)},
            "axes": {name: score(valid[:, i], i) for i, name in enumerate(AXES)},
            "all_axis_common": {n: score(common, i) for i, n in enumerate(AXES)}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive")
    args = parser.parse_args()
    with open(args.archive, "rb") as f:
        raw = f.read()
    if sha256(raw).hexdigest() != CAPTURE_SHA:
        raise ValueError("not the frozen #151 capture")
    with ZipFile(BytesIO(raw)) as archive:
        with np.load(BytesIO(archive.read("d455-depth.npz")), allow_pickle=False) as d:
            stamps = d["stamp_ns"]
            if len(stamps) != 84 or np.any(np.diff(stamps) <= 0):
                raise ValueError("invalid capture timing")
            clouds = [unproject(frame, d["K_full"], int(d["sampling_stride"])) for frame in d["depth_m"]]
        fits = [paired_fit(a, b, diagnostics=True) for a, b in zip(clouds[:-1], clouds[1:])]
        # No reference bytes are read before freezing all predictions.
        truth = [json.loads(line) for line in archive.read("truth.jsonl").splitlines()]
    print(json.dumps(evaluate(stamps, fits, truth), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
