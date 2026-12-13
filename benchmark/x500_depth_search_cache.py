"""Benchmark-only exact cache/vectorization of the frozen X500 depth scorer."""
from ctypes import CDLL, c_double, c_int, c_size_t
from functools import lru_cache
from itertools import product
from pathlib import Path
import os
import platform
import subprocess
import tempfile

import numpy as np


def _cpu_has(flag):
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        return False
    try:
        flags = [line.split(":", 1)[1].split() for line in Path("/proc/cpuinfo").read_text().splitlines()
                 if line.partition(":")[0].strip() == "flags"]
    except OSError:
        return False
    return bool(flags) and all(flag in row for row in flags)


def _packed_supported():
    return _cpu_has("sse4_1")


def _vector_supported():
    return _cpu_has("avx2")


@lru_cache(maxsize=4)
def _kernel(packed_projection=False, *, vector_pixels=False, gather_pixels=False):
    if gather_pixels and not vector_pixels:
        raise ValueError("gather pixels requires vector pixels")
    if packed_projection and vector_pixels:
        raise ValueError("select one projection kernel")
    if vector_pixels and not _vector_supported():
        raise RuntimeError("vector pixels needs Linux x86-64 with AVX2")
    if packed_projection and not _packed_supported():
        raise RuntimeError("packed projection needs Linux x86-64 with SSE4.1")
    flags = ["-msse4.1", "-DX500_PACKED_PROJECTION"] if packed_projection else []
    if vector_pixels:
        flags = ["-mavx2", "-DX500_VECTOR_PIXELS"]
        if gather_pixels:
            flags.append("-DX500_MASKED_GATHER")
    # Use a private build directory; loading happens once, outside timed replay.
    with tempfile.TemporaryDirectory(prefix="x500-depth-cost-") as tmp:
        library = Path(tmp) / "cost.so"
        subprocess.run([os.environ.get("CC", "cc"), "-O3", "-fno-fast-math", "-ffp-contract=off",
                        *flags, "-fPIC", "-shared", str(Path(__file__).with_name("x500_depth_cost.c")),
                        "-o", str(library), "-lm"], check=True)
        fn = CDLL(str(library)).x500_residuals
    doubles = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
    floats = np.ctypeslib.ndpointer(dtype=np.float32, ndim=1, flags="C_CONTIGUOUS")
    fn.argtypes = [c_size_t, doubles, doubles, floats, floats, c_size_t, c_size_t,
                   *([c_double] * 6), c_int, doubles]
    fn.restype = None
    return fn


def register_depth(a, b, K, *, refine=True, sample_stride=4, packed_projection=False, vector_pixels=False,
                   gather_pixels=False):
    if gather_pixels and not vector_pixels:
        raise ValueError("gather pixels requires vector pixels")
    if packed_projection and vector_pixels:
        raise ValueError("select one projection kernel")
    # Depth pixels and intrinsics only; no commanded poses or evaluator data.
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    if type(sample_stride) is not int or sample_stride not in (4, 8, 16):
        raise ValueError("sample stride must be 4, 8 or 16 pixels")
    v, u = np.mgrid[40:440:sample_stride, 95:545:sample_stride]
    z = a[v, u]
    valid = np.isfinite(z) & (z > 1) & (z < 10)
    # Preserve the existing support fraction; periodic invalid pixels can
    # alias with the sparse phase even when the original input passed admission.
    if sample_stride != 4 and np.count_nonzero(valid)*11300 < 1000*z.size:
        return register_depth(a, b, K, refine=refine, packed_projection=packed_projection,
                              vector_pixels=vector_pixels, gather_pixels=gather_pixels)
    x, y, z = ((u[valid] - cx) * z[valid] / fx, (v[valid] - cy) * z[valid] / fy, z[valid])
    assert sample_stride != 4 or len(z) >= 1000
    costs, trig, shifted_x, shifted_z = {}, {}, {}, {}
    # Keep arithmetic order and rounding intact. Reuse only identical operands.
    width, height = b.shape[1], b.shape[0]
    native = (x.dtype == y.dtype == np.float64 and z.dtype == b.dtype == np.float32)
    if (packed_projection or vector_pixels) and not native:
        raise ValueError("vector projection needs the native float32-depth path")
    if vector_pixels:
        kernel = _kernel(vector_pixels=True, gather_pixels=gather_pixels)
    elif packed_projection:
        kernel = _kernel(True)
    else:
        kernel = _kernel() if native else None
    if native:
        flat = np.ravel(b)
        residuals = np.empty(len(z), dtype=np.float64)
        legacy = (np.float64(.123) * np.empty(0, dtype=np.float32)).dtype == np.float32
    def cost(tx_mm, tz_mm, yaw_centideg):
        key = tx_mm, tz_mm, yaw_centideg
        if key not in costs:
            if yaw_centideg not in trig:
                angle = np.deg2rad(yaw_centideg / 100)
                trig[yaw_centideg] = np.cos(angle), np.sin(angle)
            if tx_mm not in shifted_x:
                shifted_x[tx_mm] = x - tx_mm / 1000
            if tz_mm not in shifted_z:
                shifted_z[tz_mm] = z - tz_mm / 1000
            c, s = trig[yaw_centideg]
            x0, z0 = shifted_x[tx_mm], shifted_z[tz_mm]
            if native:
                kernel(len(z), x0, y, z0, flat, width, height, c, s, fx, fy, cx, cy, legacy, residuals)
                error = residuals
            else:
                xx, d = c * x0 + s * z0, -s * x0 + c * z0
                uu = np.rint(fx * xx / d + cx).astype(int)
                vv = np.rint(fy * y / d + cy).astype(int)
                ok = (uu >= 0) & (uu < width) & (vv >= 0) & (vv < height)
                error = np.full(len(z), 0.30)
                diff = np.abs(b[vv[ok], uu[ok]] - d[ok])
                error[ok] = np.where(np.isfinite(diff), np.minimum(diff, 0.30), 0.30)
            costs[key] = float(np.mean(error))
        return costs[key]
    axes = range(-400, 401, 50)
    yaws = range(-400, 401, 100) if refine else (0,)
    best = min(product(axes, axes, yaws), key=lambda p: cost(*p))
    if refine:
        for translation_step, yaw_step in ((10, 20), (2, 5)):
            ii, jj, kk = best
            best = min(((ii+i*translation_step, jj+j*translation_step, kk+k*yaw_step)
                        for i,j,k in product(range(-3,4), repeat=3)
                        if abs(ii+i*translation_step) <= 400 and abs(jj+j*translation_step) <= 400
                        and abs(kk+k*yaw_step) <= 400), key=lambda p: cost(*p))

    tx, tz, yaw = best
    min_cost = cost(*best)
    # Also vary one axis about the refined optimum, so a lower fine-grid cost
    # alone does not certify lateral observability on the front-wall control.
    for alt in (tx - 100, tx + 100):
        if abs(alt) <= 400:
            cost(alt, tz, yaw)
    lateral_margin = min(c for (x0, _, _), c in costs.items() if abs(x0 - tx) >= 95) - min_cost
    return dict(optical_tx_m=tx/1000, optical_tz_m=tz/1000, camera_yaw_deg=yaw/100,
                min_cost_m=min_cost, lateral_margin_m=lateral_margin,
                lateral_confident=lateral_margin > 0.0015,
                accepted_optical_tx_m=tx/1000 if lateral_margin > 0.0015 else None,
                source_depth_samples=len(z),
                search_evaluations=len(costs))
