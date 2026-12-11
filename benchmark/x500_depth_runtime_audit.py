"""Replay the verified observations; compare all outputs except runtime exactly."""
import argparse
import hashlib
import io
import json
import platform
import statistics
import subprocess
import textwrap
import time
import zipfile
from pathlib import Path

import numpy as np

from x500_depth_search_cache import register_depth


ARTIFACT_SHA256 = "201a53cc30f286d671b1cfcc39e931b17d16b563a2c657c7d853574c16c668ea"
ANCESTOR = "5649b83a2a3c7bd439acf15c8b070d41fdf2477e"


def frozen_temporal_functions():
    workflow = subprocess.check_output([
        "git", "show", f"{ANCESTOR}:"
        ".github/workflows/m11-x500-depth-temporal.yml",
    ], cwd=Path(__file__).resolve().parent, text=True)
    start = workflow.index("          def register_depth(")
    stop = workflow.index("          def self_test()", start)
    scope = {"np": np, "time": time}
    exec(textwrap.dedent(workflow[start:stop]), scope)
    return scope["register_depth"], scope["estimate_sequence"]

def untimed(rows):
    return [{k: v for k, v in row.items() if k != "registration_ms"} for row in rows]


def benchmark(artifact, repeats=3):
    if repeats < 1:
        raise ValueError("repeats must be positive")
    raw = artifact.read_bytes()
    if hashlib.sha256(raw).hexdigest() != ARTIFACT_SHA256:
        raise ValueError("mismatched GitHub artifact ZIP; expected exact #137 archive")
    reference, estimate = frozen_temporal_functions()
    results = {
        "artifact_sha256": ARTIFACT_SHA256, "ancestor": ANCESTOR, "repeats": repeats,
        "python": platform.python_version(), "numpy": np.__version__, "machine": platform.machine(),
    }
    with zipfile.ZipFile(io.BytesIO(raw)) as archive:
        for run in ("nominal", "gap"):
            path = f"observation-{run}.npz"
            with np.load(io.BytesIO(archive.read(path)), allow_pickle=False) as obs:
                stamps, depths, k = obs["stamps_ns"], obs["depths_m"], obs["K"]
            historic = json.loads(archive.read(f"depth-only-estimates-{run}.json"))
            results[run] = {}
            for name, refine in (("refined", True), ("grid_5cm_no_yaw_ungated", False)):
                timings = {variant: [] for variant in ("original", "cached")}
                # Warm both implementations on the same image pair before symmetric timing.
                reference(depths[0], depths[1], k, refine=refine)
                register_depth(depths[0], depths[1], k, refine=refine)
                for i in range(repeats):
                    variants = [("original", reference), ("cached", register_depth)]
                    measured = {}
                    for variant, function in (variants if i % 2 == 0 else reversed(variants)):
                        measured[variant] = estimate(stamps, depths, k, refine=refine, register=function)
                        timings[variant].extend(row["registration_ms"] for row in measured[variant]
                                                if row["registration_ms"] is not None)
                    orig, cached = (untimed(measured[n]) for n in ("original", "cached"))
                    if orig != cached:
                        raise AssertionError(f"non-runtime result differs: {run}/{name}")
                    frozen = untimed(historic[name])
                    if len(frozen) != len(cached):
                        raise AssertionError(f"historical row count differs: {run}/{name}")
                    # Cross-run libraries can differ in last-bit roundoff, but not in status/search paths.
                    for j, (old, new) in enumerate(zip(frozen, cached)):
                        for key in new.keys() - {"estimate", "pose"}:
                            if old[key] != new[key]:
                                raise AssertionError(f"historical result differs: {run}/{name} row {j}/{key}")
                        if old["pose"] is None or new["pose"] is None:
                            if old["pose"] != new["pose"]:
                                raise AssertionError(f"historical pose presence differs: {run}/{name} row {j}")
                        else:
                            np.testing.assert_allclose(old["pose"], new["pose"], rtol=0, atol=1e-12)
                        if ("estimate" in old) != ("estimate" in new):
                            raise AssertionError(f"historical estimate presence differs: {run}/{name} row {j}")
                        if "estimate" in new:
                            for key, value in new["estimate"].items():
                                if key in {"min_cost_m", "lateral_margin_m"}:
                                    np.testing.assert_allclose(old["estimate"][key], value, rtol=0, atol=1e-7)
                                elif old["estimate"][key] != value:
                                    raise AssertionError(f"historical estimate differs: {run}/{name} row {j}/{key}")
                stats = {variant: dict(samples=len(ms), median_ms=statistics.median(ms), max_ms=max(ms))
                         for variant, ms in timings.items()}
                results[run][name] = dict(statuses=[r["status"] for r in cached], exact_outcome_equality=True,
                    speedup=stats["original"]["median_ms"] / stats["cached"]["median_ms"], **stats)
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact_zip", type=Path)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    print(json.dumps(benchmark(args.artifact_zip, args.repeats), indent=2))
