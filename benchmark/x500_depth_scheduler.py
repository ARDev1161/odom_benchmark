"""Open-loop single-worker latency audit on the sealed X500 depth holdout.

Observation callbacks and stopwatch service durations are on separate clocks.
Use elapsed intervals only; never subtract simulator headers from wall clocks.
No frame loss, transport, publisher work, or control is modeled.
"""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import time

import numpy as np

from x500_depth_keyframe_replay import read_images
from x500_depth_packed_replay import checked_archive
from x500_depth_runtime_audit import frozen_temporal_functions, untimed
from x500_depth_search_cache import register_depth
from x500_depth_sparse_holdout import selected_inputs

HOLDOUT = "e5bb21eabe85e7c12a684d7cfb3540c0640c2bdf1978a1ba34738dd302a18fc9"
BUDGET_NS = 200_000_000
ARMS = ("packed", "vector")


def fifo(arrival_ns, service_ns, deadline_ns):
    if (not arrival_ns or len(arrival_ns) != len(service_ns) or deadline_ns <= 0
            or any(s <= 0 for s in service_ns)
            or any(b < a for a, b in zip(arrival_ns, arrival_ns[1:]))):
        raise ValueError("need aligned monotonic arrivals, positive service and deadline")
    rows, finish = [], arrival_ns[0]
    for arrival, service in zip(arrival_ns, service_ns):
        start = max(arrival, finish)
        finish = start + service
        response = finish - arrival
        rows.append(dict(wait_ns=start - arrival, finish_ns=finish, response_ns=response,
                         met_deadline=response <= deadline_ns))
    return rows


def audit(input_zip):
    with checked_archive(input_zip, HOLDOUT) as z:
        stamps, depths, k = selected_inputs(*read_images(z, "moving-observations.npz"))
        meta = json.loads(z.read("holdout-capture.json"))
    _, estimate = frozen_temporal_functions()
    arrivals = {}
    for stamp in map(int, stamps):
        arrivals[stamp] = max(meta[key][str(stamp)]
                             for key in ("depth_callbacks_ns", "info_callbacks_ns"))
    ref = None
    measurements = {arm: [] for arm in ARMS}
    for arm in ARMS:
        register_depth(depths[0], depths[1], k, packed_projection=(arm == "packed"),
                       vector_pixels=(arm == "vector"))
    for i in range(4):
        for arm in ARMS[i % 2:] + ARMS[:i % 2]:
            services = []

            def timed(a, b, intrinsic, *, refine):
                t0 = time.perf_counter_ns()
                out = register_depth(a, b, intrinsic, refine=refine,
                                     packed_projection=(arm == "packed"), vector_pixels=(arm == "vector"))
                services.append(time.perf_counter_ns() - t0)
                return out

            rows = estimate(stamps, depths, k, refine=True, register=timed)
            clean = untimed(rows)
            if ref is None:
                ref = clean
            if clean != ref:
                raise ValueError("non-timing replay changed")
            pairs = [(r["previous_stamp_ns"], r["stamp_ns"]) for r in rows if "estimate" in r]
            if len(services) != len(pairs) or len(pairs) != 33 or any(
                    r["status"] != "accepted" for r in rows if "estimate" in r):
                raise ValueError("unexpected pair count or status")
            # Both synchronized endpoints must be available; a pair never becomes
            # ready before an earlier pair since pairs share the original order.
            callbacks = [max(arrivals[a], arrivals[b]) for a, b in pairs]
            capture = [t - callbacks[0] for t in callbacks]
            acquisition = [b - pairs[0][1] for _, b in pairs]
            clocks = {
                "recorded_callbacks": capture,
                "acquisition_intervals_at_1x": acquisition,
                "exact_5hz": [j * BUDGET_NS for j in range(len(pairs))],
            }
            record = {"service_ns": services, "clocks": {}}
            for name, ready in clocks.items():
                trace = fifo(ready, services, BUDGET_NS)
                record["clocks"][name] = dict(
                    met_200ms=sum(r["met_deadline"] for r in trace),
                    waited=sum(r["wait_ns"] > 0 for r in trace),
                    service_met_200ms=sum(s <= BUDGET_NS for s in services),
                    wait_max_ms=max(r["wait_ns"] for r in trace) / 1e6,
                    response_p95_ms=float(np.percentile([r["response_ns"] for r in trace], 95)) / 1e6,
                    response_last_ms=trace[-1]["response_ns"] / 1e6,
                    trace=trace,
                )
            measurements[arm].append(record)
    return dict(pairs_ns=pairs, pair_ready_elapsed_ns=clocks, measurements=measurements,
                exact_non_timing=True, input_sha256=HOLDOUT, machine=platform.machine(),
                numpy=np.__version__, git_head=subprocess.check_output(
                    ["git", "rev-parse", "HEAD"], text=True).strip(),
                audit_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("artifact", type=Path)
    p.add_argument("report", type=Path)
    a = p.parse_args()
    a.report.write_text(json.dumps(audit(a.artifact), indent=2, sort_keys=True) + "\n")
