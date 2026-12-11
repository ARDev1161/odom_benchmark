
"""Offline X500 depth keyframes; no ROS, IMU, controls, or truth in selection."""
import numpy as np

MIN_NS = 200_000_000
MAX_NS = 700_000_000
MIN_JOINT = .70
MIN_CHANGE = .01


def select_indices(stamps, depths, *, transport_max_ns):
    """Causal, no lookahead or end-of-stream forced frame. Use the frozen ROI."""
    if len(stamps) != len(depths) or any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("inputs must be aligned and stamps strictly increasing")
    if transport_max_ns <= 0:
        raise ValueError("transport bound must be positive")
    selected, previous, ref = [], None, None
    for i, (stamp, depth) in enumerate(zip(stamps, depths)):
        roi = depth[40:440:4, 95:545:4]
        valid = np.isfinite(roi) & (roi > 1) & (roi < 10)
        gap = previous is not None and stamp - previous > transport_max_ns
        previous = stamp
        if valid.mean() < MIN_JOINT:
            selected.append((i, "missing" if np.isnan(depth).all() else "low_support"))
            ref = None
            continue
        if ref is None or gap:
            reason = "gap_before" if gap and ref is not None else "anchor"
        else:
            mask = valid & ref_valid
            if mask.mean() < MIN_JOINT:
                selected.append((i, "low_support"))
                ref = None
                continue
            elapsed = stamp - stamps[ref]
            if elapsed < MIN_NS:
                continue
            change = np.quantile(np.abs(roi[mask] - ref_roi[mask]) / ref_roi[mask], .75)
            if change >= MIN_CHANGE:
                reason = "change"
            elif elapsed >= MAX_NS:
                reason = "deadline"
            else:
                continue
        selected.append((i, reason))
        ref, ref_roi, ref_valid = i, roi, valid
    return selected


def latest_only(selected, arrivals, service_ns):
    """Simulated non-preemptive worker with one pending candidate.

    Metadata-only anchor/barrier events are immediate; barriers drop pending
    work, but do not cancel any already running solve. At ties the worker
    takes the old pending candidate before processing new arrivals.
    """
    if service_ns <= 0 or any(b < a for a, b in zip(arrivals, arrivals[1:])):
        raise ValueError("requires ordered arrivals and positive service time")
    rows, dropped, pending, finish = [], [], None, None
    for i, reason in selected:
        arrival = arrivals[i]
        if pending is not None and finish <= arrival:
            j, why = pending
            rows.append((j, why, finish, finish + service_ns))
            finish += service_ns
            pending = None
        if reason in {"anchor", "missing", "low_support", "gap_before"}:
            if pending is not None:
                dropped.append(pending[0])
                pending = None
            rows.append((i, reason, arrival, arrival))
        elif finish is None or finish <= arrival:
            finish = arrival + service_ns
            rows.append((i, reason, arrival, finish))
        else:
            if pending is not None:
                dropped.append(pending[0])
            pending = i, reason
    if pending is not None:
        i, reason = pending
        rows.append((i, reason, finish, finish + service_ns))
    return rows, dropped
