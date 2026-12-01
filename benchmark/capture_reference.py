"""Recorder-only time support check. Never use reference poses in the estimator."""
from bisect import bisect_left

MAX_TRUTH_GAP_NS = 100_000_000

def bracketed(stamps, target, max_gap_ns=MAX_TRUTH_GAP_NS):
    """An exact truth sample, or two samples with bounded interpolation gap."""
    if target <= 0 or max_gap_ns <= 0 or not stamps:
        return False
    i = bisect_left(stamps, target)
    if i < len(stamps) and stamps[i] == target:
        return True
    return 0 < i < len(stamps) and 0 < stamps[i] - stamps[i-1] <= max_gap_ns

def reference_report(truth, floor_ns, sensor_bounds):
    """Report initial gauge support by physical stream; no pose fitting."""
    stamps = [v["stamp_ns"] for v in truth]
    if any(b <= a for a,b in zip(stamps,stamps[1:])):
        raise ValueError("reference timestamps not strictly increasing")
    first = {k: int(v[0]) for k,v in sensor_bounds.items()}
    covered = {k: t > floor_ns and bracketed(stamps,t) for k,t in first.items()}
    return dict(
        capture_floor_ns=floor_ns,
        first_truth_ns=stamps[0] if stamps else None,
        last_truth_ns=stamps[-1] if stamps else None,
        first_sensor_ns=first,
        last_sensor_ns={k:int(v[1]) for k,v in sensor_bounds.items()},
        first_sensor_truth_bracket=covered,
        initial_truth_covered=bool(covered) and all(covered.values()),
        max_truth_interpolation_gap_ns=MAX_TRUTH_GAP_NS)
