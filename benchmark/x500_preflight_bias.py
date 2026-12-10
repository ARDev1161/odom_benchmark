"""Diagnostic only. No truth/GNSS input, no filter parameters as output."""
import argparse
import bisect
import json
import math
from pathlib import Path
from statistics import mean, stdev

BLOCK = 100_000_000


def audit(rows, ready):
    times = [r["stamp_ns"] for r in rows]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("IMU stamps must strictly increase")
    end = bisect.bisect_left(times, ready)
    if end == len(times) or times[end] != ready:
        raise ValueError("readiness stamp has no IMU sample")
    windows = {}
    for ms in (300, 1000):
        start = bisect.bisect_left(times, ready - ms * 1_000_000)
        samples = rows[start:end + 1]
        stamps = times[start:end + 1]
        pairs = [(r["gyro"], r["accel"]) for r in samples]
        if any(len(g) != 3 or len(a) != 3 or not all(map(math.isfinite, g + a)) for g, a in pairs):
            raise ValueError("invalid IMU vectors")
        gap = max((b - a for a, b in zip(stamps, stamps[1:])), default=0)
        span = stamps[-1] - stamps[0]
        peak_rate = max(math.hypot(*g) for g, _ in pairs)
        peak_gravity_error = max(abs(math.hypot(*a) - 9.8) for _, a in pairs)
        columns = list(zip(*(g for g, _ in pairs)))
        # Same stationarity screen as exporter; this is not motion ground truth.
        passed = span >= ms * 1_000_000 - 5_000_000 and gap <= 50_000_000 and peak_rate < .08 and peak_gravity_error < .25
        buckets = [[] for _ in range(ms // 100)]
        origin = ready - ms * 1_000_000
        for stamp, (g, _) in zip(stamps, pairs):
            i = (stamp - origin) // BLOCK
            if i < len(buckets):  # End sample included in window stats, not in next block.
                buckets[i].append(g)
        blocks = [list(map(mean, zip(*b))) for b in buckets if b]
        windows[f"last_{ms}ms"] = dict(
            span_s=span / 1e9, samples=len(samples), max_gap_ms=gap / 1e6,
            peak_rate_rad_s=peak_rate, peak_gravity_error_m_s2=peak_gravity_error,
            stationarity_screen=passed, gyro_mean_rad_s=list(map(mean, columns)),
            sample_sd_rad_s=list(map(stdev, columns)) if len(samples) >= 2 else None,
            nonoverlapping_100ms_blocks=len(blocks),
            block_mean_spread_rad_s=list(map(stdev, zip(*blocks))) if len(blocks) >= 2 else None,
        )
    return dict(ready_imu_stamp_ns=ready, windows=windows, calibrated_prior=False,
                limitation="Preflight windows are from the same capture, not independent stationary calibration or a bound on residual drift.")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("imu", type=Path)
    cli.add_argument("integrity", type=Path)
    args = cli.parse_args()
    r = json.loads(args.integrity.read_text())
    with args.imu.open() as source:
        result = audit([json.loads(line) for line in source if line.strip()], r["ready_imu_stamp_ns"])
    print("X500_PREFLIGHT_BIAS_AUDIT", json.dumps(result, allow_nan=False))
