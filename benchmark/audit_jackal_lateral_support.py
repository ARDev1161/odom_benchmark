"""Audit lateral-support loss using exactly the captured Jackal events and real replay CLI."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

LIDAR = "lidar2d_0_laser"
SOURCE_HASH = "a20a6384d02426dabfb46ec5e605f6ca07ecd46a9c389ed79fa68e4ed2c01e97"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def remove_gap(source, output, start, end):
    """Drop intervals overlapping the blackout, not just nominal end stamps."""
    removed = 0
    with source.open(newline="") as a, output.open("w", newline="") as b:
        reader = csv.DictReader(a)
        writer = csv.DictWriter(b, fieldnames=reader.fieldnames, lineterminator="\n")
        writer.writeheader()
        for row in reader:
            if row["source"] == LIDAR and int(row["stamp_ns"]) >= start and int(row["start_ns"]) < end:
                removed += 1
            else:
                writer.writerow(row)
    return removed


def audit(source, exe, out):
    require(hashlib.sha256(source.read_bytes()).hexdigest() == SOURCE_HASH, "wrong recorded events")
    with source.open(newline="") as f:
        clock = [int(r["stamp_ns"]) for r in csv.DictReader(f) if r["source"] == "clock"]
    require(len(clock) == 15625, "wrong source clock")
    out.mkdir(parents=True, exist_ok=True)

    def replay(backend, name, file, mask):
        timeline, summary = (out / (backend + "-" + name + ext) for ext in (".jsonl", ".json"))
        subprocess.run([str(exe.resolve()), str(file), mask, backend, "ungated", str(timeline), str(summary)], check=True)
        data, stats = rows(timeline), json.loads(summary.read_text())
        require([r["stamp_ns"] for r in data] == clock, "clock changed")
        require(all(not r["trajectory_gap"] for r in data), "unexpected sticky trajectory gap")
        for sensor, n in {"wheel": 15571, "imu": 15631}.items():
            require(stats["sources"][sensor]["attempted"] == stats["sources"][sensor]["accepted"] == n,
                    "wheel/IMU admission changed")
        return data, stats

    report = {"scope": "simulation-only availability; no truth consumed", "events_sha256": SOURCE_HASH, "cases": []}
    baseline_mask, complete_mask = "imu,wheel", "imu," + LIDAR + ",wheel"
    for backend in ("mherb.ekf", "mherb.ukf"):
        wheels, _ = replay(backend, "no-lidar", source, baseline_mask)
        nominal, nominal_stats = replay(backend, "nominal", source, complete_mask)
        require(all(not r["valid"] and not r["vy_observed"] for r in wheels),
                "wheel+gyro unexpectedly provided full-planar velocity support")
        require(nominal_stats["sources"][LIDAR]["accepted"] == 1563, "nominal LiDAR admission")
        for pct in (25, 50, 75):
            start = clock[len(clock) * pct // 100]
            end = start + 2_000_000_000
            dropped_input = out / f"blackout-{pct}.csv"
            removed = remove_gap(source, dropped_input, start, end)
            require(removed > 0, "empty blackout")
            masked, masked_stats = replay(backend, f"blackout-{pct}", dropped_input, complete_mask)
            require(masked_stats["sources"][LIDAR]["accepted"] == 1563 - removed,
                    "remaining LiDAR observations not accepted")
            interior = [i for i, t in enumerate(clock) if start + 500_000_000 <= t < end]
            require(bool(interior), "no interior clock samples")
            require(all(nominal[i]["valid"] and nominal[i]["vy_observed"] for i in interior),
                    "nominal replay lacked independent lateral support in blackout interior")
            require(all(not masked[i]["valid"] and not masked[i]["vy_observed"] for i in interior),
                    "local validity or physical vy survived LiDAR blackout")
            recover = next((r["stamp_ns"] for r in masked if r["stamp_ns"] >= end and r["valid"] and r["vy_observed"]), None)
            require(recover is not None and recover - end <= 500_000_000, "lateral support did not recover")
            report["cases"].append({
                "backend": backend, "percent_clock": pct, "blackout_start_ns": start, "blackout_end_ns": end,
                "lidar_events_removed": removed, "interior_ticks": len(interior),
                "nominal_valid_ticks": sum(r["valid"] for r in nominal),
                "blackout_valid_ticks": sum(r["valid"] for r in masked),
                "recovery_after_end_ms": (recover - end) / 1_000_000,
            })
    (out / "jackal-lateral-support.json").write_text(json.dumps(report, indent=2) + "\n")
    print("JACKAL_LATERAL_SUPPORT", json.dumps(report))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("exe", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    audit(a.source, a.exe, a.output)
