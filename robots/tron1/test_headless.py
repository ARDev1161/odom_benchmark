"""Fail-closed contract for a recorded no-renderer TRON1 simulation."""
import json
import math
import sys
from pathlib import Path

out = Path(sys.argv[1])

def read(name):
    return [json.loads(line) for line in (out / name).read_text().splitlines()]

sensor, truth = read("sensors.jsonl"), read("truth.jsonl")
summary = json.loads((out / "summary.json").read_text())
assert len(sensor) == len(truth) == 6000
assert all(b["stamp_ns"] - a["stamp_ns"] == 2_000_000 for a, b in zip(sensor, sensor[1:]))
assert all(a["stamp_ns"] == b["stamp_ns"] for a, b in zip(sensor, truth))
for row in sensor:
    assert set(row) == {"stamp_ns", "q", "dq", "gyro", "accel"}
    lengths = {"q": 8, "dq": 8, "gyro": 3, "accel": 3}
    assert all(len(row[key]) == size and all(map(math.isfinite, row[key])) for key, size in lengths.items())
for row in truth:
    assert set(row) == {"stamp_ns", "position", "quat_wxyz"}
    assert len(row["position"]) == 3 and len(row["quat_wxyz"]) == 4
    assert all(map(math.isfinite, row["position"] + row["quat_wxyz"]))
assert len(set(summary["joint_names"])) == 8
assert summary["min_up_cos"] > 0.7
assert summary["forward_distance_m"] > 0.3
if summary.get("trajectory") == "turn_holdout":
    def yaw(row):
        w, x, y, z = row["quat_wxyz"]
        return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    observed = yaw(truth[2500]) - yaw(truth[1750])
    turn = math.atan2(math.sin(observed), math.cos(observed))
    assert .12 < abs(turn) < .5, turn
else:
    assert 0.15 < summary["turn_rad"] < 1.5
stopping_distance = math.dist(truth[5500]["position"][:2], truth[-1]["position"][:2])
assert stopping_distance < 0.1, stopping_distance
print(summary)
