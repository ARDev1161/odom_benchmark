# TRON1 wheel re-admission after unloading (simulation-only)

This offline audit reuses [#121](https://github.com/ARDev1161/odom_benchmark/pull/121)
head `e972d97d810aabfcb83a858d69cdd9d0d351fe83`, [run 48654577651](https://github.com/ARDev1161/odom_benchmark/actions/runs/48654577651).
It is not a contact detector, new observation, or production recommendation.

The [pinned WF_TRON1A model](https://github.com/limxdynamics/tron1-robot-description/blob/8e44031d1e7aebb54e493f100c9d10a6963d9855/pointfoot/WF_TRON1A/xml/robot.xml)
declares frame orientation, gyro and accelerometer. No sensor measures contact
load, actuator torque or independent translational velocity. The camera is a
world-side trackcom viewer, not onboard odometry. The measured archive fields
are stamps, joint positions and rates, gyro and accelerometer; normal force,
contact-material slip and pose are present only as simulator evaluator truth.
Motor control torque is not a measurement of contact load. Wheel agreement
does not bound a common-mode velocity error; IMU acceleration cannot recover a
steady absolute-velocity offset.

## Matched replay

Apply the existing #106 disagreement limit (≤0.15 m/s) to the archived
measured-only articulated wheel hypotheses. Compare immediate acceptance
against requiring 20 elapsed ms of uninterrupted accepted samples (11 samples
at 2 ms), reset on missing estimate or disagreement. No fault schedule or
contact data enters either acceptance rule. The 20 ms is a single diagnostic
comparison, not a tuned threshold.

Evaluator-only definitions: off-model = no positive dual support OR peak
per-wheel material-point slip ≥0.08 m/s. A safe sample is on-model with planar
body-frame velocity error ≤0.08 m/s; truth velocity is the central derivative
of simulator position rotated by simulator attitude. Both rules use the same
half-open [4.250, 5.000) s window (375 ticks per case), relative times below
are measured from 4.250 s (scheduled fault end). Nominal uses identical windows.
These are per-tick, not per-independent-event counts.

| Case | Admitted immediate → dwell | Off-model admitted | Safe withheld | First admitted (ms) | First safe admit (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Nominal | 375 → 375 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| Left unloaded | 188 → 166 | 28 → 13 | 7 → 14 | 280 → 300 | 288 → 300 |
| Both low traction | 255 → 245 | 18 → 15 | 0 → 7 | 84 → 104 | 90 → 104 |

In left unloading the first positive dual-support sample is at +0 ms, the
first low-slip dual-support sample at +42 ms, and the first safe ungated
sample at +56 ms. Those are first occurrences, not stable recovery. Under
bilateral traction loss the +0 ms dual-support sample still slips, and the
first safe ungated sample is +90 ms. The dwell filters some premature
re-admissions but still admits off-model ticks; during [4.000, 4.250) s it
does not remove the 2 unloading and 4 bilateral off-model admissions.
Do not interpret this as evidence for deploying a gate or claiming a general
accuracy improvement. A hardware-backed load signal could test support, but
alone would not establish low slip; ground-relative aiding needs a separate
observable that is not in these archives.

## Reproduce

Download the original ZIPs (not unzipped or repacked) from the run above in
order: nominal artifact `16459817293`, left-unloaded `16458109484`,
both-low-traction `16459797332`. Copy the Python block below into the here-doc
or execute it as a Python file with the same three path arguments. The scorer
validates SHA-256, field boundaries and all 6,000 aligned 2 ms stamps in each
stream. It outputs all windows, including the secondary [4.250, 4.300) and
[4.250, 4.500) s windows.

```sh
python - tron1-imu-delta-nominal.zip tron1-imu-delta-left_unloaded.zip tron1-imu-delta-both_low_traction.zip <<'PY'
import hashlib, json, math, sys, zipfile
from pathlib import Path

CASES = (
    ("nominal", "f40a01aa1f0eeea91f0be57bee2da2ef70be128737e0617f1efa919d6c62a409"),
    ("left_unloaded", "daa3505256fce1eecb347d246985dc408d68979431f8ab259b7f91a2c5583c01"),
    ("both_low_traction", "c9e74921c2e205313bfb09a9e7308ef0a5fc1b4d5e158a91870d2dc3e547036f"),
)
WINDOWS = ((3500, 4000), (4000, 4250), (4250, 4300),
           (4250, 4500), (4250, 5000))

def cross(a, b):
    return [a[i-2] * b[i-1] - a[i-1] * b[i-2] for i in range(3)]

def world_to_body(q, v):
    u = [-x for x in q[1:]]
    c = cross(u, v)
    return [x + 2 * (q[0] * y + z) for x, y, z in zip(v, c, cross(u, c))]

def decisions(wheels):
    since = None
    out = []
    for i, w in enumerate(wheels):
        if w["stamp_ns"] != i * 2_000_000:
            raise ValueError("non-contiguous 2ms wheel clock")
        ms = 2 * i
        valid = (w["articulated_xyz_m_s"] is not None
                 and w["left_right_delta_m_s"] <= .15)
        since = (ms if since is None else since) if valid else None
        out.append((valid, since is not None and ms - since >= 20))
    return out

def evaluate(path, digest):
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"digest mismatch: {path}")
    with zipfile.ZipFile(path) as archive:
        def read(name):
            with archive.open(name + ".jsonl") as stream:
                return list(map(json.loads, stream))
        wheels = read("wheel_kinematics")
        gates = decisions(wheels)  # No truth, case label, or schedule input.
        truth, contact, raw = [read(n) for n in (
            "truth", "wheel_support_eval", "sensors")]
    if not all(len(x) == 6000 for x in (wheels, truth, contact, raw)):
        raise ValueError("expected 6000 rows per stream")
    rows = []
    for i, (w, t, s, m) in enumerate(zip(wheels, truth, contact, raw)):
        if len({x["stamp_ns"] for x in (w, t, s, m)}) != 1:
            raise ValueError("unaligned timestamp")
        if set(m) != {"stamp_ns", "q", "dq", "gyro", "accel"}:
            raise ValueError("unexpected measured input fields")
        ms = 2 * i
        if not 3500 <= ms < 5000:
            continue
        supports = s["left"], s["right"]
        dual = all(x is not None and x["normal_load_n"] > 0 for x in supports)
        on_model = dual and max(x["max_slip_m_s"] for x in supports) < .08
        velocity = [(p - q) / .004 for p, q in zip(
            truth[i + 1]["position"], truth[i - 1]["position"])]
        vx, vy, _ = world_to_body(t["quat_wxyz"], velocity)
        est = w["articulated_xyz_m_s"]
        safe = on_model and est is not None and math.hypot(est[0]-vx, est[1]-vy) <= .08
        rows.append((ms, dual, on_model, safe, gates[i]))
    report = {}
    for lo, hi in WINDOWS:
        window = [r for r in rows if lo <= r[0] < hi]
        first = lambda predicate: next((r[0]-lo for r in window if predicate(r)), None)
        result = {"rows": len(window), "first_dual": first(lambda r: r[1]),
                  "first_on_model": first(lambda r: r[2]),
                  "first_safe_raw": first(lambda r: r[3])}
        for j, gate in enumerate(("immediate", "dwell")):
            admitted = [r for r in window if r[4][j]]
            result[gate] = dict(admitted=len(admitted),
                off_model=sum(not r[2] for r in admitted),
                safe_withheld=sum(r[3] and not r[4][j] for r in window),
                first=first(lambda r: r[4][j]),
                first_safe=first(lambda r: r[4][j] and r[3]))
        report[f"{lo}:{hi}"] = result
    return report

if __name__ == "__main__":
    # Require exact archive order and refuse stale or modified fixture bytes.
    if len(sys.argv) != 4:
        sys.exit("usage: python - NOMINAL.zip LEFT_UNLOADED.zip BOTH_LOW_TRACTION.zip")
    print(json.dumps({case: evaluate(Path(p), digest)
                      for (case, digest), p in zip(CASES, sys.argv[1:])}, indent=2))
PY
```
