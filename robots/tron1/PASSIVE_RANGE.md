# WF_TRON1A surveyed-plane ranging spike

The pinned model has a **world** tracking camera and a base-mounted
framequat, gyro and accelerometer. There is no stock onboard camera/ranger.
This opt-in fixture adds two native MuJoCo rangefinder sites in front of
the base and one static, contact-disabled box face. The controller, fault,
wheel/IMU exporter, and stock entrypoint defaults are unchanged. Local
same-run controls confirmed identical JSONL bytes for all 6,000 joint/IMU,
truth and wheel-support rows, nominal and fault, with and without either
reflector. Nothing is installed on a physical TRON1.

Two independent *observation configurations* reuse the same dynamics:
square, 0°/3.25 m/clock phase 0 ms; oblique, 25°/3.75 m/phase 4 ms. The
surface is surveyed in an IMU-aligned map (an explicit prerequisite); the
producer gets the rigid sensor mounts, normal, plane offset, two actual
ray depths and vendor-modeled IMU quaternion. Ray origin/direction are
evaluated by the engine; no explicit simulator pose, contact, or ray hit
ID is supplied to the producer. It computes the projection of the base
origin on the wall normal, using both beams to check consistency. A miss,
oblique incidence below 0.5, depth outside (0.05, 7) m, or disagreement
over 5 mm yields no observation. It differences adjacent same-clock
observations over 10 ms, with a causal 500 Hz wheel average in the same
direction. The 0.08 m/s residual threshold reuses the prior tolerance;
it is not tuned to these observations. Comparing contact slip and
wall-normal wheel-speed error is meaningful but not equivalent: either
can occur without the other.

| Fixture and fault phase | Valid intervals | Bilateral-slip endpoints flagged / observed | Range / wheel wall-normal velocity RMSE |
|---|---:|---:|---:|
| Square during 4–4.25 s | 25/25 | 21/22 | <0.001 / 0.361 m/s |
| Oblique during 4–4.25 s | 25/25 | 22/23 | <0.001 / 0.384 m/s |
| Square after 4.25–5 s | 14/75 | 4/4 | <0.001 / 0.570 m/s |
| Oblique after 4.25–5 s | 8/75 | 2/2 | 0.011 / 0.766 m/s |

Nominal [3.5, 5) s: 150/150 valid, zero residual flags in either
configuration. RMSE is calculated only on observed intervals; the near
machine-precision agreement in several windows is idealized
noise-free ranging plus ideal modeled attitude, not hardware accuracy.

**No demonstrated gain over the frozen wheel-dwell admission rule.**
The evaluator samples 500 Hz wheel decisions using only the most recent
*scheduled* 100 Hz residual (no carry beyond the next frame and no latch
or gate). During low traction, the residual did not flag the one
baseline-admitted bilateral-slip tick or three other admitted harmful
ticks. In the release window, neither configuration had usable residuals
for any of the 15 off-model admissions that motivate #148 (wheel support
or slip labels). Square had comparisons at 18/230 baseline-admitted
low-slip ticks in release; oblique 0/230. "Low slip" here is the contact
criterion only, not necessarily "safe" by the full #148 accuracy criterion.
Do not use missing data as a fault decision. Agreement between two rays
does not prove correct data association when both hit something else.
A single plane leaves motion parallel to it unobservable; this result is
not visual odometry, free-space SLAM, independent orientation, or fusion.
The two geometries do not constitute independent traction trials.

## Reproduce

Use the two pins and dependency versions from the branch workflow. Example,
for the oblique fault arm (the other profile is `square`; remove
`--fault-eval both_low_traction` for nominal):

```sh
python -B robots/tron1/headless.py "$MODEL" "$POLICY" capture --wheel-support-eval --fault-eval both_low_traction --range-profile oblique
python -B robots/tron1/wheel_kinematics.py "$MODEL" capture
python -B robots/tron1/passive_range.py capture oblique
```

`range_observations.jsonl` is the measured tape; `range_comparison.jsonl`
is written before opening truth or contact files and `range_score.json`
is evaluator-only. To test export equivalence rerun without
`--range-profile` into a clean sibling directory and use `cmp` on
`sensors.jsonl`, `truth.jsonl` and `wheel_support_eval.jsonl`.
