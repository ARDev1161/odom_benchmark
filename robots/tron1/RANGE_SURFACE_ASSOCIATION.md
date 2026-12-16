# TRON1: three-ray wall geometry does not identify the wall

This is an independent offline MuJoCo 3.3.7 run of the pinned WF_TRON1A and
CPU ONNX policy. It has no route to live actuators and changes no estimator,
sensor-admission or robot defaults. Geometry receives only the sampled IMU
orientation, ranges and fixture calibration. A separate raycast verifies
which surface each distance belongs to, for scoring only.

The new route commands 0.21 m/s from 2.65–8.45 s and +0.19 rad/s yaw from
3.05–6.65 s; nominal displacement 0.877 m and measured net yaw +0.089 rad.
The nominal wall has normal −13°, near face 3.8 m. Observation rate 100 Hz
with 2 ms phase; wheel logging 500 Hz. Alongside the horizontal pair, test
a third same-body beam 20 cm higher at +12° elevation. A test-only gate
requires nondegenerate measured point geometry, a wall-like surface normal
and agreement along the surveyed normal. No velocity interval bridges
a missing or invalid observation.

| Independent control | Two beams | Three beams |
|---|---:|---:|
| Moving nominal, accepted surveyed-wall samples | 1200/1200 | 1200/1200 |
| Low traction, accepted wall samples in [4.00,4.25) s | 14/25 | 14/25 |
| Low traction, accepted wall samples in [4.25,5.00) s | 0/75 | 0/75 |
| Fixed floor-only poses, wrong floor accepted as wall | 12/12 | 0/12 |
| Moving nearer parallel panel, wrong target accepted | 1200/1200 | 1200/1200 |

The parallel-panel arm estimates a position 1.15 m off along the wall normal.
It sees the same wrong plane continuously, so that bias cancels in
consecutive-difference velocity; this is **not** a measured 1.15 m/s error.
Floor-only poses test surface geometry, not moving robot recovery. The true
samples are ideal simulator returns; no hardware or depth-noise gain is
established. **Do not enable in fusion.** A geometrically wall-like return
needs an independent positive cue to identify the intended wall.

Vendor revisions and policy model hashes are enforced by the pinned capture.
The three ranged runs reproduce the stock same-scenario sensor, pose and
contact files byte-for-byte. Both independent repeats reproduce all generated
JSON/JSONL (including the report, SHA256
`2bda3a413e1762554d7e68d9ae8d7cd075aa85e1d141ab42cb13630643afad61`).

Run with the dependencies in HEADLESS.md:
```sh
bash robots/tron1/run_range_association.sh "$MODEL" "$POLICY" ./association-run
```
