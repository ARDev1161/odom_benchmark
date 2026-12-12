# Go2 D455: depth-only relative body increments

Capture: #151 exact head `65568e67880e80748f9770bd506687ebb4bdd84a`, workflow
48915437333 artifact 16589309283, SHA-256
`dbec49585dffced2176278bbcf600ca7507d95c2a81eec349099e8fff394a3c9`.
Replay requires NumPy and SciPy. The four new tests skip when SciPy is absent
so existing NumPy-only Go2 suites still run their 27 tests. Verify ZIP CRC and run:

```sh
unzip -t capture.zip
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s robots/go2 -p 'test*.py'
OPENBLAS_NUM_THREADS=1 python robots/go2/depth_registration.py capture.zip
```

The 84 modeled D455 frames yield 83 adjacent comparisons. Depth is projected
from native sampled pixels (indices times four) with archived full K. Optical
right/down/forward becomes model left-negative/up-negative/forward. The
zero-RPY mount (+0.28, 0, +0.062 m) offsets points into the modeled body frame
before fitting so rotations are not treated as apparent camera-only translation.
In the upstream pin, `realsense_d455.xacro` sets this mount and a zero sensor
pose; `unitree_go2_robot.xacro` fixes trunk at identity relative to `base_link`,
and `unitree_go2_gazebo.xacro` names `base_link` as the reference child.
The estimate maps current-body scene points into previous-body coordinates.
Increment translation is expressed in previous-body +x forward, +y left, +z up;
angular components are the rotation vector in the same axes, not Euler deltas.
Gazebo model OdometryPublisher position (linear interpolation) and orientation
(SLERP) at exact image timestamps are used only after all fits have been made.

Single-start, point-to-plane SE(3) uses discontinuity-filtered local normals,
nearest scene points, robust residual weights and SVD truncation. Gates fixed
before the archive run: 12 cm correspondence radius, 5 cm plane residual cap,
1.5 cm Huber transition, 25% overlap (at least 120), 16 iterations, singular
ratio 3%, and axis weak-subspace projection below 5%. A reverse fit must also
admit that named axis and agree within 2 cm or 1 degree. This is a local
observability and consistency diagnostic, not proof against repeated geometry
or coincident wrong minima; forward/reverse axis names approximate the same
directions over small adjacent-frame rotations. Rejected components are not
replaced by zero or integrated. No joint or IMU inputs are read.

| Component | Admitted pairs /83 | RMSE | Zero-increment RMSE on same pairs |
|---|---:|---:|---:|
| x | 34 | 0.108 cm | 1.187 cm |
| y | 0 | — | — |
| z | 49 | 0.158 cm | 0.772 cm |
| roll | 74 | 0.116° | 2.000° |
| pitch | 76 | 0.065° | 1.244° |
| yaw | 72 | 0.025° | 1.860° |

Both fits supported the above counts before applying the forward/reverse
agreement gate; it made no further rejections. Lateral motion was never
admitted; residual agreement cannot manufacture observability. Common x/y/yaw
and all-six coverage were both 0/83. Common x/yaw coverage was 34/83 (x as
above, yaw 0.027° vs 1.505° zero). These are **relative increments on the
accepted subset**, not full-trajectory or whole-route errors. Two replays
produced identical report bytes (SHA-256
`2a45c5dc3343524ff4f96b69fe2f006ea12bbd46da70a97c411c0284e1fb07b0`).
All 31 Go2 tests passed locally, including single-plane rejection of tangential
translation and yaw, sign/mount conventions, full-rank 3D motion, and no data.

This is one Gazebo tape, not validation of real D455 noise, timing, motion
blur, or gait/slip robustness. Repeated, conflicting joint timestamps in #151
remain ineligible for contact FK or fusion; no repair was attempted. Keep this
out of filter defaults: next require an independent turn/slip capture with
lateral excitation and scene variation. No production, TF, or Nav2 change.
