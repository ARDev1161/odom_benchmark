# TRON1 WF_TRON1A headless bring-up

This experimental capture uses CPU-only MuJoCo 3.3.7, not Gazebo. The
official Apache-2.0 LimX model repository provides the exact model and meshes;
the separate official Apache-2.0 LimX Python deployment repository provides the
unmodified WheelfootController and two ONNX files (encoder and policy). Their
exact pinned revisions are in the workflow. No upstream assets, source or SDK
binaries are copied into this project. The fixture imports the upstream
controller with in-process data types and callbacks; it does not initialize a
hardware transport or open a display.

The default hardware stand-up command falls in this MuJoCo setup. Instead, the
fixture starts the model at the neutral articulated pose, with the wheels 1 mm
above a level plane, without external support or physics constraints. Policy
runs from the start; the fixed script holds zero command, drives forward, turns
while driving, then returns to zero commands. This tests controlled driving
from an upright start, not stand-up from a fallen pose.

The fixture produces 12 seconds at 500 Hz of named joint angle and rate
(via the ordered joint list in the manifest), site gyro and accelerometer in
`sensors.jsonl`. `truth.jsonl` contains pose for evaluation only, and is never
fed to a future odometry estimator. The balance policy itself uses the model's
IMU-site quaternion as expected by the vendor controller; no quaternion is
exported as a physical estimator sensor. There is no camera or external
correction in this experiment. The 12-route matrix, odometry A/B and dynamic
wheel/leg kinematics are **not** accepted by this smoke test.

To reproduce, use the GitHub workflow's five pinned Python packages and
upstream checkouts and run:

```bash
env -u DISPLAY -u WAYLAND_DISPLAY python -B robots/tron1/headless.py upstream/tron1-model upstream/tron1-policy capture
python -B robots/tron1/test_headless.py capture
```
