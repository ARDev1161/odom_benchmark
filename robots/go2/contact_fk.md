# Go2 native-contact FK spike (simulation only)

This replays archived Go2 contact capture artifact 16391019228 from run
48518412184, commit `e699c2357f12ee9cb508bf91973faa35b9826659`.
The workflow checks the original ZIP SHA-256 before extracting; artifact expiry
requires retaining the original bytes or a reproducible new capture. The input
geometry comes from the capture's pinned upstream
`3f25da71c59a37c96ab7631855962f76d02eff9c`. The same source leg macro, constants,
attachments and IMU mount are expanded with Xacro. The capture converted the
model to SDF and instrumented the already-existing foot collision spheres
(0.02 m radius, fixed to the calves after SDF joint lumping).
`base_link`, trunk and IMU are coincident/axis-aligned in the pin. The
capture used measured joint positions from the controller-state broadcaster,
not CHAMP targets, and recorded no joint rates.

At each measured joint stamp, each foot's candidate is
`v_base = -(backward_difference(r) + omega_base × r)`, where `r` is its
FK collision-sphere center in the base frame. Only past/current inputs are
allowed (joint gap ≤8 ms and gyro age ≤12 ms); no interpolation. The latest
per-foot contact record must be positive, and its age must be 0 ns (exact) or
≤4 ms (fresh). Missing, stale, or nonpositive is unknown, not swing.
Compare the component-wise median for exact (≥1 foot), fresh (≥1), and
fresh-two (≥2). Per-foot ages and hypotheses are emitted; no pose integration
or tuning is done. Timestamp causality is not a middleware-arrival guarantee.
Contact is tested at the derivative endpoint only: touchdown can mix swing
velocity into the backward difference. Exact age is not sustained support.

Only the simulator's binary positive foot/floor predicate gates the hypotheses.
This predicate is privileged simulation evidence, not a real-device sensor
claim. Native Gazebo world contact points would inject world geometry tied to
the robot state; solver wrenches may expose simulator-only dynamics and their
count is not validated load. Neither points, wrenches, truth pose/orientation,
nor command values enter the producer. Separate scoring rotates a 40 ms
centered truth position slope into the recorded base orientation, joins exact
joint/reference stamps, and compares against a zero-velocity sanity baseline
on the same samples. The slope smooths fast dynamics. No controller,
production defaults, transforms, estimator or real motion were changed.

In the single straight walking window, 326/350 truth ticks had exact-contact
or fresh estimates, and 303/350 had ≥2 fresh supports. On the 303 common
ticks, planar RMSE was 0.198 m/s for zero, 0.132 for exact, and 0.133 for
fresh/fresh-two. Exact matched or beat the others on this replay; there was
no coverage benefit to aging positive contacts by 4 ms for ≥1 support. Planar
p95 stayed roughly 0.28 m/s, on par with zero. This establishes a measurable
but noisy signal, not a usable odometry source: the stationary *sphere
center* approximation ignores foot rolling, deformation and sliding, and
positive contact does not establish no slip. Future comparison should include
a turn and a low-friction run, plus separately scored slip/rolling and a
realizable contact input before any filter hookup.

Reproduce after obtaining the digest-pinned archive and pinned upstream checkout:

```sh
python -m pip install numpy==2.3.5 xacro==2.1.1 PyYAML==6.0.3
python -m unittest discover -s robots/go2 -p 'test_*contact*.py' -v
unzip capture.zip -d recording
python robots/go2/contact_fk.py upstream/go2/unitree_go2_description/urdf \
  recording/joints.jsonl recording/imu.jsonl recording/physical_contact.jsonl predictions.jsonl
python robots/go2/score_contact_fk.py predictions.jsonl recording/truth.jsonl recording/summary.json metrics.json
```
