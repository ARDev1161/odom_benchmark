# X500 stride 8: independent rendered holdout

This benchmark stacks on 82ad07850f41b485315bdba3282028c877a5e4eb (#154).
No previous archive is reused. The workflow reuses the pinned Gazebo X500 /
OAK-D Lite model, ROS Jazzy depth bridge, and continuous kinematic method.
Seed 19, angled wall returns and staggered near/far geometry replace the
previous scene. Three consecutive nonzero velocity phases vary speed and
reverse the yaw direction, without teleporting or pausing Gazebo. The
evaluation checks that the measured model motion shows those regimes.

Recorded Gazebo depth acquisition stamps, with CameraInfo on the exact same
stamp, are the only frame-selection clock. The registration uses a fixed
minimum spacing of 200 ms and the same attempted adjacent usable pairs
for strides 4 and 8. Timings alternate arm order, after warmup, and report
process CPU and wall p95. Acceptance is not tuned to this capture. Compare
both increment RMSE and trajectory RMSE using only common accepted
timestamps in the same gauge. Pose truth is loaded after registration.

The capture workflow emits a self-contained `holdout-inputs.zip` with an
adjacent `holdout-inputs.sha256` manifest. To replay the exact CI capture
(not a rerender), get the manifest from that verified run and use:

```sh
OPENBLAS_NUM_THREADS=1 python benchmark/x500_depth_sparse_holdout.py \
  --archive holdout-inputs.zip --sha256 <recorded-hex-digest> \
  --models /path/to/pinned/models --output holdout-report.json
```

No default switch, filter or deployment changes. These are renderer-based
kinematic observations, not PX4-controlled flight or hardware performance.
