# Hexapod contact FK into the real planar core

This benchmark uses the unmodified libodom stage 1–3 pin
`db342075f18622782e7d81c15d06bf6eef229229`, its mherb EKF/UKF, and the
current `clearpath_replay` path. The benchmark registers `contact_fk_xy` as a
named instance of the existing instantaneous two-axis velocity model (shared
with `flow_xy`); the source is not a wheel encoder or an optical-flow sensor.

The inputs are exactly the two #122 ZIPs used by #144. Before replay the script
requires matching ZIP digests and reproduces the unchanged #122 foot-FK
producer from separately extracted URDF, joints, native contacts and IMU.
Uses only causal base-link XY contact-FK estimates and native base-link gyro Z
at acquisition timestamps. FK translation assumes the observed foot support
point is stationary, and uses measured gyro for its rigid-body correction.
We do not pass the FK's Z velocity, inject an independent FK angular rate,
or make up a lateral zero. Gyro and FK noise can be correlated; the fixed
same diagonal pilot covariances used by the replay are not an uncertainty
calibration or a claim of sensor independence. No gating or tuning against GT.

Same input file and clock per phase and backend. The core starts from its own
unmeasured initial local prior independently for each phase in both arms.
The genuine **gyro-only planar core** control has yaw-rate input only: report
its valid ticks and do not score a nonexistent full XY pose. This is not the
earlier #89 full raw-IMU (accelerometer + gyro, inertial replay) A/B. The two
use different estimator layouts and captures, and there is no accelerometer
bridge enabled in this experiment. The **zero displacement** reference arm
is merely a stationary translation model, not measured inertial odometry.

Scoring is external, with no truth in the runner. Clock and GT use exact 20 ms
stamps; every contiguous valid span uses an independent evaluator-only start
gauge. Score contact-core and the zero model on the same post-anchor
intervals, and report valid ticks, longest invalid gap, and sticky core gap
ticks separately. Segment-local scoring is not evidence of continuity through
outages. Ground truth references base_footprint as in #144; the planar
comparison does not interpret tilt, height or nonplanar lever-arm effects.

Simulation metadata only: no changes to libodom, defaults, ROS, TF, Nav2,
physical tests or deployment. This is a draft, not a merge candidate.
