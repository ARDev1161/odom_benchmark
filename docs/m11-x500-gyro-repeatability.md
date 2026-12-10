# X500 stationary gyro repeatability

The flight preflight diagnostic found two virtually identical traces from
separate archived bags. Do not treat them as independent calibration. This
fixture starts three separate Gazebo processes using seeds 7, 19 and 43
with the pinned X500 base-link IMU configuration copied as-is except for its
topic. The sensor remains in a static body, with no autopilot, controller,
commands, truth topic, or GNSS. No full upstream model is republished.

The report checks acquisition order, gaps, rate and a stationary screen.
It fingerprints the rounded raw gyro values in eight complete seconds after
a two-second warmup, compares means in the first and held-out second halves,
and reports identical traces explicitly. Distinct hashes are necessary,
not sufficient, evidence for independent bias realizations. This is a
simulation reproducibility check; it must not be used alone to tighten a
real or flying filter's prior. No estimator, gate, or covariance is changed.
