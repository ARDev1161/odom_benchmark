# TRON1 short-window longitudinal IMU diagnostic

The pinned WF_TRON1A XML has a world-side trackcom render camera but no onboard
camera or range sensor. This experiment reuses its coincident, aligned IMU
accelerometer and gyro, measured joint kinematics, and three separate MuJoCo
captures: unchanged nominal, left-wheel unloading, and low-traction bilateral
slip. The two disturbances are inherited unchanged from WHEEL_FAULTS.md.
Simulator framequat, pose, contact, command, and perturbation identity do not
enter the monitor. Files used by the causal tools are copied into a separate
directory without scorer inputs.

Over a trailing 100 ms window, compare the integrated accelerometer-based
longitudinal velocity change (subtract tracked gravity and the body-frame
rotation term) with wheel-derived longitudinal velocity change. The gravity
tracker is the existing quasi-static initialization plus gyro propagation.
The rotation correction uses wheel kinematics, not independent absolute speed.
Report unavailable until 100 ms of contiguous usable rows; alarm at a fixed
0.12 m/s discrepancy sustained at least 20 ms. These single fixed values were
chosen before evaluation, not fit to the captures. The scorer determines
supported low-slip rows, achieved target rows, and detection latency from the
first achieved target sample. Counts are samples, not independent events.

This is a diagnostic, not a gate or fused observation. A constant inertial
velocity offset can give identical accelerometer and gyro signals; no steady
absolute speed estimate follows. Bias, tilt errors, joint motion and rotating
coordinates can all affect residuals. The bilateral case includes an imposed
transient force; success there does not establish sensitivity to slowly
developing or steady common-mode slip. No timing, control, estimator, robot,
or runtime defaults change.
