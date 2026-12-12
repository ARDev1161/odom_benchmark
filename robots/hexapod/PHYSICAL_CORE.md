# Physical support-loss pair through the planar core

This is a replay of #150's **physical Gazebo force/no-force pair**, not #149's
software mask. The verified ZIPs are Actions artifacts 16589203531 (control)
and 16590870015 (pulse), run 48914785320, commit
`70e328065ce9832467e47975aa64934cb65be3db`. Each sensor-only FK stream
reproduces 757 archived rows. From standing-phase start, the unchanged C++
benchmark admits native base-link gyro Z and available causal contact-FK XY
into libodom `db342075f18622782e7d81c15d06bf6eef229229` EKF and UKF. No events
are suppressed. The separate physics probe and ground truth are opened only
after sensor replay; per-arm scoring re-anchors on each contiguous valid span.

Times below are relative to scheduled pulse onset, on a 20 ms core output
clock and native physics clock for support. The no-force arm stays valid for
all 46 ticks in −200…+700 ms. In the pulse arm, all six feet clear the floor
from +23 to +346 ms, with 0/16 FK rows (control 16/16). Both filters are valid
33/46 ticks: last FK +20 ms, first invalid +100 ms, last invalid +340 ms
(13 ticks / 260 ms). Physical recontact occurs at +350 ms. FK and core
validity resume together at +360 ms. No pose is serialized on invalid ticks.

At +340 ms the estimate stamp is current and yaw rate remains observed,
but longitudinal/lateral speed are not observed and `trajectory_gap=false`.
Both filters still expose model covariance. EKF examples: position X/Y
variance 0.0000477 m² at +20 ms → 0.001198 m² at +340 ms → 0.000467 m² at
+360 ms; velocity X/Y 0.001404 → 0.030204 → 0.002319 (m/s)². These are
uncalibrated model variances, not error bounds. Neither timestamps,
covariance presence nor the trajectory-gap flag replace local validity.

Run from repo root with an explicitly pinned `clearpath_replay`:
```bash
mkdir -p results
python3 robots/hexapod/physical_core.py build-replay/clearpath_replay \
  control.zip pulse.zip results > results/physical-core.json
```

This single paired standing simulation is a coverage and recovery diagnostic.
Error scoring excludes the invalid interval; recovery of valid output is not
proof that displacement across the gap was reconstructed. No hardware,
ROS defaults, Nav2, TF behavior, or production core changed.
