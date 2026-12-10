# X500: stationary-window bias diagnostics

The two horizontal position diagonals passed 1e10 after 96.244 s of uninterrupted
IMU-only prediction on route 0. The diagnostic in PR #100 attributed roughly
99.79% of each diagonal to the initial gyro-bias covariance block for both
revisions; the covariance was finite and positive definite. This points to
initial uncertainty under inertial dead reckoning, not a proven defect in the
propagation or justification to raise the budget.

The existing initializer checks the 300 ms preflight window. This audit compares
the same window with up to 1 s before the exact recorder readiness stamp, using
only raw IMU and recorder metadata. It reports peak movement screens, coverage,
gyro means, and the observed spread of contiguous 100 ms block means. The nested
windows and neighboring block means are not independent calibration trials.
A quiet sample can bound neither long-term offset drift nor unknown drift at the
start of a later flight. This audit does not emit or apply a gyro-bias prior.

## Independent calibration fixture before a prior experiment

Record multiple separate powered stationary sessions with the same X500 IMU
configuration and known disarmed/held state, including restarts and long enough
holds to compare averages across multiple timescales and drift over the mission
horizon. Include the temperature/warmup conditions when available; in simulation,
record sensor noise and bias model configuration and repeat separate seeds.
Keep calibration sessions disjoint from evaluation routes. Use whole-session
blocks and cross-session differences to construct a conservative residual-bias
range rather than plugging the standard error of the short mean into the filter.
Validate the predeclared range on held-out stationary sessions before trying it
in a benchmark-only initialization branch. Compare same-input coverage, invalid
gaps, matched ATE and covariance consistency against the existing prior; the
ground-truth trajectory is only for scoring. Do not claim that longer IMU-only
propagation is a substitute for an independent position/velocity source.
