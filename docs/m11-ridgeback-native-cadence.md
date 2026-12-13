# Ridgeback: actual RF2O on native, disjoint scan pairs

The previous office capture (seed 73, positive strafe, normal and low-µ)
is independent of the warehouse tape used to study cadence limits.
Replays use both recorded physical scan topics and capture-bound lever
arms. Archives are read-only and SHA-256 pinned; no new robot capture.

Arms: original 100 ms minimum decimation and disjoint pairs; then native
scan stamps and disjoint pairs starting at frame index 0 or 1. Pick neither
phase after seeing labels. Native rejects unsupported gaps over 50 ms,
stock bounds stay 50–200 ms. Both use pinned RF2O
`997c5ea54d1db0e815a84177fba25f05e8502319` pair-local mode. Stock sparse
CSV must match the archived observed producer, not just a pose oracle.
Repeat each arm three times with exact match, except process times.
Solver and production defaults are unchanged.

The causal residual consumes the first recorded clock tick at or after
each pair end. Failed native pairs break the streak. Threshold is the
existing 0.02 m/s and three same-sign consecutive usable exceedances.
Do not confuse attempted measurements, available clock ticks, alarms
emitted *inside* an episode, or alarms with an overlapping support
emitted later. Evaluate both scanners and both phases separately. Contact
and pose enter scoring only; the latter measures lateral pair velocity
error on the corresponding support (not integrated pose accuracy).
CPU and elapsed times include parsing and output on x86 hosted CI and do
not establish target deadline or realtime applicability. No ROS default,
robot/Nav2/TF or fusion change.
