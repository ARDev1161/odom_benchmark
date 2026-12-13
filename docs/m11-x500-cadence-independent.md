# X500 fixed cadence: independent holdout protocol

The estimator is unchanged from ca96e22f97d22acffc9a729149507a6b058f35ad.
This branch captures a new Gazebo Harmonic scene (seed 41), using the same
pinned native OAK-D Lite model and kinematically commanded simulated X500.
The motion is not a PX4 or a hardware flight. Do not use the evaluator
pose stream for acquisition pairing, gating, cadence or registration.

Freeze AVX2 registration, 200 ms vs 400 ms causal minimum keyframe spacing,
and the same timed process on the exact paired capture. Validate motion
and actual sensor timestamps. Evaluate continuous data and an additional
deliberate 350 ms acquisition mask starting +750 ms into each of the first
two phase windows, relative to the recorded post-command timestamps; no
claim that a simulated camera physically failed. Break the shared sensor
timeline at any native or masked acquisition gap >100 ms before
subsampling, and start a new anchor in each segment. Retain rejected
attempts and empty or unmatched windows in coverage. A mask is not an
estimator retune. Reuse unchanged registration; no extrapolation/bridging
over a gap, no best-segment cherry-pick.

Compare availability and exact common timestamp + segment-anchor XY/yaw
errors against evaluator-only truth, also reporting per-arm coverage,
capture and response clocks, maximum output gap and first post-gap
estimate, and offline FIFO deadlines and CPU at the arm’s own cadence.
Report both timing runs with reversed arm order; distinguish measured
registration time from modeled queue response. Do not promote a default
on the basis of a single simulated tape or without coverage accounting.
