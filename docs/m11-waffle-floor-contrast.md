# Waffle Pi optical flow: low-contrast floor holdout

Predeclared scene: Gazebo office/lower_loop, seed 71, fixed asset revision in CI.
Run the same camera, controller, geometry and commands twice. The weak arm
changes only the visual texture PNG, using round(128 + 0.15 × (value − 128)).
The SDF, floor collision, dimensions, reflectance parameters and producer
settings are unchanged. Do not infer identical physical trajectories from
the same seed: report measured motion separately for each run.

Require successful routes, ≥5 m truth-derived motion, ≥500 disjoint native
image pairs per arm, matching SDF after workspace-path normalization and
matching source PNG hashes. Reject the contrast manipulation as unverified
unless the median per-frame grayscale standard deviation decreases on the
actual acquired images (fixed selection: frame 0 and every 16th frame).
Report acceptance/reasons and edge-inclusive longest pause in accepted
outputs. Velocity errors use each capture's isolated truth, only on accepted
observations; errors are not an accuracy comparison on shared timestamps.
Fewer than ten matched velocity observations means unobservable error, not a
pass or zero error. This is stock flow behavior, not a proposed filter or
deployment change. Raw sensor MCAP files are recorded and hashed in CI;
the audit artifact retains flow diagnostics, truth, provenance and hashes,
not the full raw camera recording.
