# Ridgeback opposite-direction office holdout

This is a fresh paired Gazebo capture, not reprocessing the warehouse evidence
from #140 or #157. Predeclared: flat office map, seed 73, positive strafe,
32 s stationary prelude followed by the same 10 s motion/scoring window.
The two arms differ only in floor friction (1.0 versus 0.05 in the fixture).
Recording explicitly must confirm positive displacement of at least 0.25 m
and retain the static LiDAR mounts. This is simulated R100 mecanum
single-cylinder contact, not physical validation.

The driver, two physical LaserScan streams, RF2O replay, wheel adaptation,
evaluator-only native contact labels, frozen 0.02 m/s / three same-sign votes,
age limits and scoring functions are unchanged. Contact data and simulator
poses do not feed the detector. Report each stream separately, including
unavailable support and nominal false alarms. An unavailable or unexcited
capture is not evidence of a successful detector.

Run the `M11 Ridgeback office opposite-direction holdout` workflow on
`test/m11-ridgeback-office-contact`. Verify the run's exact head and SHA-256
of both ZIP files before reading `frozen-contact.json`,
`recording/recording.json`, `recording/material-score.json`, and
`scan-sources.json`. No default, ROS interface, hardware or flight changes.
