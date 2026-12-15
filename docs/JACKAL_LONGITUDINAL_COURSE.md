# Jackal longitudinal witness: independent matched simulation acquisition

The earlier warehouse tape had no pitch transition. Capture two new runs
of the official Gazebo Jackal in the asymmetrical calibration arena,
seed 81, identical controller, starting pose, and speed program. The
incline arm adds only a six-degree ramp flush with the floor at x=1.05 m.
There are stationary, accelerate, hold, brake, restart and final stop
segments. Do not count an arm unless measured pose shows the intended
pitch and speed regions. Keep raw MCAP, mounting transform, generated
world/controller/model, truth as an evaluator-only file, and manifests.
No GNSS measurements enter the witness. No odometry or controller
defaults change. This is a Gazebo-only capture, not deployment.

After acquisition, verify both raw and derived archives against run,
commit, package lineage, recorded file digests and matching acceptance
files. Use the frozen witness threshold 0.08 m/s and two consecutive
eligible samples, minimum wheel speed 0.15 m/s, maximum absolute gyro yaw
0.10 rad/s, 30 ms maximum IMU gap, 0.75 s stationary accelerometer baseline
and 1.5 s open-loop horizon from the last physical RF2O pair midpoint
with pair end before blackout. Choose anchors strictly by timestamp;
do not assume an arrival time absent from the archive. Score 0.8 s
blackouts starting at 2.4, 4.35, 5.6 and 6.7 s relative to the stamped
profile start. Compare unmodified wheels with a positive +50% step and
a 600 ms ramp to the same gain, each beginning at blackout start;
also test missing anchor and a 60 ms IMU gap. Report eligible samples
and false positives before interpreting detection rates. Do not use
truth to correct the signal; it checks exposure and scores only.
