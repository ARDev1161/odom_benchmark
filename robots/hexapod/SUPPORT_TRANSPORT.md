# Clockwise-arc support transport benchmark

This separate Gazebo acquisition keeps the pinned model, existing route and
contact FK estimator. It places the same 100 ms upward pulse two seconds into
the clockwise moving arc instead of reverse; the paired control schedules
the same window without force. At 100 Hz simulation time, the instrumented
Gazebo plugin sends one small six-foot frame to a separate receiver on Linux
UDP loopback, with a fresh ephemeral port. State is positive floor contact,
explicit no reported floor contact, or unknown. No transport path is added to
the estimator; empty or missing messages are not contact values. The receiver
records monotonic arrival and compares exact per-foot states to native ticks.
Delay includes receiver scheduling and is **not** ROS/DDS, wireless/robot
latency or actual filter publish timing. Comparison with the first later FK
sample is relative to local acquisition at that simulation stamp only.

The paired job checks native clearance and translation, exact artifact hashes,
unchanged FK repeat, source concordance, receipt latency, missing datagrams
between first and last observed, and all-six-loss evidence. Neither reference
pose nor pulse schedule enters the UDP message. No control API, live robot,
Nav2, TF, sensor default or product estimate is modified.
