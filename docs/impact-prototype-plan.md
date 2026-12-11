# Offline IMU impact prototype
1. Contract: base_link specific force and a separately known gravity
   vector in the same axes; timestamped forward wheel speed in m/s.
2. Detect transient acceleration; integrate the event in its starting
   body axes (bench inputs use a common, fixed orientation over the
   short interval). Suppress classification across gaps or clipping.
3. Compare inertial-only labels with wheel-aware labels on identical
   scripted inputs. Wheels provide corroboration, not a movement
   prerequisite. Include a stationary horizontal push and unknown
   orientation; keep ambiguous mixed-axis events unresolved.
4. Measure event recall and false impact calls, detection delay and
   signed direction error against fixture labels. No robot/ROS topic,
   drive command, automatic stop, or production defaults in this stage.
