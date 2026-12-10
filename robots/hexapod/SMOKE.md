# Hexapod headless capture pilot

This is bring-up, not odometry A/B acceptance. CI checks out the exact upstream
MIT repository without vendoring its assets. The asset attribution and package
license metadata gaps identified in the platform plan remain relevant for reuse
or redistribution.

In a dedicated simulation DDS domain and Gazebo partition, observe stamped
joint position and IMU samples, command standing/walking/turning, and verify
measured displacement and heading from the independent simulator pose stream.
The pinned gait converts ROS Twist +linear.x to model -Y. The verifier projects
onto the initial model -Y axis rotated into world; it does not assume +X forward.
The estimator never reads simulator truth, and this pilot runs no estimator.
The raw IMU and joint position messages and reference pose are stored separately.
Minimum thresholds are coarse bring-up checks, not odometry targets. The
capability inventory records which topics were discovered; it does not accept
or require RGB-D/contact captures yet. Command-derived /foot_contacts is not a
measurement; /contact/leg_* is a separate bridge for modeled contact sensors.

After the hosted pilot passes, record and validate a raw sensor replay before
scoring exact baseline/candidate libodom on identical data. No differential
prior and no ground truth in the input events.
