# Paired raw-IMU replay of the Hexapod Gazebo pilot

The workflow verifies a successful capture run, exact capture commit, artifact ID,
and ZIP SHA-256 before running both core pins on the same raw observations.
It compares inertial-only propagation, no-input invalidity and an IMU outage.
No GNSS fixes, commanded contacts, wheel model, or model-labeled foot support
are inputs. This is a single simulation recording, not acceptance of fused
leg/contact, RGB-D, or production odometry.

The upstream gait maps ROS forward to model -Y, and the model orientation is
preserved for both estimates and separately evaluated truth. The estimator uses
a declared zero XY/yaw launch prior and initializes tilt from raw stationary
accelerometer samples after 1.5 s of settling. The shared inertial replay has a
nominal initial height of 0.24 m, so the evaluator reference uses only the known
model standing height 0.143 m as a constant origin offset. No fitted alignment
or truth is used to create or tune estimator events.
