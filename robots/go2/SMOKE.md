# Unitree Go2 capture gate

This is a simulation bring-up, not odometry acceptance. The GitHub job fetches the pinned Quad-Kinematics upstream repository (MIT top level; the two Go2 package manifests contain incomplete license declarations) and builds it in a transient hosted job. Do not redistribute upstream assets, source/binaries or expanded URDF from this workflow. CHAMP keeps its BSD notice in checkout. The only uploaded artifacts are generated numeric samples, diagnostics and text logs.

The probe uses a headless Harmonic world, raw IMU, measured 12-joint feedback from the ros2_control broadcaster, and a separately named 3D simulator reference. It deliberately excludes render sensors and network-fetched walking actors at this gate. It commands a 7 s simulated walk after 2 s stationary. A stale/missing stream, no movement, or fall fails the run. The simulator reference goes solely to evaluation. No planar wheeled pseudo-constraints or fixed GH permissions beyond repository read are needed.

A successful run must yield `summary.json`, `imu.jsonl`, `joints.jsonl`, and `truth.jsonl` on the same sim clock. It permits further work on a validated physical contact/kinematic source and nominal M11 routes; it does not itself claim replay, sensor-fusion quality, or real hardware validation.
