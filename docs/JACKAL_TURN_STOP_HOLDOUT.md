# Jackal seed 93 stop versus rotation holdout
Run the official model on the same flat / six-degree downhill fixtures at a new
seed; no localization feedback or Nav2. The new test-only motion profile adds
a stationary-position fast turn (+0.16 rad/s), a separate slow counter-turn
(−0.014 rad/s), a sustained stop, and the existing straight restart two seconds
later. Truth accepts the physical fixture but is not given to any stop gate.
No slow-turn claim if the robot does not actually turn. Capture raw data and
50 ms scan admission, with the previously pinned RF2O source. Subsequent
offline comparison: continuous 400 ms qualification with original wheel,
gyro, force and independent lidar bounds versus requiring lateral and yaw
also near zero; report loss of healthy stop availability and any misclassified
turns separately, and distinguish capture stamps from delivery times. No
retuning from either holdout tape, controller/product/default changes, or
qualification on real hardware. Before replay, require raw finite paired
channels with their exact frames, count/angle/dead-reckoning status and
verified archive lineage. If planar scan matching is not valid on the grade,
fail closed rather than treating zero/failure as stationary.
