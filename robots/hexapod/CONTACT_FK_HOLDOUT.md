# Hexapod frozen contact-FK: independently simulated reverse and clockwise arc

This draft repeats neither the archived capture nor its command schedule. It launches a new
Gazebo instance with the same pinned model, gait, and nominal floor, stands for 3 s, reverses
for 5 s, moves along a clockwise arc for 5 s, and stops for 2 s. Truth must show at least
0.10 m in the reverse direction, at least 0.10 m of arc translation, and at least 0.15 rad of
clockwise turn. Multiple contact events must be captured on every leg during reverse.
Commands are restricted to the existing simulator-local domain and transport guards.

The #115 velocity producer is byte-for-byte unchanged. Separate output files are used for
predictions and scoring. The scorer retains the existing exact stamp and centered-truth
derivative policy, records availability and XY RMSE/p95 per phase, and compares zero on
those identical valid ticks. At least 20 common ticks are required per moving segment;
the workflow does not require favorable RMSE to publish a result. The archive contains
raw streams and the selected route/bounds/end poses for independent review.

This checks transfer to a different maneuver, not a different friction coefficient or
terrain. Positive collision is not a slip measurement. No claim about yaw estimation,
integrated odometry, slip robustness, covariance, or physical deployment is implied.
There is no production, fusion, default, Nav2, TF, or physical-robot change.
