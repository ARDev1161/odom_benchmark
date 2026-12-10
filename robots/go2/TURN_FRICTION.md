# Go2 turn and floor-friction challenge

This hosted-only simulation uses the pinned Go2/CHAMP stack and native feet from
the preceding straight-run audit. Both jobs use the same two commanded curves,
+0.20 then -0.20 rad/s at 0.15 m/s. The only world change in low_mu is the
ground-plane collision's SDF ODE mu/mu2 values (0.05 instead of the existing
engine defaults). This is a friction challenge, not evidence of measured slip;
neither contact presence nor drift proves tangential contact-point motion.

The unchanged FK producer gets joints, gyro and native contacts only. The scorer
checks signed reference yaw changes independently of commanded yaw and compares
each FK variant against zero on exactly matched valid ticks. Both valid coverage
and common-tick planar RMSE/p95 are reported by phase, including empty support.
Nominal requires at least 0.12 rad in each commanded direction and at least 20
common FK ticks in each turn. Low_mu reports unsuccessful or non-upright trials
rather than declaring them odometry validation. Raw logs and rows are retained
even on failure. No ground truth enters the producer; no deployment changes.

Before any slip claim, record Gazebo foot-link poses/twists and actual floor
contact point/normal in an evaluator-only stream. Gate on consecutive same-foot
floor support and compute tangent-plane speed of the foot's material point
at contact (not sphere-center translation or contact-point migration). Report
speed distributions and coverage separately on paired nominal/low_mu runs.
