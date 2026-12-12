# Go2 D455-only independent geometry and motion holdout

The frozen estimator and gates are byte-identical to #152
(`a4a9340b22fa598fb0d9a9ac447279b812059ea7`). We do not refit on #151 or
the new run. This workflow reuses the #151 native metric-depth capture,
calibrated exact-stamp CameraInfo, Gazebo renderer, modeled mount and pinned
CHAMP robot. Four stationary visual-only boxes introduce oblique and side
surfaces without changing collisions or the nominal floor. The independent
fixed command alternates left strafe, left turn, right strafe and right turn;
there are no truth-driven command changes.

Capture eligibility is separate from estimator accuracy. On depth-stamp
interpolated simulator reference, require at least 25 cm planar path,
an upright body (height at least 13 cm; up-Z at least 0.6), signed
body-lateral path of +5/-5 cm in the two respective strafe phases, and net
heading change of +8/-8 degrees in the turn phases. A command by itself is
not evidence of an executed motion. Body lateral is consecutive ground
truth position difference expressed in the previous body frame and summed
within each phase; global sideways drift is not substituted for it.

The depth fit reads neither joints, IMU nor reference. All predictions
are created before any reference bytes are opened; approval of a pair remains
the forward/reverse #152 gate. Reference is used only to prove measured
excitation and compute error on admitted pairs. Compare y and full planar
coverage with the #151 replay (0/83 for both); x/yaw and planar errors use
their own shared subsets and the zero-motion baseline on identical pairs.
The captures differ in geometry and motion, so a comparison is not a
controlled estimate of the effect of one variable. No trajectory is integrated.
Unmodified raw companion logs are for diagnosis only, not eligible inputs
for leg FK or fusion.

Hosted CI saves the raw depth, evaluator truth, capture window, report and
SHA-256 manifest only after repeat-exact scoring. Check exact run, archive
CRC and manifest before quoting results. This is nominal-friction simulator
data, not hardware, a slip test, estimator retuning, or ROS/Nav2 deployment.
