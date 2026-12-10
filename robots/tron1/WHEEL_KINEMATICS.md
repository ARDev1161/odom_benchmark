# TRON1 causal articulated wheel velocity diagnostic

Paired test from the same pinned 12 s MuJoCo sensor stream:
(1) average `0.127*dq_wheel` in body x (y assumed zero), versus (2)
two circular-tread no-slip constraints using fixed-body model FK, the
measured articulation and gyro. It uses the pinned aligned IMU pose.
For each wheel, project estimated up into its radial plane to locate the
lowest nominal tread point in the body frame. Then solve
`v_base = -omega_base × point - J_articulation(q) dq`, and average both
hypotheses. Inclined terrain, tire deformation, finite tread thickness,
contact loss, slip and unknown bias are **not** resolved.

Up initialization is a predeclared 250 ms contiguous window near gravity
(norm tolerance 0.30 m/s² and gyro norm ≤0.12 rad/s); follow with
causal gyro integration, not acceleration during driving. This window
screens for quiet, not guaranteed rest. Missing or unready data cannot
produce an articulated candidate; there is no contact confidence gate.
Both-wheel model output is logged even if the actual wheels are lifted or
slipping, to measure the limit of the hypothesis. Neither position truth
nor privileged simulator contact enters the producer. CI copies only
sensors and the fixture summary into the producer directory; the producer
reads the summary's joint-name order only.

A separate scorer uses position differences and pose orientation in the
reference, plus simulation-only contact/slip from #104. It reports same
timestamp body x/y RMSE, coverage, and RMSE on the independently scored
dual-support subset for each of startup/straight/turn/stop. No report uses
pose-truth sign to select or tune the candidate. Passing CI does not prove
suitability for a filter or for hardware. In particular, the simulated
motion uses a policy configured independently of this diagnostic; that
policy only supplies the fixture, not the candidate observations.
