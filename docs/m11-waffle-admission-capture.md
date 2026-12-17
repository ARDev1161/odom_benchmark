# Waffle low-contrast replay evidence
Independent seed 73, paired Gazebo office/lower_loop stock and low-contrast floor.
Keep original source SDF, wheel velocities, yaw rate, camera pair verdicts and simulation clock.
Truth is a separate evaluator-only file; no artificial lateral speed and no manufactured camera updates.
Allow zero camera admissions in the weak arm, but require the actual pair ledger and all other streams.
Measure availability, validity and recovery of the pinned fusion separately from camera cadence.
Acquisition-only tape has no transport timestamps: do not imply measured transport latency.
Use exact stock and weak artifacts from the same workflow invocation, verify SHA256SUMS plus capture provenance,
and preserve scenario differences rather than treating paired trajectories as one tape.
