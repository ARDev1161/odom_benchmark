# Ridgeback: single-cylinder mecanum contact diagnostic

Stacked on #116. That PR's detector tests injected lateral measurement offsets and independent LiDAR gaps; it is unchanged here. This opt-in, evaluator-only native test records contacts from the official R100 simulation and the four wheel links' same-step world pose/twist; it writes a file, not a ROS or transport topic. No model evidence is fed to wheel odometry, RF2O, the frozen disagreement detector or fusion. No core, estimator defaults, Nav2, TF, or hardware changes.

## Why not reuse a foot's tangent speed?

The installed R100 description declares one cylindrical collision for each mecanum wheel, not independently moving rollers; signed diagonal friction axes are expressed in the chassis frame, with `mu=1, mu2=0` and the Gazebo WheelSlip system in the description. The audit saves expanded URDF, its native SDF conversion, collision names, and converted ODE friction XML. It checks the declared signs and native cylinder geometry, not how the Gazebo physics backend implements the coefficient or fdir1. Actual roller contact is unobservable on this model.

For a stationary flat floor, compute `v + ω × (p - o)` for a material point on the simulated wheel collision. Transform the declared driven diagonal by the same-step base rotation, project it into the contact tangent plane, and resolve speed on that axis and its orthogonal tangent separately. In ideal strafe at 0.15 m/s, our signed analytic null gives zero driven-axis speed but about 0.212 m/s free-axis speed. Full tangent speed would falsely label that ideal strafe. Tests include both signs, all four wheels, a reversed handedness and a rotated body.

## Experiment

Official short direct-control Ridgeback path, warehouse seed 7, negative lateral command as an independent run relative to prior calibration paths. Separate jobs for nominal floor and a disposable floor with declared `mu=mu2=0.05`; no change to wheel/drive/ROS configuration. Same nominal commanded maneuver and seed; compare realized motion before interpreting floor differences. Changed floor parameters are not by themselves proof of reduced effective traction. A rigid cylinder diagnostic is not real-wheel slip or fault attribution. A nonzero drive-axis residual does not validate an online detector.

Starting from first motion command, score one max-absolute speed per wheel and persistent observed contact tick, separately for both axis projections. Missing contact, missing wheel state and invalid floor manifold points stay unavailable. The 0.05 m/s threshold is descriptive and frozen before capture. The gate requires at least 100 persistent valid wheel/floor samples per wheel, and the original recorder still checks actual moving sensor capture. Use the run artifacts to audit package versions and inspect partial results on gate failure; lack of samples is not zero slip.
