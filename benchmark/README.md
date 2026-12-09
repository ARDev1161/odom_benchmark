# M11 benchmark staging
This directory is portable to the proposed public ARDev1161/odom_benchmark repository. Do not merge the experiment branch into odom_ros2 dev. Owner approved benchmark development, but repository creation is not available to the connector.

- manifest.json: four robots, four worlds, prospective physical source mappings; no spawn or sensor producer availability certified. Planned producers are excluded from masks until implemented.
- matrix.py: deterministic recording/evaluation IDs, all/leave-one-out/single/cumulative/empty masks or exhaustive physical-source powerset; removing a shared physical parent removes its derived sources. Source/backend compatibility checks still needed at execution.
- evaluator.py: first evaluator for fixed-frame pose error and ground-truth-grid validity/missing coverage, SE(2)/SE(3), bounded truth interpolation. No ground truth fed into estimator. RPE, timing, NIS/NEES, trust and paired statistics still to implement.
- probe.sdf, headless_probe.sh, probe.py: actual Gazebo/ROS sensor feasibility; not yet passed. First run failed apt HTTP mirror connection before Gazebo. Retry HTTPS with strict apt errors.
- tests: python3 -m unittest discover -s experiments/m11 -p 'test_*.py' -v
- plan: python3 benchmark/matrix.py --seeds 5 --mode exhaustive --output plan.json

This is a staging implementation, not full M11 simulation acceptance. Model assets, world definitions, recorder and actual estimator integration still required. No scheduled task or deployment.

### Offline heading substitution for paired planar replay

Use this evaluator after a capture to check whether translation changes remain
when the same ground-truth heading rotates each estimator's measured axle
velocity into the world frame:

```bash
python3 benchmark/shared_heading_replay.py --truth gt.axle.jsonl \
  --estimate stock=stock.axle.jsonl --estimate gyro=gyro.axle.jsonl \
  --estimate flow=flow.axle.jsonl --max-gap-ns 100000000
```

Truth uses the usual evaluator JSONL (`stamp_ns`, `xyz`, `quat_xyzw`).
Each estimate JSONL contains `stamp_ns`, boolean `valid`, `vx`, `vy` (m/s in
the same leading-axle body frame), and `yaw_rad` (absolute in the truth's
heading convention; apply a fixed initial registration before export). Invalid
rows need only timestamp and validity. Use common source timestamps; do not
round estimates into matches, interpolate across outages, or hold last speed.
If needed, sample truth onto an export grid using bounded truth-only
interpolation. Convert twists and truth poses to the same axle origin
upstream; `base_link` and the leading axle are not interchangeable.

Only consecutive truth-grid intervals with valid exact endpoints for every
mode and no intervening invalid tick contribute; `--max-gap-ns` bounds the
interval length. A hole starts a new segment for every mode. The two RMSE
scores integrate the same body velocities by trapezoidal rule, using each
mode's heading and shared truth heading respectively, and score interval
endpoints against truth displacements relative to each segment start. These
are not original trajectory ATE and not additive error terms.
`distance_error_m` compares integrated speed magnitude to truth chord length;
`forward_error_m` compares signed forward displacement to the truth chord
projected along its midpoint heading. The chord approximations require a
dense grid on curves. Use `support_fraction` (time) and per-mode
`max_valid_gap_ns` (between valid publications inside the truth span) before
interpreting RMSE. This evaluator does not feed truth into any estimator.
Its regression fixtures are synthetic, not BeerBot measurements.
