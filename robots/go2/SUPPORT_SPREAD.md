# Go2 support-foot spread replay

This is an offline diagnostic on two recorded simulation captures. It does
not change support, EKF/UKF, ROS publishing, control, defaults, or estimated
trajectories.

## Run

Download the successful nominal retry (artifact **16436626293**, not
16436865883) and low-friction capture (**16432674826**) from
[run 48608159636](https://github.com/ARDev1161/odom_benchmark/actions/runs/48608159636)
on #117 (`aa62b1f32d22127499192c2cc91143a2ec493cb9`). For authenticated
GitHub CLI access:

```sh
gh api repos/ARDev1161/odom_benchmark/actions/artifacts/16436626293/zip > nominal.zip
gh api repos/ARDev1161/odom_benchmark/actions/artifacts/16432674826/zip > low_mu.zip
python3 robots/go2/support_spread.py nominal.zip low_mu.zip
```

The replay rejects any other ZIP SHA-256. By default it uses the frozen
per-foot FK outputs stored in CI. To regenerate them independently, pass
`--urdf PATH/unitree_go2_description/urdf` from
`Quad-Kinematics/unitree-go2-ros2-gazebo` at
`3f25da71c59a37c96ab7631855962f76d02eff9c` (requires NumPy and xacro).
This uses the unchanged `contact_fk.estimate` path. Both modes produce the
same counters.

## Rules frozen before reading Go2 results

* On each joint timestamp (integer simulator ns), use the existing causal
  joint/gyro/positive-contact `fresh_two` hypotheses. With fewer than two
  feet there is no score. Flag a maximum pairwise body-frame XY
  Euclidean velocity difference strictly above **0.05 m/s**, carried over
  from the previous Hexapod spread diagnostic (#124), not fit on either
  Go2 capture. No phase, surface, future sample, or simulator label
  enters the diagnostic.
* Evaluator only: every admitted foot must have a valid floor contact at
  the exact prediction stamp and at the immediately preceding physics
  step. A tick is labeled slip if **any** admitted foot's maximum
  tangential material-point speed exceeds **0.05 m/s**. Missing labels
  are excluded from confusion counts but included in availability
  and hypothetical-retention counts. This is a descriptive reference
  threshold, not an independently calibrated ground-truth cutoff.
* The two commanded turn windows are `[3.5, 6.0)` and `[6.0, 8.5)` s
  after recorded scenario start. The replay also reports the other
  phases separately. The alarm does not receive window boundaries.

| Capture | True flags / labeled slip | Misses | False flags / labeled nonslip | Unknown labels | Baseline → hypothetical retained / joint ticks |
|---|---:|---:|---:|---:|---:|
| Nominal | 447/454 | 7 | 103/636 | 74 | 1164 → 541 / 1251 |
| Low friction | 997/1020 | 23 | 11/64 | 66 | 1150 → 77 / 1250 |

The flags are informative on these captures but vetoing them would discard
nearly all low-friction output and over half of nominal baseline output.
Keep this advisory; disagreement cannot by itself identify the bad foot
or guarantee detection of coherent common-mode slipping. Foot-center FK
and a rolling foot's material point are distinct observables. Both captures
are evaluation-only for this threshold; the low-friction capture failed to
reverse yaw in the right-commanded segment, so this is not a matched
friction comparison. No speed-error, trajectory, fusion or hardware
improvement is claimed.
