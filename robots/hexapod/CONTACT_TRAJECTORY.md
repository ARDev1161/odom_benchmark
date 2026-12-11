# Hexapod contact-FK local trajectory diagnostic

Same reverse and clockwise arc windows on the two exact [#122 Gazebo
captures](https://github.com/ARDev1161/odom_benchmark/actions/runs/48675600818),
commit `0dee0034c6dede446d806b3fc8a9286397fbf4f6`. The two realized motions are
not identical, so differences between surfaces are not isolated effects of
friction. No slip labels enter either estimator. This is an offline planar
integration diagnostic, not a libodom pose/fusion or hardware acceptance test.

## Comparison declared before scoring

- Use the half-open capture phase bounds on the 20 ms grid; only exact matching
  timestamps, no interpolation of missing samples or cross-phase history.
  Compare zero planar translation versus the unchanged contact-positive FK
  estimate. Both use the same recorded causal base-link gyro Z at the same
  stamps. This tests the value of measured FK **against a no-translation
  baseline**, not against any existing fused odometry.
- Integrate gyro and rotated XY velocity by the trapezoidal rule on adjacent
  samples. For paired comparison both estimates initialize to (0, 0, 0) at
  the beginning of each contiguous segment defined by FK/gyro availability;
  a gap discards translation across it, never extrapolates or holds velocity.
  Availability of the zero arm is conditioned on the archived gyro output
  validity (the original replay reads gyro after the joint gate). No bias fit,
  yaw orientation channel or absolute pose is used. This assumes planar motion.
- The evaluator separately re-expresses the reference in the initial truth
  pose's SE(2) gauge; no trajectory-wide alignment and no truth inside the
  integrator or producer. A segment without complete exact truth is not scored.
  Paired XY ATE is RMSE over all post-anchor endpoints on the same stamps;
  end error is Euclidean displacement error over one uninterrupted segment.
  Anchors count toward neither error nor coverage. Coverage counts supported
  adjacent intervals divided by all possible in-phase intervals.
- ZIP SHA-256s, run and artifact IDs are fixed in the script. Recompute the
  frozen producer from model, joint, IMU and native bridged contacts with
  separate truth access; require identical metadata, gyro, availability, and
  velocity agreement within 1e-12 m/s, then score the digest-pinned original
  CI predictions. Both captures reproduced all 757 / 758 rows respectively;
  maximum numeric difference was 1.11e-16 m/s on the local NumPy build.

| Surface / motion | Paired intervals | Zero → FK XY ATE | Zero → FK end error | Shared absolute end yaw error |
|---|---:|---:|---:|---:|
| Nominal reverse | 249/249 | 22.74 → 0.59 cm | 40.60 → 1.08 cm | 0.009° |
| Nominal clockwise arc | 249/249 | 12.77 → 0.59 cm | 21.85 → 0.95 cm | 4.33° |
| Low-μ reverse | 249/249 | 23.38 → 0.46 cm | 42.23 → 0.17 cm | 0.018° |
| Low-μ clockwise arc | 249/249 | 12.39 → 1.19 cm | 22.00 → 1.07 cm | 1.45° |

Each phase has one uninterrupted 4.98 s paired segment. The same motion windows
had 249/249 available intervals in each arm: no evidence of improved
availability. The synthetic unit tests check split-on-gap behavior; the two
actual captures do not exercise it. The two turning errors show why better XY
does not imply better yaw. This does not establish global route drift, longer
distance robustness, generalization to other gaits/surfaces, or physically
measured contact-FK on hardware. Nothing changes production behavior.

After downloading both ZIPs as-is (not unpacked), reproduce from repository root:

```sh
python3 -m unittest discover -s robots/hexapod -p 'test_*.py'
python3 robots/hexapod/contact_trajectory.py nominal.zip low_mu.zip > contact-trajectory.json
```
