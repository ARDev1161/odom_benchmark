# Jackal office: physical LiDAR handoff

This follow-up to #123 uses its pinned Jackal office/lower_loop seed 2 recording and the same masked inputs, replay adapter and estimators. It adds evaluation only. The runnable gate tests a handoff from adjacent valid model-only output to physical lateral support within 500 ms, no dual source labels, no reentry or missing physical/valid output for 3 seconds, no gaps in the evaluated clock window, and a transition XY increment no more than 1 mm above the same-tick unmasked opt-in reference (pilot bound, not a hardware acceptance criterion).

Exact source artifacts: office replay [run 48675256615](https://github.com/ARDev1161/odom_benchmark/actions/runs/48675256615), result artifact 16470135053 (SHA-256 `7c9fa4e8b709893054ada335983b0d37587408b24755e6313af84bcd90288efc`); recording artifact 15745095730 (SHA-256 `e172af8d63fc4a49948e98f63fae10479041c08a20db3c211c23cef644d0bd20`). Both backends: physical support returned 120/120/260 ms after the left/right/straight 2 s blackout window, then 150/150 physical, valid ticks and no model re-entry; largest absolute difference from same-tick unmasked transition step 0.151 mm. This is a continuity check, not physical slip or trajectory reset detection outside the window.

## Three seconds after physical return

The strict, bounded, and unmasked opt-in estimates are compared only on the same 150 valid estimator timestamps with bounded truth interpolation. Truth is independent Gazebo evaluation, transformed only once using the shared initial observation stamp (no trajectory fit). No added or invalid blackout ticks are part of these accuracy results. Planar position RMSE, cm:

| Backend | Segment | Strict | Bounded | Unmasked opt-in |
|---|---|---:|---:|---:|
| EKF | Left | 3.941 | 4.042 | 4.156 |
| EKF | Right | 3.274 | 2.763 | 2.871 |
| EKF | Straight | 3.173 | 3.218 | 3.170 |
| UKF | Left | 3.820 | 3.921 | 4.038 |
| UKF | Right | 3.273 | 2.762 | 2.870 |
| UKF | Straight | 3.237 | 3.276 | 3.233 |

Accuracy is mixed, not universally improved. Relative to the **unmasked estimator**, a separate measurement (not accuracy), EKF post-return 3 s XY RMSE strict/bounded is 2.39/1.54 mm left, 6.63/2.16 mm right, and 0.24/0.86 mm straight. These results do not cover longer outages, sensor slip, ROS, a physical Jackal, or BeerBot. The separate 5 s expiry check in #119 is unchanged.
