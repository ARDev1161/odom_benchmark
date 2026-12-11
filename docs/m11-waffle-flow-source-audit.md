# Waffle corner retry: source-level held-out audit

The exact head of [#101](https://github.com/ARDev1161/odom_benchmark/pull/101), `118b2846ecf12ffae82e034798a8f7e1e59d302a`, used two new captures ([CI 48481607818](https://github.com/ARDev1161/odom_benchmark/actions/runs/48481607818)). An older warehouse capture ([CI 48466408800](https://github.com/ARDev1161/odom_benchmark/actions/runs/48466408800), `c4606f6`) is a distinct contrast, not the final #101 head. All ZIP digests were checked before reading. The frozen flow producer and estimator were not rerun or modified.

| Route | Common / recovered scored | Forward bias mm/s | Lateral RMSE mm/s | Yaw-rate RMSE mrad/s | Median inliers | Median residual px |
|---|---:|---:|---:|---:|---:|---:|
| calibration_arena/cross_loop | 1903 / 570 | 2.24 / 2.47 | 1.11 / 1.69 | 9.46 / 16.08 | 24 / 17 | 0.038 / 0.030 |
| office/lower_loop | 2175 / 605 | 2.27 / 2.18 | 0.68 / 1.55 | 8.25 / 10.64 | 22 / 17 | 0.038 / 0.033 |
| warehouse/serpentine | 2461 / 757 | 2.33 / 2.47 | 0.77 / 0.86 | 10.55 / 15.40 | 23 / 16 | 0.039 / 0.033 |

All pairs retain the original frame intervals (median 50 ms in each cohort); arrival and processing latency are not in these artifacts. One accepted common pair per recording has no bounded truth interpolation. The reference is the planar velocity of the camera, including its 0.17 m lever arm. Truth is used offline only. The cohorts describe different frames, not same-motion random assignment; the scorer also emits straight, moving turn, low-forward-speed and original rejection breakdowns. A lower residual on recovered pairs did **not** imply better lateral or angular precision; the fit also had fewer inliers. Both cohorts show positive forward scale-like bias, not a sign change caused by retry. The recovered subset alone contains +6.6–9.3 cm summed signed forward increments over disjoint intervals. That sum is a property of the raw observations, **not** trajectory drift or causal attribution.

In the two exact #101 runs, EKF common-valid ATE changed 6.784→6.876 cm (calibration arena) and 7.402→7.557 cm (office), despite 2,342 and 2,305 additional valid clock ticks and no lost valid ticks. At 16× recovered-only variance it remained 6.847 and 7.547 cm. UKF followed the same direction. In the older separate warehouse capture the common-valid EKF instead changed 4.932→4.785 cm. This supports a route-dependent coverage/accuracy tradeoff; the producer errors do not identify the cause of the fused changes. Keep retry opt-in. Next useful test is independent geometric scale calibration and held-out temporal/sensor agreement, not another recovered-only scalar-weight sweep.

## Reproduce

Run `python3 benchmark/audit_waffle_flow_source.py ARTIFACT.zip SHA256` with one of these exact artifacts. It is evaluator-only and Python standard library only. The source velocity errors agree with the pre-existing artifact producer summary to the displayed precision.

| Artifact | SHA-256 |
|---|---|
| 16371785407 | `2f95fbb9cf8227abd20c92adcd8ad210a54ca9322e80da1950e99f748935ad09` |
| 16371466980 | `9347d0034c9de5a34d5ed73c8ffb6f06219e491f09d3f945763e01a6c4526ef9` |
| 16364985660 | `3d469c10ee8240dd8189a51a11db1b6343cec824e59239a4f907ace06b888b48` |
