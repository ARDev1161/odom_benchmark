# Fresh capture A/B

This branch runs the same baseline/core candidate on newly captured motion, without feeding reference pose into the estimator. Waffle Pi is initially an input-preparation job; A/B will be wired once the fresh seed-3 inputs exist. PX4 X500 natural/estimator validity is tracked separately in #92.

| Platform | Capture | Input artifact | Replay scope |
|---|---:|---:|---|
| Go2 | 48424228037 | 16345106136 | IMU only |
| TRON1 | 48424228051 | 16343792432 | IMU only |
| Hexapod | 48424002944 | 16342219340 | IMU only |
| Jackal | 48424653724 | 16343883747 | available recorded physical sources |
| Ridgeback | 48424653724 | 16344671298 | available recorded physical sources |
| Waffle Pi | 48424653852 | 16344158306 | seed-3 bag → four-source event prep |
| X500 | 48424653751 | 16344299478 | separate follow-up, SE(3), IMU-only |

Hexapod run 48424227957 of the capture also failed readiness (13,054 IMU, 6,526 truth, 0 joints, no manoeuvre). Do not use its artifact as valid motion. Independent successful capture 48424002944 is used (1,515 IMU, 1,477 accepted joints; forward displacement ≈0.590 m). Reproduce the startup flake separately. CI success of IMU-only comparators does not imply positional quality.
