# M11 roadmap — audit checkpoint 2026-12-01

Canonical scope: [libodom protocol](https://github.com/ARDev1161/libodom/blob/documentation/docs/m11_benchmark.md).
No production feature promotion during baseline acceptance. Main release-only; M12 owner-led.

| Stage | Evidence / status | Next gate |
|---|---|---|
| M11.01 | PASS, hosted feasibility #1 | preserve smoke |
| M11.02 | All 48 nominal robot/route cells passed across seed-zero workflows; not one homogeneous dataset version | manifest exact route revision, sensor inventory, artifact/hash and configuration per recording |
| M11.03 | TB3 wheel/IMU/flow ablations, RF2O survey; X500 inertial replay on four flights; Clearpath nominal recordings | actual Jackal/Ridgeback producers and full compatible replay, source-level provenance |
| M11.04 | IN PROGRESS; 240 nominal route recordings planned (4 robots x 4 maps x 3 routes x 5 seeds); separate TB3 flow variant adds 60 | complete seeds and all explicitly compatible masks; use one immutable capture for paired policies |
| M11.05 | partial pilots: faults, NIS admission, physical slip, flow, gyro and AHRS | independent seeds/platforms, noise/latency, recovery, validity, confidence and CPU/RSS |
| M11.06 | TODO | owner review; no automatic release |

## Owner decision 2026-12-03 — three-source ground-robot milestone first

Prioritize a practically usable planar local odometry profile using **wheel encoders + IMU + downward metric optical flow**, with no dependency on LiDAR, VIO or GNSS. This is an intermediate acceptance gate, not a declaration that the original full M11 matrix is complete. Preserve previous evidence and existing platform plans; additional platform bring-up and optional-source research are not blockers for this first gate.

- P1: finish single-observation camera XY/yaw replay (#72); compare fixed and held-out covariance on identical captures, report physical observability, coverage, ATE/RPE and failure recovery. Do not force yaw availability when texture or geometry is insufficient.
- P2: validate wheel/IMU consistency and bounded inertial propagation, including stationary/stop-start, acceleration, turning, asymmetric and symmetric slip, bias, vibration and tilt. Distinguish physical evidence from kinematic priors and uncertainty growth; IMU-only is not an indefinitely valid planar pose.
- P3: validate metric optical scale, camera mount and height/tilt assumptions, texture loss, blur/lighting, timestamps and recovery. Test independent seeds; freeze calibration before evaluation.
- P4: test all eight physical-source masks (wheel, IMU, flow), including none; nominal, individual and paired dropout/recovery, bias and correlated-input rejection. Run EKF/UKF on identical sensor recordings, compare common valid support and unconditional availability, no false full validity or artificial lateral observation. A differential wheel-only or wheel+IMU fallback may be explicitly model-supported, never presented as measured lateral velocity. No requirement to identify a culprit when evidence is ambiguous. Extend actual flow captures beyond TB3 to at least one independent ground platform (prefer Ridgeback/Jackal) before claiming cross-platform behavior.
- P5: verify ROS 2 adapter with acquisition-time TF, covariance, source disable/reset/recovery, timestamped output and Nav2-compatible local TF ownership on recorded data. Keep C++ core free of ROS and simulator dependencies. Measure target hardware separately; physical deployment remains owner-led M12.

Future VIO: use an external Luxonis/OAK-D odometry producer, not a new in-house VIO implementation. Validate its actual output contract, frame/extrinsics, scale, covariance, latency and reset semantics before integration; compare with the local estimator and explicitly model shared IMU/camera lineage (no independent double count). VIO, LiDAR and GNSS are optional extensions and not required for this first three-source acceptance. Do not infer current Luxonis capabilities from this plan. Quantitative accuracy/recovery thresholds require owner review after independent pilot measurements, not invented passing limits.

## Owner decision 2026-12-02 — GNSS deferred (TODO)

GNSS fusion, its calibration, multipath/outage/spoofing detection and recovery are explicitly deferred until the other odometry sources and baseline are completed. Do not tune GNSS gates or require GNSS replay acceptance for M11.03–M11.06. Raw GNSS capture and historical evidence (#63, #64) remain intact; no new GNSS-focused automatic runs. The active route-aware plan excludes all GNSS-derived masks, retaining dataset identities and an explicit historical opt-in. 300 planned captures unchanged; 3000 active physical masks before backend/policy expansion (3600 with historical GNSS). Legacy schema-1 matrix remains historical only.

Jackal: wheel + raw IMU + RF2O. Ridgeback: wheel + raw IMU + both independent LiDARs. TB3: wheel + IMU + RF2O, with downward camera variant. X500: IMU-only propagation and no-IMU invalidity tests for current scope; absolute drift remains expected without external correction. Metric VIO or downward flow + height are future independent correction candidates, not assumed available. PX4 SITL may keep its own GNSS for the isolated flight controller; never supply its estimate as benchmark sensor evidence. Preserve raw GNSS bags and prior metrics, no production changes. Dedicated GNSS and mixed GNSS/inertial replay workflows manual-only; AHRS remains independently testable.

Revisit GNSS as optional global/reference localization with its own integrity and recovery assessment, not a prerequisite for local odometry.

## Seed-zero evidence (run links, not blanket acceptance)
- TB3 nine indoor routes [46460840755](https://github.com/ARDev1161/odom_benchmark/actions/runs/46460840755); outdoor failures retained, corrected three outdoor routes [46487218437](https://github.com/ARDev1161/odom_benchmark/actions/runs/46487218437).
- Jackal/Ridgeback first eight [46497087312](https://github.com/ARDev1161/odom_benchmark/actions/runs/46497087312), remaining sixteen [46523732456](https://github.com/ARDev1161/odom_benchmark/actions/runs/46523732456).
- X500 first four [46516848649](https://github.com/ARDev1161/odom_benchmark/actions/runs/46516848649), remaining eight [46523720587](https://github.com/ARDev1161/odom_benchmark/actions/runs/46523720587). Historical recordings predating capture-integrity fix #21 must be checked again for continuity; passing flight is not proof of accepted inertial replay.
- TB3 downward camera first four [46494636972](https://github.com/ARDev1161/odom_benchmark/actions/runs/46494636972), remaining eight [46523720745](https://github.com/ARDev1161/odom_benchmark/actions/runs/46523720745). Distinct texture variant, not interchangeable with nominal bags.
- #19 is a one-time branch-specific capture selection; all 32 jobs passed, artifacts present at audit. Preserve exact run provenance; no need to permanently merge hardcoded branch trigger.

## Freeze policy and correction classification
Core #18 independent NIS admission is general but requires ROS integration and recovery regression; #19-21 optional near-planar/differential APIs not universally applicable. No new production fusion until matrix baseline verified. Benchmark #33 exact Waffle extrinsic correction, #35 angular acceleration scenario, #41 spawn geometry are fixture-specific; never impose their numeric constants globally. Preserve stress controls. #36 and #42 attitude initialization/gating require cross-platform verification, including genuine 3D motion and degraded/noisy IMU. #38 interval-to-endpoint velocity math is general given frame/scale/lineage; prototype remains Waffle-specific until parameterized and tested with independent sensors. #31 adaptive candidate did not improve matched RMSE and is not accepted. #43 is a preflight experiment, not a real-robot requirement.

Current core checkpoint cb934219a3d5f331ffd64d273e9049413aa208ce; current ROS wrapper cd1cf44b2fee76aa106811ba4cdcdac9ed9000f5, separate compatibility PR #18. Earlier benchmark results pinned to exact prior revisions; never relabel as current-core results.
Keep legacy short planner schema 1 for historical run reproduction. Route-aware schema 2 is a plan only; nominal 240 and 300 including camera variant. Do not count planned second Jackal IMU or unimplemented VIO/UWB/flow producers as available. Compatibility explicitly pending, not PASS.

## Fifth platform (optional research track)
Evaluate a quadruped (ANYmal C or open Unitree Go2 simulation). Do not delay four-platform M11 closure on a new bring-up; select only a pinned, licensed, headless walking controller with actual joint/contact/IMU and separate reference. Kinematic/contact odometry distinct from wheel odometry. No forced nonholonomic constraint, use SE(3) when appropriate. A simulator truth contact label is not an independent real-world measurement unless modeled as a physical contact sensor.
