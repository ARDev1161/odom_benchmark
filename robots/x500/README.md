# Official X500 pilot
PX4 v1.16.0 commit 6ea3539157ca358c70a515878b77077af7d4611d, its exact Gazebo model submodule e05f4312d3f28aa621157610584a4870406cb6d3, MAVSDK Python 3.10.2. Native Gazebo Harmonic with common SDF geometry. Real PX4 SITL motor control, local-only MAVSDK, independent flight controller estimation, raw Gazebo IMU/GNSS captured to MCAP and model pose truth separately. Never deploy to hardware. Actual takeoff, short waypoint flight, landing and sensor capture required; no fabricated poses. This is a bring-up smoke test, not acceptance of twelve long routes, vision/flow, or 6DoF libodom replay. Long routes use the same XY checkpoints transformed ENU->NED and a validated altitude corridor; PX4 controller estimator not a benchmark input. Initial dependency build and actual flight not verified yet.

## Long common routes
The same ordered XY waypoints as ground robots are flown at nominal 1.5m relative altitude, ENU-to-NED conversion, PX4 internal estimated position for control only. Stop near corners, loopback-only SITL. Independent postflight actual trajectory gate: ordered waypoint visits within .45m, cross-track <=.65m, airborne XY travel within 90–135% planned length. Raw IMU/GNSS recorded separately. PR runs four maps, dispatch all twelve; no flight acceptance until actual CI passes. GNSS indoor signal remains idealized in this nominal control test; GNSS outages for the estimator will be separate scenarios.

## Actual inertial replay
Pinned libodom GTSAM combined 15-state inertial backend, explicit preflight gravity prior and nominal spawn, co-located IMU/GNSS per pinned X500 base SDF. Offline piecewise-linear IMU interpolation splits at GNSS timestamps; no extrapolation across >50ms gaps. IMU continuous densities and injected GNSS covariance are provisional. Raw unknown covariance is not admitted. Compare IMU+GNSS gated/ungated, IMU alone, GPS alone and none (must remain invalid without core IMU), explicit IMU dropout (sticky gap). Evaluator only sees truth separately in SE3; no truth input or best fit. One seed/route for four existing flights, no calibrated noise or full spatial observability claim. No automatic yaw recovery or target CPU claim. GNSS injections in this first version are at 3–6s relative to first fix, not guaranteed airborne.

### Capture integrity gate
Long flights require reliable IMU/GNSS DDS subscriptions with deep queues, a full second of continuous IMU before releasing flight readiness, and zero IMU gaps over 50 ms after readiness. Capture writes the exact gap timestamps, duplicates and readiness stamp. New inertial replays must pass --recording to initialize using that preflight marker; do not silently discard an in-flight gap. Old recordings remain diagnostic, not accepted nominal data. Transport settings may not fix upstream Gazebo drops; gate remains fail-closed.

## Depth registration runtime experiment

This is an offline replay on the exact seven **stopped** OAK-D Lite Gazebo renders from
[#137](https://github.com/ARDev1161/odom_benchmark/pull/137), not a test of flight,
real-time tracking, fusion or hardware. Download artifact 16527518075 from
[run 48795065964](https://github.com/ARDev1161/odom_benchmark/actions/runs/48795065964)
without repacking the ZIP. Run from a checkout that contains commit `5649b83`:

```sh
PYTHONPATH=benchmark python3 -m unittest discover -s benchmark -p test_x500_depth_search_cache.py
PYTHONPATH=benchmark python3 benchmark/x500_depth_runtime_audit.py exact.zip --repeats 5
```

The Linux experiment requires NumPy and a C compiler. The residual kernel keeps the
projection, rounding, clipping and search order and leaves the mean in NumPy. The
reference and optimized versions must produce exactly equal non-runtime output on
the same host (including every reported confidence, cost, pose and candidate count).
Historical comparison permits absolute 1e-7 m for scores and 1e-12 for composed poses
across Python/NumPy versions; it requires exact status, grid selection and counts.
The archive digest is checked before loading. The estimator consumes only depth and
intrinsics, not the evaluator poses. The replay warms both implementations and
alternates run order; reported times exclude compilation, capture and disk IO.

Local x86-64, Python 3.12.16 / NumPy 2.3.5, three repeats: refined nominal
730.29 → 329.81 ms/pair median (18 timings each); refined missing-slot replay
712.81 → 339.99 ms/pair (12 timings each). The missing slot still withholds the
update and resets the anchor. Flat-wall ambiguity still withholds lateral motion.
This is faster offline, but remains too slow for a 30 Hz depth stream and does not
change any production defaults.
