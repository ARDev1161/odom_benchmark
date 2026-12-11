# Brake timing for the short-onset diagnostic

Offline follow-up to #130 (base `71da541de382180bfa2d813350693c70fcf73d0a`). **Annotate a coincident brake command; do not veto a collision candidate with it.** Neither this advisory nor the previous detector should control motion.

The sensor detector, label and ready timestamp are unchanged. A candidate can receive a `recent_brake` annotation when mean applied motor velocity setpoint falls by at least 0.3 m/s in magnitude without crossing direction, within 35 ms of the candidate's trigger, and when that command was delivered by the trigger, not merely by the later decision. The simulated telemetry is 1 kHz and models only immediate, fixed 12 ms, or missing delivery. `no_observed_recent_brake` (fresh telemetry, no observed step) does not assert absence of braking. `unknown` means no qualifying fresh data. Gravity remains simulated with ideal attitude. No ROS, controls, real robot, or shutdown-path measurements.

## Paired design

Three new PyBullet configurations vary friction, speed and motor force; within each, the wall-contact run and brake-only run have identical command traces, sensor noise seed and encoder phase. An unbraked placement run fixes the applied brake tick shortly before the expected wall contact. The reported actual wall contacts come from the independent simulation solver; neither solver truth nor case identity is passed to either detector or the annotation. Only one positive per contact trace may match: trigger starts within [0, 40] ms after contact. A false alarm is any unmatched probable-impact event. Five IMU sample phases per trajectory are dependent presentations, not independent trials.

| Pair | Applied brake (s) | Wall contact (s) | Lead | IMU-only hits | IMU+wheel hits | Brake-only alarms, either mode |
|---|---:|---:|---:|---:|---:|---:|
| Moderate | 1.354 | 1.355 | 1 ms | 5/5 | 2/5 | 5 |
| Fast | 1.158 | 1.160 | 2 ms | 5/5 | 5/5 | 5 |
| Low grip | 1.277 | 1.281 | 4 ms | 5/5 | 0/5 | 3 |

## Results by suite and mode

| Suite | Mode | Annotation only: hits, false, sensor latency | Immediate command veto (counterfactual): hits, false, latency |
|---|---|---|---|
| #130 calibration | IMU-only | 20/20, 5, 10–14 ms | 20/20, 1, 10–14 ms |
| #130 calibration | IMU+wheel | 20/20, 5, 10–22 ms | 20/20, 1, 10–22 ms |
| #130 holdout | IMU-only | 25/25, 6, 10–15 ms | 25/25, 1, 10–15 ms |
| #130 holdout | IMU+wheel | 25/25, 6, 10–22 ms | 25/25, 1, 10–22 ms |
| New pairs | IMU-only | 15/15, 13, 10–14 ms | 0/15, 0, n/a |
| New pairs | IMU+wheel | 7/15, 13, 12–22 ms | 0/15, 0, n/a |

In the frozen holdout, all five harsh whole-step brake alarms were tagged with immediate telemetry; the ridge alarm remained. In the new pairs, every already-detected true collision was tagged as well as every brake-only alarm. With a 12-ms delivery delay or without a command stream, the counterfactual changed no counts or latencies in any suite. Timing context by itself does not identify the cause. The preexisting wheel-correlation logic labeled all five low-grip contacts and three moderate contacts as braking, while all eight were seen by IMU-only. This does not establish which method wins across other motions, platforms or real hardware. Sensor-time latency is not wall-clock compute, transport or stopping latency.

Example timing, fast pair phase 0: the command was applied at 1.158 s, the wall contact and candidate trigger were both at 1.160 s, IMU-only was ready at 1.170 s and IMU+wheel at 1.172 s. The matched control had no contact and an alarm at the exact same times. Under delayed delivery the same command packet first appears at 1.170 s, after the trigger. The emitted report includes actual onset, command application, every event's trigger and ready timestamps, and per-stream annotations.

## Reproduce

Python 3.11 with `pybullet==3.2.7` and `numpy==2.2.6`.

```sh
(cd benchmark && python -m unittest test_imu_impact test_imu_impact_rigidbody test_imu_impact_onset test_imu_impact_command)
python benchmark/imu_impact_command_eval.py > command-context.json
python benchmark/imu_impact_rigidbody.py --all-phases > baseline.json
```

The untouched/default rigid-body evaluation matched the same command at the #130 base byte-for-byte on the same machine: SHA-256 `eedb9479a33e17624f48a4932143eb6cfa8238539ecd95951410e1dcd4deb077`.
