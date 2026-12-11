# Offline impact detector: independent rigid-body check

Frozen detector: PR #126 at `372e0942de674e8171fbe048be573d24d30f3948`
(detector blob `c69ecf319f43c0609f3887608031054408c41dc2`). The detector and its thresholds were not changed.

**Result:** The wheel input rejected the gradual brake, but did not recover any missed contacts. Neither mode detected the two tested side pushes. This is a negative test result, not a safety or deployment acceptance.

## Run

On Linux x86-64 with Python 3.11 and the published PyBullet wheel:

```sh
python3.11 -m venv .venv-physics
.venv-physics/bin/python -m pip install pybullet==3.2.7 numpy==2.2.6
(cd benchmark && ../.venv-physics/bin/python -m unittest test_imu_impact test_imu_impact_rigidbody)
.venv-physics/bin/python benchmark/imu_impact_rigidbody.py --all-phases > impact-physics.json
```

Six tests passed with Python 3.11.18. Two full runs produced byte-identical JSON on the same machine (SHA-256 `eedb9479a33e17624f48a4932143eb6cfa8238539ecd95951410e1dcd4deb077`). Tests probe physical coverage and reporting, not an acceptance requirement that the frozen prototype succeeds. The two optional physics tests skip when the optional simulator dependencies are absent.

## What was measured

- PyBullet DIRECT rigid-body dynamics at 1 kHz: generic 8 kg chassis, four driven or passive wheel joints, floor friction, a static wall, a 12 mm floor ridge and a 12 kg free slider. For the stationary push cases the robot is uncommanded (pre-contact chassis speed approximately 0.006–0.010 m/s). The slider is given one initial velocity and the physics solver resolves contact thereafter. These test brief pushes, not a slowly applied sustained force.
- The detector runs via its unchanged `--recording` CLI on sensor-only JSON: a 200 Hz ideal COM accelerometer reconstructed from five-millisecond velocity increments, ideal body-frame gravity projection, and 100 Hz quantized wheel joint angles converted to longitudinal speed. No GT velocity, contact, scenario name, or motion commands are included in that JSON. Ideal gravity is a simulator-derived sensor input, not an independent attitude-estimator test.
- Ground truth uses the first target contact above 1 N, determined from the engine contact manifold, and chassis velocity one physics tick before and 40 ms after that onset, resolved in the pre-contact body axes. The ridge deliberately counts as terrain, not a target impact. Ordinary floor contact does not count. A first alarm starting within 40 ms *after* target contact counts as a hit; other probable-impact alarms count as false/unmatched. Latency is detector ready timestamp minus first contact time, not measured software scheduling delay.
- The five 1-ms phase offsets re-sample the same deterministic physics for each case, not five independent trials. Counts are sensitivity to IMU phase for these scenarios, not an estimate of fleet performance. No real IMU noise/bias, clipping, timing jitter, mounting compliance, suspension or BeerBot hardware/model was tested. Solver contact force is used only for truth onset, not measured or estimated by the detector.

## Results

| Scenario | IMU only | IMU + wheel |
| --- | --- | --- |
| Stationary front push | 5/5 hits | 5/5 hits |
| Stationary side push, slower | 0/5, all uncertain | 0/5, all uncertain |
| Stationary side push, faster | 0/5, all uncertain | 0/5, all uncertain |
| Moving into front wall | 2/5 hits, 3 uncertain | 2/5 hits, 3 uncertain |
| Gradual controlled brake | 5 false alarms | 0 false; 5 braking labels |
| Abrupt controlled brake | 5 false alarms | 5 false alarms |
| Skid turn (~49°) | 3 false alarms | 3 false alarms |
| Floor ridge | 0 false, 20 uncertain candidates | 0 false, 20 uncertain candidates |
| Parked / steady straight | 0 false alarms | 0 false alarms |
| **Totals** | **7 hits, 13 misses, 13 false alarms** | **7 hits, 13 misses, 8 false alarms** |

On the seven hits in either mode, frontal-push latency was 56–60 ms and wall-hit latency 69–75 ms. Direction error was at most 0.15° in these head-on cases with ideal attitude; no successful lateral detection exists to score. Direction means the chassis **velocity change**, not the object's approach direction or contact force.

Both side-push conditions had meaningful lateral velocity change at 40 ms (approximately −0.119 / −0.526 m/s). By the time the detector closed its longer candidate, net estimated lateral velocity change was near zero (within 0.002 m/s): the result is consistent with integrating the initial push together with floor-grip recovery. In the frontal wall case the substantial longitudinal change survived, but the phase-dependent axis test left three of five results uncertain. Treat both as failure modes. Next, compare a causal short onset-window feature against the current full-window integral, with held-out hard-brake, turn and terrain cases; brakes and impacts can be ambiguous from IMU and longitudinal wheel speed alone.
