# Offline 15 ms impact-onset diagnostic

Stacked on rigid-body experiment #128 at `574de58558239bdf31d07665c7c2fa8ea0ec085d`. The original #126 detector is unchanged; the original #128 simulator's default behavior reproduces its original result SHA-256. Additive physics options are for the offline evaluator only. Neither implementation writes to ROS or commands any hardware.

## Method

The new, separate diagnostic tests a sharp horizontal acceleration onset, then integrates three complete causal 200 Hz block averages, nominally 15 ms. It gates on horizontal amplitude, direction coherence and vertical dominance; invalid samples, clipping and gaps prevent a hit. A 120 ms refractory period counts the return swing as part of the same event and limits multiple-event resolution. The wheel variant waits for the first wheel record at/after the end (bounded 25 ms), and can reject a moving, correlated longitudinal deceleration. It requires no lateral wheel speed and does not reject a stationary side knock just because the wheels did not move. A wheel veto is not proof of braking.

The paired run uses the same detections-only API and same matching rule for all four variants: alarm start must be within 0–40 ms after solver contact; other alarms are unmatched. Compare existing #128 cases (20 positive presentations) and a separate frozen holdout (25 positives) with different push speeds/friction, wall approach speeds, harder braking, faster skid turn and a taller ridge. Holdout sensor traces also include seeded white IMU noise (0.12 m/s² per axis), per-case IMU bias (±0.07 m/s²) and varied encoder sample phase. The fixed gates were not retuned on these results. The five IMU phases for each trajectory are dependent, not five trials. Labels and physics truth are evaluator-only. Gravity is still from ideal simulator attitude.

## Results

| Set | Detector | Hits | Unmatched alarms | Ready latency (hits) |
| --- | --- | ---: | ---: | --- |
| #128 | Full window, IMU | 7/20 | 13 | 56–75 ms |
| #128 | Full window, IMU + wheels | 7/20 | 8 | 56–75 ms |
| #128 | Short onset, IMU | 20/20 | 5 | 10–14 ms |
| #128 | Short onset, IMU + wheels | 20/20 | 5 | 10–22 ms |
| Holdout | Full window, IMU | 6/25 | 40 | 48–59 ms |
| Holdout | Full window, IMU + wheels | 6/25 | 35 | 48–59 ms |
| Holdout | Short onset, IMU | 25/25 | 6 | 10–15 ms |
| Holdout | Short onset, IMU + wheels | 25/25 | 6 | 10–22 ms |

Both modes went from 0/10 to 10/10 on the lateral hit presentations in each set. The short-window false alarms were four phases of the abrupt brake and one ridge phase in #128, and five brake phases and one tall-ridge phase in the holdout. The short wheel variant did not improve counts over IMU-only at these gates; longitudinal wheel speed over a slightly different interval is not an independent distinction between a hit and abrupt braking. These are simulator sensor-timestamp latencies, not software scheduling or stopping times.

Holdout short-onset planar amplitudes: 0.191–0.755 m/s; median/max planar vector error 1.60/3.78 mm/s against the simulator's own velocity change **over the identical IMU window**, in the start attitude. Full-window hits had planar amplitudes 0.307–0.402 m/s, on a different window and hit subset, so this is not a direct error comparison. Both modes integrate velocity change, not force; near-agreement is expected in a simulated sensor constructed from the same chassis trajectory. Neither a true attitude estimator nor sustained pushes, sensor saturation in physics, soft chassis dynamics, physical hardware, production behavior, or any stopping decision was validated.

## Reproduce

```sh
python3.11 -m venv .venv-physics
.venv-physics/bin/python -m pip install pybullet==3.2.7 numpy==2.2.6
(cd benchmark && ../.venv-physics/bin/python -m unittest test_imu_impact test_imu_impact_rigidbody test_imu_impact_onset)
.venv-physics/bin/python benchmark/imu_impact_rigidbody.py --all-phases > baseline.json
.venv-physics/bin/python benchmark/imu_impact_onset_eval.py calibration > calibration.json
.venv-physics/bin/python benchmark/imu_impact_onset_eval.py holdout > holdout.json
sha256sum baseline.json calibration.json holdout.json
```

Python 3.11.18 Linux x86-64 outputs:

- `baseline.json`: `eedb9479a33e17624f48a4932143eb6cfa8238539ecd95951410e1dcd4deb077`
- `calibration.json`: `e1c9c29301526406000e479ceb6d6dfe89a82c6c574369dc69d803d00164c543`
- `holdout.json`: `0a02f6a681aeba8083605e9dafaaa29d2f3228fb279806fd0e3e3fe59335bbfb`
