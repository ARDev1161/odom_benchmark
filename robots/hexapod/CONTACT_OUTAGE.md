# M11: interruption of the contact-FK observation stream

This is a **software fault injected during offline replay** of measured
simulator recordings. Foot support itself and the joint/contact/IMU records were
not modified. This does not model a foot leaving the floor, slip, or hardware
failure. It isolates what the existing planar estimator does when the contact
translation observation stops arriving while IMU yaw still arrives.

Run both EKF and UKF on exact libodom
`db342075f18622782e7d81c15d06bf6eef229229`, exact Kalman dependency
`9f40c2f7bedb08e964297a00a2b9360036590896`, and the existing #146 C++ driver.
The driver already has a 60 ms contact freshness timeout. Two digest-pinned
#122 archives are verified, including regeneration of the unchanged FK producer.
On nominal and low-friction reverse and clockwise-arc windows (four 5 s cases),
compare the full replay with independent 40, 300, and 800 ms half-open
contact-only dropouts starting 1.5 s from each window's first clock tick. The
gyro and 50 Hz score clocks are identical, and all remaining measurements must
be accepted. There is no threshold sweep or fallback implementation.

Report first invalid tick relative to the first omitted observation, longest
invalid duration on the 20 ms grid, the first valid output at or after the
first restored FK event, and the pose separation from the uninterrupted
estimate on that tick. Pose separation is not an accuracy score. Invalid
ticks have no output pose and are never interpolated or integrated over by
the evaluator. Paired XY/yaw RMSE compares each estimate to truth on the same
contiguous, common-valid, truth-supported spans, rebased at each span's first
tick; it therefore does **not** establish global continuity through a gap.
Ground truth is read by the evaluator only after both arms replay.

```sh
python3 -m unittest discover -s robots/hexapod -p 'test_*.py'
python3 robots/hexapod/contact_outage.py build-replay/clearpath_replay \
  nominal.zip low_mu.zip results > contact-outage.json
```

## Pinned local results

Every arm accepted 500 unchanged gyro observations. Both backends gave the
same timing in all four windows (uninterrupted baseline: 250/250 valid):

| Injected missing FK | Masked valid ticks / 250 | First invalid after first omission | Longest invalid | Return after first restored FK | Scored paired intervals |
|---|---:|---:|---:|---:|---:|
| 40 ms (2 samples) | 250 | none | 0 ms | already valid | 249 |
| 300 ms (15 samples) | 238 | 60 ms | 240 ms | same 50 Hz tick | 236 |
| 800 ms (40 samples) | 213 | 60 ms | 740 ms | same 50 Hz tick | 211 |

For outages that triggered invalidity, the first invalid tick was 80 ms after
the last accepted FK sample. The output withheld pose but the separate
`trajectory_gap` flag remained false throughout. Use validity, not that flag
alone, to detect this outage. At the first valid tick at or after release, the
masked-vs-uninterrupted XY separation ranged from 0.07 to 3.15 mm; these
captures are not a bound on the jump under different motion. Low-friction
reverse, 800 ms: same-span RMSE 4.21 → 7.43 mm. Nominal reverse: 3.06 → 2.01 mm.
These are not evidence that dropping data improves general accuracy.

30 Hexapod tests passed; the broader local suite ran 145 tests with 14 skipped
(131 passed). Two independent executions yielded the same summary bytes;
local SHA-256
`6dc8d1480d8b4c5e259a447ebde54bfd033a86441aa835dda894f25b9f9001c7`.
