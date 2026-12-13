# X500: exact, opt-in AVX2 image lookup

The 200 ms replay cadence can build a queue even with vectorized projection.
This branch adds an alternate AVX2 lookup, selected only by
`register_depth(..., vector_pixels=True, gather_pixels=True)`. The existing
scalar, SSE4.1 and AVX2 defaults and all sample/estimate policies stay unchanged.
No libodom, odom_ros2, ROS, PX4, or hardware change.

The same, identically ordered binary32/binary64 products, divisions, nearest-equal
rounding, distance clamp and NumPy reduction are used. Only four scalar pixel
loads are replaced with a masked float gather; invalid positions cannot read
memory, indices are built in the representable signed 32-bit range, and long
rows exceeding that range retain the former lookup. The scalar tail is
unchanged. Nonfinite depths and projected coordinates use the old .30 m cap.
The residual tests cover ties/boundaries, invalids, the scalar tail and both
product modes. The end-to-end evidence demands exact serialized equality of
all non-timing fields, including search/accept/reject and anchor decisions.

## Reproduce

Use Linux x86-64 with AVX2 and gcc. Keep the capture ZIP, not its outer Actions
container. Extract `holdout-inputs.zip` from the artifacts listed below. The
CLI verifies the nested archive SHA-256 and CRC, and uses only input depth,
intrinsics and acquisition metadata. No evaluator pose is read. The two
predeclared masks for each source are unchanged from their published replay.

* Seed 41: [run 49072941109](https://github.com/ARDev1161/odom_benchmark/actions/runs/49072941109), artifact 16659206377.
* Seed 87: [run 49083378297](https://github.com/ARDev1161/odom_benchmark/actions/runs/49083378297), artifact 16662898284.

```sh
cd benchmark
OPENBLAS_NUM_THREADS=1 python -m unittest -v test_x500_depth_gather
cd ..
OPENBLAS_NUM_THREADS=1 python benchmark/x500_depth_gather_replay.py \
  --seed41 /absolute/path/seed41/holdout-inputs.zip \
  --seed87 /absolute/path/seed87/holdout-inputs.zip --out gather.json
```

The queue simulation assumes a single serial worker, one-times acquisition
intervals, and a 200 ms deadline *after the closing image's stamp*. This is
not a live callback-to-odometry latency measurement. The replay is desktop
x86; the result does not carry over to ARM or a flight controller.

## Local experiment

Linux x86-64, AMD EPYC 9V74, NumPy 2.3.5; two AB/BA measured repetitions after
a warm-up. All non-timing values were byte-identical, 136 pair fits across
the four input arms per repetition. No images or pair attempts were dropped
by the optimization. Process CPU reduced 16.6–17.9% across arms (mean of
the two runs per arm).

| Tape / arm | Accepted | CPU baseline → gather, seconds (range) | 200 ms deadlines baseline → gather (range across repeats) |
|---|---:|---|---|
| 41 native | 34 | 6.980–7.062 → 5.697–5.827 | 6–7 → 33–34 / 34 |
| 41 masked | 29 | 5.902–5.903 → 4.902–4.915 | 7–11 → 28 / 29 |
| 87 native | 39 | 8.431–8.493 → 6.970–7.141 | 0 → 38–39 / 39 |
| 87 masked | 34 | 7.292–7.718 → 6.252–6.253 | 0 → 27–31 / 34 |

For the two first post-gap jobs on both masked tapes, the 8 modeled responses
across repetitions changed from 200.04–252.3 ms to 168.9–181.8 ms. All 8 met
the deadline in this replay; the rest of the queue still had misses. This
does not reduce the interval needed to acquire the two post-gap frames or
prove a hard real-time deadline.

Untimed JSON digests (sorted keys and compact separators), seed 41 native
`059db514c2025a908bd504e2dda46f40b0fed977707463be8ead2e22345acceb`,
masked `7bf89e40703b0bbf6fad4bb15cf13cf210aa8ee1675bed2ff318d19a879045ee`;
seed 87 native `343468603d32d94e25cfe48d38637ffb735fda16b1afa8f60a6d86689f26d111`,
masked `87b1e7f8cde156bfdf214883464f0e8c0663002ef62f4ad8493081bd9ec38587`.

A fresh repeat through the published flag (rather than the isolated C probe)
on seed 87 reproduced both untimed digests exactly. CPU decreased 16.4%
native and 15.5% masked; masked deadlines improved from 0/34 to 28/34 and
29/34. In both repeats the first job after each masked gap met the modeled
200 ms compute/queue deadline (181–198 ms versus 207–237 ms). Host load can
change queue counts; estimate equality, not deadline guarantees, is the
reproducible contract.
