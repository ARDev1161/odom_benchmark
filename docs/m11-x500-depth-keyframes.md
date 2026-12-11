
# X500 depth-keyframe replay (#145 follow-up)

Replay only. No PX4 controller, hardware, real-time result, configuration,
fusion, Nav2, or TF changes. No modified capture, sensor simulation, or solver.

## Pre-fixed policy

The selector sees the current depth image and capture stamp, not poses, controls,
IMU, or future images. In the frozen estimator's central sampled ROI (valid depths
1–10 m), require 70% joint valid pixels. This is *image support*, not a claim
of geometric overlap. Starting 200 ms after the last selected frame, take the
first frame whose 75th percentile absolute relative depth difference is at least
1%. Otherwise take the first eligible arrival at or after 700 ms. A finite
sequence does not force a final frame. A labeled invalid frame or a native stream
interval longer than 100 ms breaks the local gauge. The independent stopped
archive intentionally has staged samples 633–634 ms apart; its declared
interval-bound is 1 s, not the native-stream bound.

The separate *simulation* uses measured #145 pair-ready callback times and
fixes the non-preemptive worker service time to that archived dense solve median
(550.570 ms). Only the newest eligible waiting frame is retained. A missing or
low-support barrier clears pending work. This does not simulate detector
feedback from a busy worker or measure live end-to-end lag; the front-end uses
the last **selected** image, not the last **completed** registration. Accuracy
of the scheduled keyframe list is then tested using actual offline registration.
The solver and accept/reject rule are frozen.

## Evidence

- #145 exact b2287c417d1b06ab60de6e68de5cebb3e27b312b, CI 48839925559,
  artifact 16554540796 (SHA-256 3dcb59eaf69804165e728d1bfa4a3e635e5d46189fb7812fa514e08bf18ff30c).
- #137 exact 5649b83a2a3c7bd439acf15c8b070d41fdf2477e, CI 48795065964,
  artifact 16527518075 (SHA-256 201a53cc30f286d671b1cfcc39e931b17d16b563a2c657c7d853574c16c668ea).
- No queue: 12 accepted updates / 77 ROS depth frames, all 12 attempts
  accepted; all 12 selected at the 200–233 ms lower bound. At the same 12
  timestamps and same first anchor, position/yaw RMSE is 2.287 cm / 0.424°
  versus dense 4.387 cm / 0.455°. There was just **one** same-gauge match
  against the >440 ms floor: 2.009 cm / 0.457° versus 0.415 cm / 0.093°.
  No general ranking versus the floor follows from one point.
- Latest-only queue: 6 accepted / 77 ROS images; 6 candidate replacements.
  Simulated callback-to-finish age 551–1034 ms (waiting: 0–484 ms). At the
  same six timestamps and first anchor, 0.316 cm / 0.047° versus dense 4.722 cm /
  0.478°. **Zero** same-gauge matches with the >440 ms floor. This is a coverage
  tradeoff and a single replay, not evidence to deploy a queue.
- With a retained frame explicitly marked missing, the next good frame anchors
  a fresh gauge. Quietly omitting one actually received image creates a 67 ms
  gap and is intentionally not detected; selection and numerical accuracy are
  unchanged. Quietly omitting three actually received images creates a 133 ms
  gap and resets. Do not compare RMSE across different gauges.
- Independently staged turning/translating renders: preserve all six same-gauge
  accepted nominal results (0.965 cm / 0.061°) and all four accepted with one
  missing depth (0.222 cm / 0.061°). Small synthetic tests cover stationary /
  below-threshold depth, min/deadline/prefix causality, partial coverage, gaps,
  and one-pending queue semantics; no independent continuous dynamic scene.
- The motion gate triggered at its minimum in the moving scene, so this result
  does not demonstrate that appearance adaptation did more than select a fixed
  ~200 ms cadence there. A matched fixed ~200 ms ablation and independent dynamic
  scenes are needed before a default could be considered.

From this checkout, with the pinned PX4 model tree
(e05f4312d3f28aa621157610584a4870406cb6d3) and both ZIPs downloaded:

```sh
PYTHONPATH=benchmark python -m unittest discover -s benchmark/tests -p 'test_x500_depth*.py'
python benchmark/x500_depth_keyframe_replay.py cadence.zip stopped.zip path/to/models report.json
```
