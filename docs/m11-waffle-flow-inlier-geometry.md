# Waffle Pi source geometry: diagnostic capture only

The archive audit at `0fc44a4a996d5769e06fe9831faf7b299ffc30a9` found
lower image fit residual but worse lateral and yaw errors in the recovered
cohort. The three digests and the source-error table are in the previous
audit. The published ZIPs contain baseline/candidate scalar flow JSONL,
sensor-event CSV and evaluator truth; they do not contain the image MCAP,
frame bytes, point coordinates, or RANSAC masks. Recording provenance is
not the recording. The old scalar rows cannot identify what fraction of the
sensor was covered, how far the points were from their centroid, or how
far the fit extrapolated back to the optical center.

Add `--inlier-geometry` to the benchmark MCAP exporter to include three
aggregate measurements from the exact source-image inliers of each
accepted fit. The existing velocity output, support and acceptance gates,
and retry configuration are independent of this flag. No truth enters the
exporter. The producer writes no point coordinates:

- Centered RMS radius (px): square root of the average squared radius
  around the inlier centroid. At equal count it distinguishes long yaw
  lever arms from clustered supports; count times squared radius is the
  similarity design's scale/rotation information under uniform independent
  image noise and fixed source coordinates.
- Minor/major variance ratio: 0 for line-like, 1 for isotropic support.
  Collinearity alone is NOT a rotation singularity of a 2D similarity; a
  long diagonal can still have good yaw leverage.
- Image-center variance inflation: `1 + squared centroid offset / squared RMS
  radius`, for the linear similarity fit relative to translation measured at
  its centroid. This is a design diagnostic, not calibrated covariance.
  Zero radius makes the last two metrics undefined (`null`).
  Outliers, LK correlations and frame overlap are not modeled by these diagnostics.

## Reproduce on a new bag or an intact recording

With the ROS Jazzy MCAP environment from the #101 workflow:

```sh
mkdir -p ordinary instrumented retry
python3 benchmark/export_flow.py --bag flow-output/sensors --output ordinary/events.csv
python3 benchmark/export_flow.py --bag flow-output/sensors --output instrumented/events.csv --inlier-geometry
cmp ordinary/events.csv instrumented/events.csv
python3 benchmark/export_flow.py --bag flow-output/sensors --output retry/events.csv --corner-retry --inlier-geometry
python3 benchmark/compare_flow_corner_retry.py --baseline instrumented/events.flow.jsonl --candidate retry/events.flow.jsonl --truth flow-output/truth.jsonl --output geometry-run-comparison.json
```

Retain both flow JSONL files and capture provenance. Match pairs exactly by
`(start_ns, stamp_ns)`, take common/recovered from the baseline acceptance
and report counts with geometry medians and source errors, separated by
route and moving regime. Neither geometry nor error comparisons between
cohorts establish a causal accuracy gain. Do not use these diagnostics as
gates or change retry defaults before independent evidence.

Native OpenCV synthetic tests cover a textured translated image pair (same
fit with/without instrumentation), equal-count wide and clustered support,
a diagonal cloud (long lever arm but nearly zero minor variance), and
collapsed support. No ROS simulator/MCAP was available in the local test
environment, so these controls validate the metric and placement, not a
Waffle route or the retry quality hypothesis.
