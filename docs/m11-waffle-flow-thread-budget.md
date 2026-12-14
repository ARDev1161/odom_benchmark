Pinned source 2d2d4d3; use existing calibration_arena / cross_loop seed 3
native Gazebo camera. Select the first pair and every eighth disjoint pair,
before looking at image quality, processing time, or reference. Use the
unchanged stock LK producer and camera geometry. Gray conversion and MCAP
decode are deliberately timed neither as fit CPU nor fit wall time. Compare
OpenCV 1 and 2 configured threads (2 is export_flow's default) on identical
pairs. Two observations per arm per pair, order 2-1-1-2 / 1-2-2-1 by
alternating blocks of 16. Compare measurement/diagnostic bytes and timing
independently. No thresholds inferred from timing, no truth, no hardware
or estimate/fusion change. Publish separate test branch only.

The archive is GitHub artifact 16344158306 (run 48424653852). The CI job
checks its outer SHA-256 and extraction CRC, then extracts only the sensor
bag. Results are per-pair process CPU and wall time around the existing
`estimate` call. JSONL contains stamps, rejection reasons and full metric
output for both repeats per arm; equal hashes establish byte equality, and
any numeric difference is published rather than excluded. Result bundles
include runner CPU and source SHA. This compares thread configuration on
one simulated camera route, not live ROS transport, another floor, ARM,
or overall filter accuracy.
