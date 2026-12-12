# X500: four pixels per projection instruction

An opt-in Linux x86-64 AVX2 experiment for the *offline* X500 dense
benchmark. The existing scalar kernel and SSE4.1 two-axis projection
remain available, with unchanged defaults. The new path groups four
neighboring pixels into independent lanes. It does not change stride,
depth validity tests, search order, projection arithmetic, rounding mode,
residual capping or NumPy's ordered reduction. Indexed destination loads
are still scalar and bounds-checked before indexing. The final zero to
three pixels use the original scalar loop; for legacy NumPy semantics the
two relevant products are rounded in float32 before conversion.

With only images, camera intrinsics and timestamps available to the
estimator, the replay compares whole registration and timeline dictionaries,
excluding timing only. Independent simulator poses are used after outputs
are fixed, for evaluation only. It checks the existing digest-pinned #145
moving and #137 nominal/missing-frame development tapes and the independent
rendered #155 holdout (the same holdout used by #158, not freshly captured
for this change). Replay source and archive hashes come from the previous
packed-projection experiment.

Use the commands in [the scalar/SSE4.1 replay](m11-x500-depth-packed-replay.md)
and add `--vector-pixels --repeats 3` to both. Each mode occupies every
position in the sequence in one of the three repeats. Warm-up precedes
timing, and each arm independently runs the same frozen temporal pipeline.
On unsupported platforms an explicit AVX2 request is rejected; nothing is
enabled automatically. No results here cover ARM, ROS, deployed real-time
scheduling, actual flight, or onboard power.
