# Offline support-foot agreement test

Repeat the #122 reverse and arc maneuver in independent nominal and low-friction
captures. For each causal FK tick with at least three supported feet, use the
largest planar pairwise separation between their velocity candidates. This is
a confidence proxy, **not** a slip measurement: foot estimates can agree while
all contact points slide together. Sweep the prespecified 0.02, 0.05, 0.10 m/s
cutoffs without selecting a default. With fewer than three feet, confidence is
unknown. Withheld estimates remain invalid, not zero.

The workflow checks that baseline predictions from the pinned #115 code and
predictions with diagnostic fields removed are exactly equal. Coverage, RMSE
and p95 for retained and rejected ticks use separate pose truth; comparing
scores on selected subsets without reporting coverage is misleading. The
material comparison uses exact timestamps and persistent same-foot contacts
only; incompletely labelled support sets are unknown, not negatives. An exact
tick is slip-positive if any admitted foot has tangential speed above 0.05 m/s
in the physics evaluator. Neither truth file enters the FK producer.

No new sensor, fusion, pose integration, hardware, or production default.
