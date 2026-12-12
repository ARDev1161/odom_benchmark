# Ridgeback: can the frozen detector see short material slip at its current cadence?

Evaluator-only attribution on the nominal and low-friction warehouse benchmark
captures from #140 (head `4aab455c46986238a175000635e440f9faa8c27b`,
run `48817053279`). These are the **same** captures, not new validation data.

Use the original intact nominal ZIP (artifact 16540735148) and low-μ ZIP
(16538228537); the entry point verifies both pinned SHA-256 values before reading
any members, validates the bag and event lineage, and reconstructs the exact
archived sparse RF2O endpoints from the native LaserScan headers. It does not
register the high-rate laser ranges. Nominal and low-μ are one trial each.

```sh
python -m pip install rosbags==0.10.11 mcap==1.3.0
python benchmark/ridgeback_cadence_limits.py \
  --nominal nominal.zip --low-mu low-mu.zip --output cadence.json
```

## Controlled comparisons

The frozen 0.02 m/s / three consecutive same-sign votes, wheel integration,
and replay clock are unchanged. Each clock emission counts at most once per
pair. First, replay actual RF2O measurements; then replace only the measured
base lateral displacement with the evaluator's Gazebo model-pose reference
at the exact same pair endpoints. Next, fill in previously skipped intervals
on the 100 ms decimated grid, and finally repeat at the contiguous 24/26 ms
native header intervals. Native-contact labels are used only to score alarm
emissions, not to select intervals or compute votes. No pose reference enters
a sensor estimator or the actual RF2O replay.

The event is an **emission during** the native-positive episode, not merely
overlap of the alarm's measurement support with an episode. The archive clock
adds at most 2 ms in low-μ and 10 ms in nominal for existing RF2O emissions
(#140 report); this is replay timing, not measured live transport latency.

| Per scanner | Low-μ episodes detected during (out of 4) | Low-μ outside-episode alarm emissions | Nominal alarm emissions |
| --- | ---: | ---: | ---: |
| Actual sparse RF2O (100 ms support every 200 ms) | 0 | 0 | 0 |
| Pose reference on identical sparse support | 0 | 0 | 0 |
| Pose reference on contiguous decimated 100 ms support | 0 | 2 | 0 |
| Pose reference on contiguous native support | 2 | 12 | 1 |

Both native-grid hits were the 150 ms episodes (first alarm +46 ms each;
five on-episode alarm emissions each). Neither 36 ms nor 48 ms episode reached
three same-sign votes before the episode ended. At the sparse cadence neither
150 ms episode contained even one pair emission; the 48 ms episode contained
one; the 36 ms episode contained none. The two contiguous 100 ms alarms were
outside the positive episodes. Each source is evaluated separately; their
matching timings and shared pose reference do not make these independent trials.

The sparse miss occurs even without RF2O estimation error on these captures.
This does not show RF2O error is absent or real native-rate scan registration
would recover the long events. More frequent votes alter the effective dwell
time, also exposing out-of-episode crossings: these include possible
wheel-to-body motion disagreement without a positive driven-contact label,
not necessarily false physical wheel signals. The pose reference interpolates
between capture model-pose samples (40 ms maximum bracket), so it is not exact
fresh pose truth on each native emission. As in #140, the model pose is treated
as base_link; this convention is not independently verified here.

No new capture, RF2O retune, production/default/TF change, hardware test, or
accuracy improvement claim. A next performance experiment would first run
sensor-only native-rate matching at the same endpoints, then validate on new
paired runs including sustained lateral slip and nominal command edges.
