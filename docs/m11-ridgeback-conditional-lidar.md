# Ridgeback: stream one lidar continuously and wake the other?

This is an optimistic scheduling replay over previously verified office
seed-73 nominal and low-friction Gazebo lidar pairs, not a live compute
benchmark or new physics run. Three-vote detector and RF2O inputs unchanged.

## Frozen protocol

Offline scheduling overlay on the exact independently recorded Ridgeback
office seed73 nominal and low-mu archives and the published RF2O native
producer results, both disjoint phases. Do not regenerate sensor readings.
Compare always-on dual, one primary always-on with secondary sleeping,
and one primary with secondary allowed only when (a) an already emitted
primary native RF2O/wheel residual exceeds the frozen magnitude threshold,
and (b) secondary acquisition starts strictly after that primary report
and before 200 ms has elapsed since it. Start with no history, run
first 2 s of stationary lead-in to warm comparison. Secondary misses
remain unavailable and reset its normal three-consecutive same-sign
vote, never silently clear, never re-fit earlier windows. Run both
primary choices and both native disjoint phases legibly. Compare count
of pair solver work, per-scanner liveness and any-either alarm, and
same-sign dual cross-check within 100 ms, after each new alarm emission.
Primary input/clock/fit/threshold unchanged. Report first alarm during
true contact episodes, delayed and nominal false emissions separately.
No fixture labels, truth or future data in scheduling. Sensor stamps
are an optimistic receipt lower bound (zero measured compute/transport
latency in model); stamp-only schedule does not prove deadlines, actual
CPU or hardware. A subset of archived solver results represents scheduling
only, not an actual load benchmark or an estimator/robot/ROS change.

## Result

| Surface | Always-on attempted pairs / phase | Triggered attempted pairs (both phases/primary roles) |
|---|---:|---:|
| Nominal | 399 | 209–211 |
| Low μ | 398 | 214–219 |

Conditional scheduling saves **45.0–47.6% of attempted registrations**, but
does not preserve redundant detection. Always-on dual same-sign confirmation
finds both 150 ms physical episodes on both native phases, at 106–146 ms.
With either scanner primary on phase 0, it confirms neither in time; on
phase 1, front-primary confirms twice (one 40 ms later), rear-primary once.
That is 3/8 timely joint confirmations in the four paired comparisons,
versus 8/8 for always-on dual. The 36 and 42 ms episodes are missed by
all modes. With an either-scanner rule, always-on dual and conditional
both catch the two long episodes in each phase/role; primary-only does
too on this tape. In rear-primary phase 1, the first either-scanner
alarm is 40 ms later with conditional scheduling. The triggering scheme
adds no nominal alarms over always-on, but does not eliminate delayed
alarms on low-μ (2–4 dual alarm emissions outside episodes);
those include overdue confirmations, not necessarily false positives.

The secondary must start an eligible interval **after** the primary
vote, then get three matching votes of its own. On short events, that
can miss the overlap even at zero modeled compute/transport delay.
This result supports leaving both sensors awake when real-time
independent confirmation is a requirement, not enabling a fallback or
claiming a hardware detection result.

## Reproduce

Raw archives: [nominal 16630336088](https://github.com/ARDev1161/odom_benchmark/actions/runs/49005419500/artifacts/16630336088),
[low μ 16630426062](https://github.com/ARDev1161/odom_benchmark/actions/runs/49005419500/artifacts/16630426062).
Exact RF2O producer results come from [49129590226](https://github.com/ARDev1161/odom_benchmark/actions/runs/49129590226):
nominal 16682064753 and low μ 16683025556. CRC, artifact digests, inner
manifest, benchmark and RF2O revisions, recording and mounts are checked.
At runtime the replay only reads archived measurements; contact labels
are loaded for scoring after predictions have been frozen.

```sh
python3 benchmark/conditional_ridgeback.py nominal nominal.zip native-nominal.zip nominal-a
python3 benchmark/conditional_ridgeback.py low_mu low_mu.zip native-low_mu.zip low-mu-a
```

Repeat-exact report SHA-256: nominal `8bdf858f381c45c626668f6f811a71f1783ed9e893237fa6f52d79a5d959863e`; low μ `683cde7f3aa6a756ffcd81887f7dcecaf20124c10bf50e742f09a8cce3903e86`.
