# Hexapod: pose validity versus new contact evidence

Offline output audit only. The exact libodom db342075… EKF and UKF
outputs, estimator inputs, ROS parameters and defaults are unchanged.
"Fresh" in this note means an admitted contact-FK event at the same
**20 ms replay timestamp**, not proof of physical contact on a real robot.
Compare the independent standing and reverse-walking pulses with their own
matched control runs.

Both backends agree on the following availability/age metrics:

| Paired Gazebo replay | Core valid | Core valid + same-tick FK contact | Core valid while unsupported | With same-tick FK | Recovery after probe recontact |
|---|---:|---:|---:|---:|---:|
| Stand, no pulse | 46/46 | 46/46 | not airborne | not airborne | — |
| Stand, pulse | 33/46 | 30/46 | 3/16 | 0/16 | 10 ms, unchanged |
| Reverse, no pulse | 45/45 | 45/45 | not airborne | not airborne | — |
| Reverse, pulse | 32/45 | 29/45 | 3/16 | 0/16 | 6 ms, unchanged |

Both pulses contain exactly three core-valid airborne outputs using an
admitted FK sample aged **20, 40 and 60 ms**. Their estimate age is
zero because the core continues updating on its grid; that is not the
age of the contact observation. The absence of a fresh FK event reports
missing current evidence, not a proof that all feet are airborne. No
coverage losses in the two short controls don't validate a same-tick rule
for live asynchronous ROS, gait transitions, delayed messages, or paths
where other sensors provide physical x/y evidence. Keep the existing
core validity semantics and evaluate a separate contact-evidence status
on independent asynchronous and ordinary-gait datasets next.

## Reproduce

Download the **raw** Actions artifact ZIPs, without extracting and
repacking them: [moving core artifact](https://github.com/ARDev1161/odom_benchmark/actions/runs/49105358765)
(ID 16672388317) and [standing core artifact](https://github.com/ARDev1161/odom_benchmark/actions/runs/48927051537)
(ID 16595738504). Then:

```sh
python3 robots/hexapod/contact_freshness_audit.py /path/to/moving.zip /path/to/standing.zip > /tmp/hexapod-freshness.json
cmp /tmp/hexapod-freshness.json robots/hexapod/contact_freshness_audit.json
```

The procedure checks both complete ZIP SHA-256s and CRC, exact core
pin, sensor CSV digests, that every FK event was admitted, and exact replay
clock/valid counts and recovery times. The age calculation sees no
future event. The simulator physical probes are used only to score the
already recorded availability. Two executions reproduced the committed
JSON exactly. No hardware, threshold, or untested accuracy claim.
