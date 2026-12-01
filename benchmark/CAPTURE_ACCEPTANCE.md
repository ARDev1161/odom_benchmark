# Nominal capture acceptance (M11.02 / M11.04)

Use the provenance sidecars emitted by the independent nominal capture workflow (#46). Extract each artifact in its own directory, preserving its recording tree; do not flatten artifacts or overwrite repeated names.

```bash
python3 benchmark/capture_acceptance.py --root extracted --seeds 5 --seed 1 --output output/seed1.json --require-complete
```

The seed-one target is 48 distinct nominal cells (4 robots × 4 worlds × 3 routes).
Omit `--seed` to audit the planned 240 nominal cells. A partial report is useful
even without `--require-complete`. The strict gate requires complete coverage
and a homogeneous source revision. If the source revision changed, preserve
each run and assess the configuration differences rather than pooling blindly.

The checker verifies the current route catalog/revision, claimed source commit,
CI run identity, recorder pass flag, route identity/completion, recording report
hash, actual bag/truth hashes, X500 IMU continuity, unique cell identity and
identical-bag reuse. It does not authenticate the CI attestation, parse MCAP
messages, verify sensor calibration or certify replay compatibility. Synthetic
fixtures test the integrity checks only. Historical seed-zero artifacts without
provenance sidecars remain unaccepted by this checker; audit separately before
comparing them. No production estimator change.

The route report was not part of the original recorder hash inventory; the
acceptance manifest records its observed hash and validates its identity. This
is not a claim that the route report was signed at acquisition.
