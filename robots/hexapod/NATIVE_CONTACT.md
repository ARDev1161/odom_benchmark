# M11 Hexapod native foot–floor evidence

The draft is stacked on the verified #85 headless capture. Its CI instruments only
the disposable pinned upstream checkout: the six stock spherical pads and Contact
sensors are unchanged, while the configured bridge topics are copied into the
Gazebo Harmonic Contact system's nested topic field. The upstream repository is
not changed. No estimator is run. Simulator truth remains separate and supports
only the pre-existing locomotion gate.

`contacts.jsonl` records raw named collision pairs and point counts.
`positive_contacts_causal.jsonl` contains only actual contact points between the
specified foot pad and the static plane; each event keeps causal ages for measured
joint and IMU streams (latest timestamp at or before the event, up to 35 ms).
The capture gate requires six feet throughout the scenario as a whole, with at
least 20 forward-phase positive messages and at least 90% pairing per foot.
Stand, turn and stop are reported separately without a prescribed contact pattern.
No contact does not imply swing. A positive collision does not imply load,
stationarity, or no slip. The gate is not odometry validation.

To rerun in the known Jazzy/Gazebo environment, follow the named workflow setup
and run `M11_HEXAPOD_CONTACT_AUDIT=1 bash robots/hexapod/run_headless_smoke.sh hexapod-upstream hexapod-results`.
