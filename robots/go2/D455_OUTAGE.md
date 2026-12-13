# Go2 D455 capture and outage policy
Use independent Gazebo rendered geometry, unchanged CHAMP physics, cameras and route
eligibility from #156. On the sealed native tape, delete only camera frames
for two fixed 0.50 s windows in the first turn and second strafe (4.10–4.60 s,
5.85–6.35 s from capture-start clock). Compare complete native pairs, ungated
adjacency after dropout, and a 150 ms sensor-stamp maximum interval (nominal
~83 ms; not a fit-confidence threshold). A gap resets the previous-frame
anchor to the first returned frame; never emit a synthetic zero or bridge it.
Both short-pair arms use the unchanged D455 forward/reverse fit. Require strict
sample monotonicity and observed removed frames before interpreting outage.
Freeze pair emits first, then evaluate timing, reference-bracketed planar
errors on identical pairs, and any admitted long pairs separately. CPU/GPU
and real-time latency are not estimated from sensor stamps. No change to
libodom, pose/control, TF, Nav2, hardware, defaults, or #156.
