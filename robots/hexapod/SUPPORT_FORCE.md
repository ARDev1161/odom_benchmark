# Ground reaction force acquisition (Gazebo, benchmark only)

The opt-in workflow on `test/m11-hexapod-support-force` repeats the existing pinned
moving-gait control and upward-pulse runs. The supplement
`floor_force_world_n` is indexed by the existing ground contact
points. It records ground-on-foot force, not the artificial applied
`force_n`. Missing observations are not zero. A zero with explicit
no-floor-contact is only relative to the one floor modeled here.
Do not use this as a deployment gate or infer support on other surfaces.

The source for frame/sign convention is
[gz-sim8 Physics.cc](https://github.com/gazebosim/gz-sim/blob/91c6c2e3503a3488cf97f35870b0e9f10c4b021f/src/systems/physics/Physics.cc):
contact messages put the queried collision first and publish the
equal/opposite force on the other body. Preserve the raw signed components
and report an unexpected negative vertical sum separately. The local
steady-clock read stamp is measured in PostUpdate, not ROS transport
latency or evidence of a fresh contact publication on its own.

Evaluation order after CI:

1. Check binary capture, artifact manifest, complete six-foot frames,
   coverage and sign of the raw forces.
2. Compare summed vertical force during a supported interval against
   simulated weight, and inspect values around unload/recontact with
   clearance and the existing unmodified FK estimates for scoring only.
3. If the signals are plausible, acquire a separate supported rocking
   control and measure actual transport before proposing a validity
   change. This first pilot does not establish those cases.

The pure Python capture audit can be rerun with
`python3 robots/hexapod/support_force.py material_samples.jsonl`.
