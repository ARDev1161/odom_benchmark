# Passive IMU impact review

Run the standalone benchmark with Python 3.10+:

```sh
python benchmark/imu_impact.py --synthetic
python -m unittest discover -s benchmark -p test_imu_impact.py
python benchmark/imu_impact.py --recording samples.json
```

A recording is JSON with `frame: "base_link"`, `imu` rows
`{"t": 0.005, "force": [0,0,9.80665], "gravity": [0,0,-9.80665], "clipped": false}`,
and optional `wheels` rows `{"t": 0.008, "vx": 0.0}`. Times are acquisition
timestamps in the same clock (seconds), forces/gravity are in m/s²,
wheel speed in m/s. The caller must establish the rotation and sign
independently, and mark unknown gravity as null, not assume level.
The implementation uses common axes over the short event; it does not
correct rapid body rotation, gravity-estimation transients, or lever-arm
acceleration from an off-centre sensor. Mark suspect input accordingly.
Unknown clipping does not produce a confident event.

The detector compares 3D transient motion with wheel motion before and
after the event. A stationary push does not need moving wheels.
A vertical-dominant impulse is labelled terrain, not necessarily an
identified bump or hole. A mixed event stays uncertain. A sustained
deceleration agreeing with wheels can be flagged as braking; that
agreement is not proof of cause. Clipping, gaps, and absent wheel
context qualify or withhold a result. Output time is when the required
samples are present, not a system response time measured on a robot.

Delta-v points in the direction of velocity change, **not** toward
the contact point; it is not force, calibrated impulse, or a safety stop.
An IMU cannot reliably detect a sustained push without acceleration.
The thresholds are synthetic fixture values, not deployable defaults.

## Verification and limits

Eight ideal 200 Hz scripted cases (three impacts including stationary
push, bump, pothole, mixed curb, braking, and steady motion). Both modes
detect three impacts; IMU-only calls the example brake an impact and
IMU+wheel does not. Neither confidently classifies the mixed curb.
Synthetic event availability is up to 80 ms from onset; perfectly aligned
fixture vectors give 0° error. These are unit/smoke checks, not physics
simulation, robot accuracy or credible precision claims. Verify on
unseen simulator recordings with independently labelled contacts,
multiple regimes of braking, tilt, clipping and wheel skid before
considering a passive robot replay. No ROS or live robot integration yet.
