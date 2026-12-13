# Moving contact-loss replay, one Gazebo pair
Exact capture `7df1824fe22c8d68d8b3b848eeb20fe8743cbdb7`,
[run 49094180416](https://github.com/ARDev1161/odom_benchmark/actions/runs/49094180416).
Each cold replay sees only timed IMU and the unchanged contact FK, with
the same libodom pin as the standing study. Neither the force, clearance
nor truth enters the filter. Score only contiguous valid spans, anchor
each span at its first supported output; do not bridge the airborne gap
or treat differing wall-clock grids as common samples.

`python3 robots/hexapod/moving_core.py CONTROL.zip PULSE.zip OUT --exe build-replay/clearpath_replay`

All outer artifact digests, zip CRCs and inner hashes are checked, and
the archived FK is reproduced before building sensor-only CSV. Omit
`--exe` only to verify the capture and FK; that does not run libodom.
Near force onset the arms travelled 2.31 and 2.30 cm in their measured
pre-windows. In the pulse arm all pads were clear of the ground for
325 ms and none of 16 matched FK ticks had a velocity, versus 16/16
in the control. FK returned 6 ms after observed recontact. This alone
does not establish when either core starts publishing a valid pose.
