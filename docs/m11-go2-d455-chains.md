# Go2 D455: good relative estimates where available, not a continuous path

Replayed the exact previously recorded Gazebo D455 tapes from #151 (straight
walk) and #156 (rendered strafe and turns with varied geometry). Not new
simulation, camera calibration or a hardware measurement. Registration
and admission use unchanged bidirectional matching and observability
criteria from #152/#156. No wheel, joint, IMU or truth is read to produce
increments and break chains. Require the needed axes and reject any pair
spanning more than 150 ms (over two nominal 15 Hz frame periods). No
bridge, fabricated pose or re-localization across a break.

Compare each chain starting at identity with the same reference frames,
independently aligned to that chain's first truth sample in the evaluator.
The full arm composes SE(3), requiring all six accepted axes. The planar
arm only integrates XY and the body rotation-vector Z component in SE(2);
its reference is projected gravity-plane position and forward heading.
It is a separate approximation, not a statement that physical roll/pitch
is zero. Each endpoint and segment is scored on the same common interval
against a zero-motion comparator; these are conditional segment errors,
not error over a complete route or an IMU comparison.

| Capture/arm | Accepted updates | Segments | Longest chain | Longest gap | XY RMS vs zero | Angle RMS vs zero |
|---|---:|---:|---:|---:|---:|---:|
| Straight, planar and full | 0 / 83 | 0 | 0 | 6.933 s | unavailable | unavailable |
| Rendered turns and strafe, planar | 63 / 83 | 16 | 1.067 s | .266 s | .51 vs 4.01 cm | .20 vs 6.37° yaw |
| Rendered turns and strafe, full | 63 / 83 | 16 | 1.067 s | .266 s | .57 vs 3.99 cm | .19 vs 8.28° full orientation |

Time coverage on the rendered holdout was 67.34%. The longest planar
chain had 15 updates and ended at 1.28 cm XY and .38° yaw error.
On the straight tape neither mode ever became observable. Do not bridge
these gaps by trusting unsupported axes. A future replay could test an
independent source across exact gaps with real coverage/error metrics,
not approximate a full trajectory from the conditional scores here.

Both artifact ZIP hashes and ZIP CRC were verified, and the #156 inner
manifest matched all four entries. Archive digests and commands are
recorded in the [replay workflow](../.github/workflows/m11-go2-d455-chains.yml).
Local repeats were byte-identical on NumPy 2.3.5 / SciPy 1.18.1.
Walk report SHA-256
`727bdf8a402cb8f377fce6cf4c2f38d01c20e9bea03a60bf01b4407ffcb2b0f6`;
rendered holdout
`eeb6385cae2583362f9a6042871d9ec3fd2b1eb812641de1e0332a46f601e0bc`.
No ROS, fusion, TF, defaults or hardware changes.
