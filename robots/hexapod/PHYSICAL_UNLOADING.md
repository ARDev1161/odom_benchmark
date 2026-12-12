# M11 Hexapod physical support interruption

This paired fixture exercises the original pin `b146f84d58123caabfcea8fe2a5e2a353acc33de` with the same flat ground, gait commands, recorder, and contacts in both arms. After normal readiness, the recorder schedules a time 0.8 s into stand. Only the pulse arm applies a 20 m/s² equivalent upward force at each simulated link's center of mass, for 100 ms, via Gazebo's one-step wrench. It changes neither pose, contact messages, joint streams nor IMU messages. Neither dataset uses a post-FK digital mask. The control logs the same schedule but supplies no wrench.

The evaluator requires a comparable positively supported pre-window, then checks all six unchanged 13 mm sphere pads above a 3 mm ground margin simultaneously and no positive native floor contact. It scores the *observed* longest certified separation and the next positive floor contact, not the force duration or silence alone. Incomplete native samples fail evaluation. These are simulator observations, not force estimation or any hardware claim.

The unchanged FK estimator receives only its original joint/IMU and native per-foot contact messages through ROS; it cannot read the wrench, sphere height or evaluator output. The paired analyzer reports actual FK outputs and availability in the untouched pre-window and the observed separation interval, and first FK output after native recontact. Local EKF/UKF trajectory coverage is not implied by an FK output. This is a matched standing perturbation, not a controlled walking-surface comparison.

Reproduce the final analysis on same-run artifacts:

```sh
python3 robots/hexapod/physical_unloading.py hexapod-support-control hexapod-support-pulse
```
