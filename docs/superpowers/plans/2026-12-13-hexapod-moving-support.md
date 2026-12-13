# Moving support interruption
Capture a new matched Gazebo pair on the pinned holdout route. Schedule the unchanged 100 ms pulse 2 s into reverse rather than during stand; both arms log the same schedule relative to phase start. Default remains stand.
1. Test the phase schedule and require measured planar motion before each pulse, using evaluator-only truth.
2. Run the same native contact/clearance gate and unchanged sensor-only FK on both arms. Keep input logs and control/pulse reports. No digital dropout.
3. Only if those checks pass, replay the exact archives at pinned libodom and score on matched valid spans without bridging invalid ticks.
