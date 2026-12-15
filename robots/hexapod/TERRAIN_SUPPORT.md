# Matched hexapod recess fixture (simulation only)

The 6 m/s² body-force experiment reduced floor load without qualifying
clearance. This fresh fixture changes terrain instead of body acceleration.
Both arms use the same five stationary boxes replacing the original plane,
same stock route, nominal surfaces and zero applied pulse. Only the centre
rectangle x=[0.23,0.47], y=[0.22,0.58] is lowered by 45 mm in the recess arm.
Its location was chosen from the archived flat clockwise-arc foot positions
before capturing either arm. Flat is a matched tessellated placebo: edges
remain in equivalent places. Do not score an unconstrained fit to the result.

Fixed phase-relative window 1.7–2.4 s into the clockwise arc. An event needs
the same foot loaded in the matched flat frame and reporting no contact in
the recess frame, with the ball centred at least one radius from the recess
boundary and bottom >3 mm above the lower top. Both arms need another positive
foot load (at least 1 N); missing data is unknown. Require 20 consecutive 1 ms
observations on the same foot, full native paired coverage and both arms
travelling ≥1 cm. The result can be false despite green CI and is not global
odometry acceptance or physical hardware evidence.

Native observer/ROS capture enumerate exactly the five named floor
collisions only with M11_HEXAPOD_TERRAIN=1. The unchanged stock FK gets
only sensor observations; Gazebo truth and native sole height go only
to the independent checker. No default, physical robot or controller
change. The control schedule is generated purely for capture compatibility
and both archives must record zero applied force.
