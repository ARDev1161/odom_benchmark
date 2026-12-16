# Matched hexapod recess fixture (simulation only)

The 6 m/s² body-force experiment reduced floor load without qualifying
clearance. This fresh fixture changes terrain instead of body acceleration.
Both arms use the same five stationary boxes replacing the original plane,
same stock route, nominal surfaces and zero applied pulse. Only the centre
rectangle x=[-0.27,-0.19], y=[0.30,0.38] is lowered by 45 mm in the recess arm.
The prior wider patch affected at least two feet and the clockwise-arc
translation fell to 83.8 mm; the capture correctly failed the 100 mm gate.
This 80 × 80 mm follow-up was frozen before capturing either new arm, using
only the verified prior *flat* artifact 16943768355. The original nominal
track predicts a loaded leg_r1 inside the clearance margin for 79 consecutive
milliseconds within the scoring window. No other nominal foot enters the
19 mm expansion before the arc ends. These are design inputs, not new Gazebo
results. Run `design_narrow_recess.py PATH_TO_PRIOR_FLAT_CAPTURE` to regenerate
`narrow_recess_design.json`. Flat is a matched tessellated placebo: edges
remain in equivalent places. Keep the 100 mm whole-arc capture gate and the
existing partial scoring criteria; do not relabel ineligible captures.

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

#### Different-foot edge-margin holdout

The new geometry is an independently captured holdout targeting right rear
(`leg_r3`), not the previously exercised right front. Selection uses only
the archived pre-recess flat arm at commit `975449afb0`, not the failed
recess contact traces. Verify the archived flat manifest, then run
`python3 robots/hexapod/design_edge_holdout.py <verified-flat-dir>`
(NumPy). The emitted JSON must equal `edge_holdout_design.json`.

The chosen 100x100 mm rectangle gives 61 consecutive flat milliseconds
with load on the target and another supported foot inside the 22 mm center
margin, and no crossings within the edge band at less than 3 mm nominal
clearance in the frozen 1.7–2.4 s window. The previous geometry has 514
such low edge-band milliseconds on the flat tape. This is solely a design
screen; altered motion in the recessed arm can still hit a side. No
physical acceptance criterion or stock contact-odometry path changes.
