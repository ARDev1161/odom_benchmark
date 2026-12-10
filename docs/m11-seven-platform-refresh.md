# M11 seven-platform refresh (experimental, do not merge)

Core baseline `6f95b781b6ea9c71e8f0db357ae7f8edc9723d35`; candidate `db342075f18622782e7d81c15d06bf6eef229229`, ROS wrapper `a8c5ec5fa2b19b3f98d6817b20ecaefe2b8d8e00`. Separate workflows reproduce the previously fragmented trial from one isolated branch. Fresh CI replays do **not** imply fresh recordings. Compare accuracy on common valid timestamps and quantify independent coverage and gaps; never count a green single-source smoke as fused odometry acceptance.

| Robot | Replay input | Scope | Previous A/B run |
|---|---|---|---:|
| Waffle Pi | 46494636972 + 46782690487 | wheel/IMU/flow masks on cross_loop and terrain_loop, camera outage controls | 48110247134 |
| Jackal | 46711209339, seed 0 | selected Clearpath multisource routes and masks | 48110247320 |
| Ridgeback | 46711209339, seed 0 | selected Clearpath multisource routes and masks | 48110247320 |
| X500 | 46516848649, two recorded flights | IMU only, no fixes/dropout/no-input controls; historical support too sparse for flight accuracy acceptance | 48110247205 |
| Go2 | 48123938584 | raw IMU SE3 replay; joints recorded but unused | 48125241115 |
| WF_TRON1A | 48112158451 | raw IMU SE3 replay; after an IMU gap, replay expects invalidity because no new position anchor is available | 48124287646 |
| Hexapod | 48124204293 | raw IMU propagation only; substantial drift is uncorrected by design, joints not fused | 48127727117 |

The headless Go2, TRON1 and Hexapod jobs issue fresh motion, record simulator observations and retain evaluator truth separately. They are deliberately independent of the first fixed-input A/B refresh. To compare on fresh data, inspect fresh capture gates, pin artifact IDs/digests and rerun both core revisions with each shared input; report a new capture separately from a replay. Do not retrofit GNSS/true contacts or pose truth into estimator inputs to improve coverage.

Next evidence: investigate X500 interval validity at raw-export→events→fusion boundaries and verify whether the (likely sparse) valid set follows replay timing/admission rather than accepting tiny common-support ATE. Collect per-route nominal/dropout coverage, maximum gaps and reason counts before changing the estimator. For Go2/TRON1/hexapod, model joint data alone is not a validated support measurement; an independently measured/contact-kinematics source is needed before claiming bounded open-loop drift or recovery. Keep BeerBot/Nav2 and hardware unchanged.
