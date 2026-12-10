# Go2 native contact evidence (Gazebo only)

The optional hosted-CI fixture enables Gazebo's Contact system and adds one
sensor to each **existing** physical spherical foot collision in the converted
SDF. It does not add collision geometry, change fixed-joint lumping, or use
CHAMP's commanded contact state. The original URDF still feeds the state
publisher and controller. There is no real-robot use path in the wrapper.

Four raw sensor topics are captured separately from the existing raw IMU,
measured joints, and evaluation-only truth. The report checks physical
foot-to-ground collision names and point counts, then pairs each positive event
with a preceding joint and IMU stamp on the same simulation clock (<=35 ms).
Native contact messages only establish positive contact. Silence must not be
interpreted as swing: it can also be delay or packet loss. A reported wrench
field is not a validated or calibrated load. This is not a contact odometer,
or a ROS driver for real Unitree foot force.

Before any estimate is added, verify extrinsics and joint/IMU synchronization,
validate contact confidence and slip rejection under independently measured
conditions, and establish the comparable native real-device foot-force channel.
Ground truth and simulated contact observations here are evaluation-only;
do not use them as replacements for hardware inputs.
