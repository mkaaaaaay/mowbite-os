# A drive command for mowbite_safety (S2), which alone writes hw/cmd_vel; the logic tags each with its source.
# The logic stops the mower: passes always and ends the drive of the source that moves.
uint8 SOURCE_STOP=0
# Remote control, only while an area is recorded.
uint8 SOURCE_TELEOP=1
# The follower in the map frame (follower/cmd_vel): mowing, transit, drive_to, undocking and docking.
uint8 SOURCE_FOLLOWER=2
# The calibration drive (mowbite_calibration), forward only.
uint8 SOURCE_CALIBRATION=3
# The follower in the station frame (follower/dock_cmd_vel): docking by the dock marker, near the station only.
uint8 SOURCE_DOCK=4
# A step of the setup program that moves the wheels (setup/cmd_vel, setup/motion).
uint8 SOURCE_SETUP=5
# The alignment drive of the logic: straight forwards while the heading is not known yet, at most ALIGN_MAX_LINEAR m/s,
# ALIGN_DISTANCE m from where it began and ALIGN_MAX_MOVE s; S2 checks its circle (mowbite_safety/safety_filter.h).
uint8 SOURCE_ALIGN=6
float64 ALIGN_MAX_LINEAR=0.2
float64 ALIGN_DISTANCE=1.0
float64 ALIGN_MAX_MOVE=5.3
# m around that the circle of the alignment keeps from the edges and obstacles beyond the body and ALIGN_DISTANCE; at
# ALIGN_MAX_LINEAR the mower does not leave it within ALIGN_MAX_MOVE, even where the position stands still or jumps
# under way.
float64 ALIGN_MARGIN=0.2
uint8 source
geometry_msgs/Twist twist
