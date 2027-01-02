# hw/obstacles: what one obstacle sensor of the platform sees on the ground, at a fixed rate of at least 4 Hz, also
# when it finds nothing. header.stamp is when the frame was taken, by the host clock; header.frame_id is base_link.
# A sensor that has no message for a while counts as without sight, and so does a message with sight in which a
# number of the view or the place, score, radius or covariance of an obstacle is not finite.
# A source of obstacle_watch_sources sends only while asked: every message on hw/rear_watch_request (std_msgs/Empty,
# reliable, volatile) asks for the next REQUEST_HOLD_S of DockMarker.msg, and who wants it sends one every
# REQUEST_PERIOD_S. While asked it sends at least 2 Hz and counts as without sight after WATCH_STALE_S without a message.
# One that is not set up (NOT_SET_UP) says so unasked as well, at the same rate: the app tells it before the mower goes
# backwards (rear_watch of RobotState.msg).
float32 WATCH_STALE_S=1.25
std_msgs/Header header
# One of obstacle_sources of hw/capabilities, e.g. the camera id "stereo".
string source

# Whether the sensor sees now. Without sight obstacles is empty and tells nothing about the ground.
bool sight
# The names of hw/cameras where they mean the same: NOT_SET_UP also for a missing model, calibration or mount,
# NO_SIGNAL also for frames that stand still. For a source of obstacle_watch_sources NOT_SET_UP lets the mower drive
# backwards without waiting for it: only where such a part is missing. One that is there and fails, as a model that
# does not open, is NO_SIGNAL.
string REASON_NOT_SET_UP=NOT_SET_UP
string REASON_TOO_DARK=TOO_DARK
string REASON_TOO_BRIGHT=TOO_BRIGHT
string REASON_COVERED=COVERED
string REASON_NO_SIGNAL=NO_SIGNAL
string REASON_TOO_HOT=TOO_HOT
string REASON_SELF_TEST=SELF_TEST
string REASON_LOCKED_AFTER_CRASH=LOCKED_AFTER_CRASH
# The sensor rests because the mower only stands (hw/standby_request).
string REASON_STANDBY=STANDBY
# Empty with sight.
string reason
# Why, in a few words for the log ("SoC 81 C").
string detail

# Where the sensor sees the ground, as the platform computes it from its mounting and lens: a sector around the point
# view_x, view_y in base_link, from view_angle_right to view_angle_left (rad, counter-clockwise from x of base_link)
# and from view_range_min to view_range_max away from that point (m). Only what lies inside counts as seen: a place
# outside it is not seen free, whatever obstacles holds.
float32 view_x
float32 view_y
float32 view_angle_left
float32 view_angle_right
float32 view_range_min
float32 view_range_max
# How far from that point the sensor saw the ground in the way of the mower well enough to tell that nothing without a
# class sticks out of it, in this message, at most view_range_max; 0: it did not. An UNKNOWN counts wherever it lies;
# one no longer found is seen free only within this range.
float32 shape_range_max

Obstacle[] obstacles
# Persons and animals the sensor sees without a sure place for them, each by its directions inside the view, at most
# UNPLACED_MAX; empty without sight and for a sensor that does not tell. Something beyond view_range_max is not among
# them, unless it looks so large that it may stand near all the same: on ground that is not flat, or with its feet in
# the grass, its place comes out too far. One with such a doubtful place within the range is in obstacles as well. A
# track in such a direction that could be it is not seen free by this message. A message with more of them, with a
# direction that is not finite or with one outside the view counts as without sight.
uint8 UNPLACED_MAX=16
ObstacleBearing[] unplaced
# Whether the frame shows a person anywhere, also one beyond view_range_max that is in neither list. It holds nothing:
# without photos of persons no photo of about this time is kept.
bool person
