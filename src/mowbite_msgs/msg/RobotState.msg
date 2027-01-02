# bridge/robot_state, once a second from the logic; the bridge sends it on as robot_state/json.
string current_state
string current_sub_state
# IDLE, with a start on its way: announced, or the position on the station is checked for it. For mowbite_safety.
bool starting
# 0..1
float32 battery_percentage
# 0..1, 0 without a recent pose or heading.
float32 gps_percentage
bool emergency
# Bits as in EMERGENCY events, 0 without emergency.
uint32 emergency_reason
# latch_count of the last hw/status: what emergency.reset releases when it gives back the mark of this state.
uint32 latch_count
# STOP was pressed or the mower was lifted in this emergency: released only at home, not from away.
bool emergency_home_only
bool is_charging
bool rain_detected
# The driver of the platform reports (hw/status is recent).
bool hardware
# The blade may turn: commanded on, its motor reports any rpm, or no telemetry tells otherwise.
bool blade_running
# While mowing: the area, the path of its plan and the pose in it; otherwise -1.
int32 current_area
int32 current_path
int32 current_path_index
# While mowing: the pieces of the area left out, in the order of the plan; retry_index: once the plan is done, the pose
# the mower got to along the first one with retry, which is mowed again now; otherwise -1.
LeftOutPiece[] left_out
int32 retry_index
# While mowing: the place of the area in the areas of the job and their number; otherwise -1.
int32 task_index
int32 task_count
# The job of the trip: undocking for it, mowing (MOWING or PAUSED) and the way home after it; otherwise empty.
string job_id
# In PAUSED the code of the reason that holds the mower (an emergency, a fault, the user, an obstacle, then GPS) and
# its kind with OBSTACLE; else empty.
string pause_reason
string pause_kind
# What the mower waits for to go on with the open job by itself (charge, rain or heat) or to go home by itself
# (unattended), empty without; unix s: since when, the earliest start as far as known (else 0) and the latest one.
string waiting_for
int64 waiting_since
int64 waiting_from
int64 waiting_until
# The run it waits to go on with, as run_id of logic/run; empty otherwise.
string waiting_run
# Whether the mower looks where it goes backwards by itself: watching, it waits for the sight of its watch sensors and
# stops for what they see; off, it has them but obstacle_mode is below 2; none, it has none or they are not set up.
# Blind with off and none.
string rear_watch
# awake; resting, the platform rests because the mower only stands (hw/standby_request); waking, it was asked to wake
# and drives once it has.
string standby
# The command from home that runs once the mower is awake; empty without one.
string waking_for
# The mower stands and drives in announced_left s: by itself (schedule, continue or home) or for a command from away
# (remote), and the command it does then; empty and 0 otherwise.
string announced_by
string announced_command
int32 announced_left

# The pose of the mower for the app.
float64 pose_x
float64 pose_y
float64 pose_heading
float32 pos_accuracy
float32 heading_accuracy
bool heading_valid
