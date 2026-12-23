# logic/drive_gate at 10 Hz: whether a path of the follower with gate set may move now. Older than gate_timeout of the
# follower counts as no: the logic hangs, and so does its hold for obstacles.
std_msgs/Header header
# False while the logic holds the mower for an obstacle.
bool go
# A person or animal ahead, the sensors ahead blind for 10 s, or the blade labouring in dense grass: at most speed_slow
# of the follower.
bool slow
# The answer to back of the feedback of FollowPath, for a path with ask_back. back: the blade stands and the watch
# sensors look behind the mower, it may go straight back now. on: it does not go back, and the blade has the speed the
# path needs.
bool back
bool on
