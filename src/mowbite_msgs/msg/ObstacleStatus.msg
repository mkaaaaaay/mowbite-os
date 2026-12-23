# obstacles/status at 10 Hz: what the sensors of the platform see around the mower. Older than 1 s counts as without
# sight. With obstacle_mode stop the logic holds the mower for tracks in the stop zone.
#
# obstacles/local_status is the same while the localization does not know the heading, with obstacle sources only: its
# tracks (with ids of their own) and zones count from the mower as well, in the frame "local", which follows its motion
# and has nothing to do with the map. For the alignment and the way off a station by the wheels; nothing of it reaches
# the list of obstacles.
std_msgs/Header header

# Every sensor of obstacle_sources sees; else reason (of Obstacles.msg, NO_SIGNAL for a sensor without messages,
# NO_POSE for frames that cannot be put into the map: no pose or no heading of the localization at their time) and the
# source it is of. True without obstacle sources.
bool sight
string reason
string source
# The same for the sources of obstacle_watch_sources (true without one); a source not asked has no sight.
bool watch_sight
string watch_reason
string watch_source

# A confirmed track lies in a stop zone ahead: the id and kind of the nearest; 0 and empty without one.
bool stop
uint32 stop_id
string stop_kind
# A confirmed person or animal lies in the zone to go slow, or within the last second a sensor saw one without a place
# or one with a low score in a zone; with obstacle_mode stop the logic then lets the mower go slow.
bool slow

ObstacleTrack[] tracks
