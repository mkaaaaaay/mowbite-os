# logic/dock_hint: where the map puts base_link in the station frame of docking (origin base_link of the docked mower,
# x the way in), for the start of the dock estimate while the marker gives no direction of its own. From the logic
# with each request for the marker (reliable, volatile).

# heading (rad): by the heading of the map and the recorded station.
bool heading_valid
float64 heading
# x, y (m): by the position of the map and the recorded station, only while the map is as accurate as docking needs
# (RTK fixed); position_accuracy (m) is the standard deviation of both together.
bool position_valid
float64 x
float64 y
float32 position_accuracy
