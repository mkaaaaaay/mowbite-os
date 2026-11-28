# gps/quality: one solution of the GNSS receiver for its antenna, with or without a datum. The setup judges the
# receiver by it and measures the datum of the garden from it (map/set_datum). header.stamp is when the driver read it.
std_msgs/Header header
# As in GnssFix.
uint32 receiver_time_ms
# As in GnssFix: NONE=0 SINGLE=1 DGPS=2 RTK_FLOAT=3 RTK_FIXED=4 DEAD_RECKONING=5; RTK_FIXED only with fresh corrections
# from the expected source.
uint8 solution
# Expected horizontal error, m, as in GnssFix.
float32 accuracy

# Degrees WGS84.
float64 latitude
float64 longitude
# m above the WGS84 ellipsoid, the height datum_height means; above mean sea level where the receiver tells no geoid
# (xCore board). A datum taken from it has the same height, so the frame fits the poses.
float64 height
# Satellites in the solution; 0 when the receiver does not say.
uint8 satellites
