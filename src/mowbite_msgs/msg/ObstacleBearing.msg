# A person or an animal a sensor of the platform sees without being able to compute its place: the directions between
# which it lies, seen from view_x, view_y of the message in base_link (rad, counter-clockwise from x of base_link, as
# view_angle_left and view_angle_right). It is no obstacle and stops nothing; while a sensor sees one, the mower goes
# slow (slow of ObstacleStatus.msg).

# KIND_PERSON or KIND_ANIMAL of Obstacle.
string kind
float32 angle_left
float32 angle_right
