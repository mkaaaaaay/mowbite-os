// The frame maps had before system.info map_frame "utm": x and y in the plane tangent to the earth at the datum, y to
// true north. FrameChange takes a place or direction of that plane into the grid of mowbite_gnss::LocalFrame.
#pragma once

#include <string>
#include <vector>

#include "mowbite_map/datum.h"
#include "mowbite_map/map_model.h"

namespace mowbite_map {

class FrameChange {
 public:
  explicit FrameChange(const Datum& datum);

  // The same place on the ground in the grid.
  Point ToGrid(const Point& tangent) const;
  // The same direction in the grid, rad counter-clockwise from east.
  double ToGridAngle(double tangent) const {
    return tangent + grid_.convergence();
  }

 private:
  mowbite_gnss::LocalFrame grid_;
  double sin_lat_, cos_lat_, sin_lon_, cos_lon_;
  // The datum from the centre of the earth, m.
  double x_, y_, z_;
};

// How far the change moves the point of the outline it moves most, m; its outline in the grid, to 0.1 mm.
struct MovedOutline {
  double moved_m = 0.0;
  std::vector<Point> points;
};
MovedOutline Moved(const FrameChange& change, const std::vector<Point>& outline);

// The angles over ground of the planner in this object, where they are numbers: angle, angle_min and angle_max.
void TurnAngles(const FrameChange& change, json* object);

// The area as driven: outline, angle and the angles of the planner in the grid, frame_open gone.
void TakeToGrid(const FrameChange& change, Area* area);
void TakeToGrid(const FrameChange& change, DockingStation* dock);
// frame_open worked out anew for the outline or place as it is, with that hint.
void OpenFrame(const FrameChange& change, const std::string& hint, Area* area);
void OpenFrame(const FrameChange& change, DockingStation* dock);

// Whether the outline still has the points of a recording drive: recorded_body, not drawn, and all edges as long as
// the recorder leaves them but the two where the drive began and ended.
bool AsRecorded(const Area& area);

// What becomes of a map of the tangent plane. as_grid: the map lies in the grid already, as OpenMower recorded it.
// Else a part that moves by kSameFrameM at most or is AsRecorded goes to the grid, a decor or draft without a question
// too when it was recorded; the rest gets frame_open for map.frame.confirm. from_openmower: the map began as one of
// OpenMower, so that an area without a recording of its own rather lies in the grid (hint drawn).
constexpr double kSameFrameM = 0.03;
void ChangeFrame(const FrameChange& change, bool as_grid, bool from_openmower, MapData* map);
// frame_open for a whole map without a datum: worked out once one is known.
void OpenAll(MapData* map);

}  // namespace mowbite_map
