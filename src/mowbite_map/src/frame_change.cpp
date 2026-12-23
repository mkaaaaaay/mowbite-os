#include "mowbite_map/frame_change.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace mowbite_map {

namespace {

// First eccentricity squared.
constexpr double kE2 = mowbite_gnss::kFlattening * (2.0 - mowbite_gnss::kFlattening);
constexpr double kDegToRad = M_PI / 180.0;

// Edges as the recorder leaves them (RecorderConfig min_point_distance and kMaxDrivenEdge of mowbite_logic), with room
// for the rounding of a map file.
constexpr double kMinRecordedEdge = 0.099;
constexpr double kMaxRecordedEdge = 0.301;
// The edge from the last point back to the first and the one a cut-off tail leaves.
constexpr size_t kOddEdges = 2;

// The direction of a docking station counts by where it puts a point this far in front of it.
constexpr double kDockReachM = 1.0;

double Distance(const Point& a, const Point& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

Point Ahead(const Point& from, double heading) {
  return {from.x + kDockReachM * std::cos(heading), from.y + kDockReachM * std::sin(heading)};
}

double DockMoved(const FrameChange& change, const DockingStation& dock) {
  const Point to = change.ToGrid(dock.position);
  return std::max(Distance(dock.position, to), Distance(Ahead(dock.position, dock.heading),
                                                        Ahead(to, change.ToGridAngle(dock.heading))));
}

bool Drawn(const Area& area) {
  const auto drawn = area.other_properties.find("drawn");
  return drawn != area.other_properties.end() && *drawn == true;
}

bool HasRecordedBody(const Area& area) {
  const auto body = area.other_properties.find("recorded_body");
  return body != area.other_properties.end() && body->is_object();
}

}  // namespace

FrameChange::FrameChange(const Datum& datum)
    : grid_(datum),
      sin_lat_(std::sin(datum.lat * kDegToRad)),
      cos_lat_(std::cos(datum.lat * kDegToRad)),
      sin_lon_(std::sin(datum.lon * kDegToRad)),
      cos_lon_(std::cos(datum.lon * kDegToRad)) {
  const double n = mowbite_gnss::kSemiMajorAxis / std::sqrt(1.0 - kE2 * sin_lat_ * sin_lat_);
  x_ = (n + datum.height) * cos_lat_ * cos_lon_;
  y_ = (n + datum.height) * cos_lat_ * sin_lon_;
  z_ = (n * (1.0 - kE2) + datum.height) * sin_lat_;
}

Point FrameChange::ToGrid(const Point& tangent) const {
  // From the centre of the earth, then to latitude and longitude.
  const double x = x_ - sin_lon_ * tangent.x - sin_lat_ * cos_lon_ * tangent.y;
  const double y = y_ + cos_lon_ * tangent.x - sin_lat_ * sin_lon_ * tangent.y;
  const double z = z_ + cos_lat_ * tangent.y;
  const double p = std::hypot(x, y);
  double lat = std::atan2(z, p * (1.0 - kE2));
  // Fixed point on the latitude; five rounds settle it far below a millimetre near the surface.
  for (int i = 0; i < 5; ++i) {
    const double s = std::sin(lat);
    const double n = mowbite_gnss::kSemiMajorAxis / std::sqrt(1.0 - kE2 * s * s);
    const double height = p / std::cos(lat) - n;
    lat = std::atan2(z, p * (1.0 - kE2 * n / (n + height)));
  }
  const mowbite_gnss::Enu grid = grid_.ToMap(lat / kDegToRad, std::atan2(y, x) / kDegToRad, 0.0);
  return {grid.east, grid.north};
}

MovedOutline Moved(const FrameChange& change, const std::vector<Point>& outline) {
  MovedOutline moved;
  moved.points.reserve(outline.size());
  for (const Point& p : outline) {
    // All digits of a double would double the size of the map.
    const Point grid = change.ToGrid(p);
    moved.points.push_back({std::round(grid.x * 1e4) / 1e4, std::round(grid.y * 1e4) / 1e4});
    moved.moved_m = std::max(moved.moved_m, Distance(p, moved.points.back()));
  }
  return moved;
}

void TurnAngles(const FrameChange& change, json* object) {
  if (!object->is_object()) return;
  for (const char* key : {"angle", "angle_min", "angle_max"}) {
    const auto angle = object->find(key);
    if (angle != object->end() && angle->is_number()) *angle = change.ToGridAngle(angle->get<double>());
  }
}

void TakeToGrid(const FrameChange& change, Area* area) {
  area->outline = Moved(change, area->outline).points;
  if (area->angle) area->angle = change.ToGridAngle(*area->angle);
  TurnAngles(change, &area->other_properties);
  // A map from OpenMower may have them only there.
  const auto planner = area->other_properties.find("planner");
  if (planner != area->other_properties.end()) TurnAngles(change, &*planner);
  area->frame_open.reset();
}

void TakeToGrid(const FrameChange& change, DockingStation* dock) {
  dock->position = change.ToGrid(dock->position);
  dock->heading = change.ToGridAngle(dock->heading);
  dock->frame_open.reset();
}

void OpenFrame(const FrameChange& change, const std::string& hint, Area* area) {
  MovedOutline moved = Moved(change, area->outline);
  area->frame_open = AreaFrameOpen{moved.moved_m, hint, std::move(moved.points)};
}

void OpenFrame(const FrameChange& change, DockingStation* dock) {
  dock->frame_open =
      DockFrameOpen{DockMoved(change, *dock), change.ToGrid(dock->position), change.ToGridAngle(dock->heading)};
}

bool AsRecorded(const Area& area) {
  if (Drawn(area) || !HasRecordedBody(area)) return false;
  size_t odd = 0;
  for (size_t i = 0; i + 1 < area.outline.size(); ++i) {
    const double edge = Distance(area.outline[i], area.outline[i + 1]);
    if (edge < kMinRecordedEdge || edge > kMaxRecordedEdge) ++odd;
  }
  // A few points close together are no drive.
  return odd <= kOddEdges && area.outline.size() > 4 * kOddEdges;
}

void ChangeFrame(const FrameChange& change, bool as_grid, bool from_openmower, MapData* map) {
  if (as_grid) return;
  for (Area& area : map->areas) {
    const bool recorded = HasRecordedBody(area) && !Drawn(area);
    const bool idle = area.type == "decor" || area.type == "draft";
    if (AsRecorded(area) || (idle && recorded) || Moved(change, area.outline).moved_m <= kSameFrameM) {
      TakeToGrid(change, &area);
    } else if (!idle) {
      OpenFrame(change, recorded ? "driven" : Drawn(area) || from_openmower ? "drawn" : "", &area);
    }
  }
  for (DockingStation& dock : map->docking_stations) {
    if (DockMoved(change, dock) <= kSameFrameM) {
      TakeToGrid(change, &dock);
    } else {
      OpenFrame(change, &dock);
    }
  }
}

void OpenAll(MapData* map) {
  for (Area& area : map->areas) {
    if (area.type != "decor" && area.type != "draft") area.frame_open = AreaFrameOpen{};
  }
  for (DockingStation& dock : map->docking_stations) dock.frame_open = DockFrameOpen{};
}

}  // namespace mowbite_map
