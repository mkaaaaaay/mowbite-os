#ifndef MOWBITE_LOGIC_UNDOCKING_H
#define MOWBITE_LOGIC_UNDOCKING_H

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "mowbite_logic/area_recorder.h"

namespace mowbite_logic {

// Leaving the docking station before mowing or a drive starts on it: straight against the way in, out of the hollows
// and guides for its wheels, without steering; forwards with the contacts at the back, else backwards. The values
// here are those of the tests, each platform sets its own.
struct UndockConfig {
  // m along the line (undock_distance of params.set).
  double distance = 0.8;
  // m/s at most forwards, also while the wheels climb out of the hollows; backwards at most the docking speed.
  double speed = 0.15;
  // s the mower may stand while driven, then undocking fails instead of pushing on.
  double stall_time = 2.0;
  // Once the GNSS antenna got course_distance (m) away from where it was at the start, the way it moved may turn at
  // most course_limit (rad) off the line of the station: more means the station is turned or its heading recorded
  // wrong.
  double course_limit = 10.0 * M_PI / 180.0;
  double course_distance = 0.3;
  // m to each side of the line where base_link may be, on top of the drivable areas and the margin of the follower.
  double corridor = 0.1;
  // s the contact with the station may still be reported after the way out (a contact sensor of the board that drops
  // late), then undocking fails.
  double contact_end_time = 5.0;
  // Without RTK fixed on the station the wheels and the gyro lead out (undock_wheel_noise above 0):
  // logic_undock_wheels.cpp.
  bool by_wheels = false;
};

// m of the way out for undocking.start: off the contacts and off the plate of the station, where the wheels need not
// hold it (the Tron stands on the edge of the plate at 0.10 and on the ground from 0.18), near enough to be pushed back
// by hand. Without a heading, as after it was switched on, the mower does not drive back by itself.
constexpr double kLeaveWay = 0.20;

// The frame of a leg: the map (localization/pose) or the station frame (localization/dock_pose, SOURCE_DOCK).
enum class LegFrame : uint8_t { kMap = 0, kDock = 1 };

// The way out, as the follower drives it.
struct UndockPath {
  // From where base_link stands to distance m along the way out, at most 0.1 m apart, all facing the way the mower
  // faces; at least 3.
  std::vector<DockPose> poses;
  // The line, corridor wide to each side and reaching that far behind the start.
  Ring corridor;
  double speed = 0;
  double stall_time = 0;
  // The way out lies behind the mower.
  bool reverse = false;
  // Without steering. The way back steers onto its line as docking does and is done end_tolerance m before its end.
  bool straight = true;
  LegFrame frame = LegFrame::kMap;
  // m base_link may get off the path in the station frame; 0: the limit of the follower.
  double max_cross_track = 0;
  double end_tolerance = 0;
};

// The way out from base_link at (x, y) facing heading: straight ahead, or straight back with reverse.
UndockPath PlanUndock(double x, double y, double heading, bool reverse, const UndockConfig& config);

// Whether (x, y) lies in the open ring.
bool InsideRing(const Ring& ring, double x, double y);
// m from (x, y) to the nearest edge of the closed ring; infinity for an empty ring.
double DistanceToRing(const Ring& ring, double x, double y);
// m that (x, y) lies outside of the nearest of the rings, 0 inside one; none without rings.
std::optional<double> OutsideBy(const std::vector<Ring>& rings, double x, double y);

// The active areas by what the blade may do there: over a navigation area outside of the areas to mow and over one not
// to mow it stays off.
struct BladeAreas {
  std::vector<Ring> mow;
  std::vector<Ring> nav;
  std::vector<Ring> unmowed;
  // m that (x, y) lies in where the blade stays off, 0 elsewhere.
  double DepthOff(double x, double y) const;
};

// Whether base_link may end there: in one of the drivable areas and in none of the obstacles.
bool Reachable(const std::vector<Ring>& drivable, const std::vector<Ring>& obstacles, double x, double y);
// Whether the straight way from a to b touches one of the rings.
bool WayTouches(const std::vector<Ring>& rings, const Point2& a, const Point2& b);

// rad the way from (from_x, from_y) to (x, y) turns off heading, in (-pi, pi]; none closer than min_distance m.
std::optional<double> CourseError(double from_x, double from_y, double heading, double x, double y,
                                  double min_distance);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_UNDOCKING_H
