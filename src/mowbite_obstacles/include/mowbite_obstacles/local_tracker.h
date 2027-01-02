// The obstacles around the mower while the localization does not know its heading, without ROS: tracks as Tracker keeps
// them, in a frame of their own that follows the speed and the turn rate of the mower. Good for the metre of the
// alignment or of the way off a station; the frame has nothing to do with the map. What is confirmed goes over to the
// tracks in the map once the heading is known, and back once it is not.
#ifndef MOWBITE_OBSTACLES_LOCAL_TRACKER_H
#define MOWBITE_OBSTACLES_LOCAL_TRACKER_H

#include <optional>
#include <string>
#include <vector>

#include "mowbite_obstacles/tracker.h"

namespace mowbite_obstacles {

// What the pose of the frame counts for (m, rad): only the motion since the last finds is in it.
constexpr double kLocalAccuracy = 0.03;
constexpr double kLocalHeadingAccuracy = 0.02;
// After a gap this long in the motion (s) the mower may stand anywhere: the tracks go.
constexpr double kLocalMotionGap = 1.0;

class LocalTracker {
 public:
  explicit LocalTracker(const TrackerConfig& config = {}) : tracker_(config) {}

  // As Tracker has them.
  void SetSources(const std::vector<std::string>& sources, const std::vector<std::string>& watch = {}) {
    tracker_.SetSources(sources, watch);
  }
  void SetBody(const Body& body) { tracker_.SetBody(body); }
  // Whether the localization knows the heading; not before the first call. Where that changes the confirmed tracks go
  // over from this one to map, which has the pose already, or back; returns the ids map gave them.
  std::vector<uint32_t> OnHeading(bool known, Tracker& map);
  // The speed (m/s, negative backing up) and the turn rate (rad/s, counter-clockwise) at stamp; now: when they arrived.
  void OnMotion(double stamp, double speed, double turn_rate, double now);
  // Left out while the heading is known.
  void OnFrame(const Frame& frame, double now);
  // As Tracker::Tick and StatusAt; none while the heading is known, or without a sensor.
  std::optional<Status> StatusAt(double now);

 private:
  Tracker tracker_;
  bool heading_known_ = false;
  std::optional<double> stamp_;
  double x_ = 0.0;
  double y_ = 0.0;
  double heading_ = 0.0;
};

}  // namespace mowbite_obstacles

#endif  // MOWBITE_OBSTACLES_LOCAL_TRACKER_H
