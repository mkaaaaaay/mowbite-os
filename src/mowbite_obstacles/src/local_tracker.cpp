#include "mowbite_obstacles/local_tracker.h"

#include <cmath>
#include <utility>

namespace mowbite_obstacles {

std::vector<uint32_t> LocalTracker::OnHeading(bool known, Tracker& map) {
  const bool changed = std::exchange(heading_known_, known) != known;
  std::vector<uint32_t> taken;
  if (changed && known) taken = map.TakeOver(tracker_);
  if (changed && !known) tracker_.TakeOver(map);
  if (known) tracker_.Clear();
  return taken;
}

void LocalTracker::OnMotion(double stamp, double speed, double turn_rate, double now) {
  if (!std::isfinite(stamp) || !std::isfinite(speed) || !std::isfinite(turn_rate)) return;
  const double dt = stamp_ ? stamp - *stamp_ : 0.0;
  stamp_ = stamp;
  if (dt > kLocalMotionGap) {
    tracker_.Clear();
  } else if (dt > 0.0) {
    const double middle = heading_ + 0.5 * turn_rate * dt;
    x_ += speed * dt * std::cos(middle);
    y_ += speed * dt * std::sin(middle);
    heading_ = std::remainder(heading_ + turn_rate * dt, 2.0 * M_PI);
  }
  tracker_.OnPose({stamp, x_, y_, heading_, kLocalAccuracy, kLocalHeadingAccuracy}, now);
}

void LocalTracker::OnFrame(const Frame& frame, double now) {
  if (!heading_known_) tracker_.OnFrame(frame, now);
}

std::optional<Status> LocalTracker::StatusAt(double now) {
  if (heading_known_ || tracker_.sources().empty()) return std::nullopt;
  tracker_.Tick(now);
  return tracker_.StatusAt(now);
}

}  // namespace mowbite_obstacles
