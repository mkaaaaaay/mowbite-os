#ifndef MOWBITE_FOLLOWER_SPEED_PLAN_H
#define MOWBITE_FOLLOWER_SPEED_PLAN_H

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "mowbite_follower/path.h"

namespace mowbite_follower {

struct SpeedLimits {
  // m/s where the path goes on straight for straight_length m within straight_angle rad, elsewhere and on turns.
  double speed_fast = 0.3;
  double speed_slow = 0.15;
  double speed_turn = 0.1;
  double straight_length = 1.0;
  double straight_angle = 20.0 * M_PI / 180.0;
  double max_linear = 0.3;
  // rad/s the path itself may ask for on arcs; the rest up to max_angular is left to correct with.
  double turn_rate = 0.25;
  // m/s² to speed up with, and to brake with before corners and the end.
  double acceleration = 0.1;
  double deceleration = 0.1;
  // m/s the mower creeps onto corners and the end with, above the dead band of the wheels.
  double creep_speed = 0.06;
};

// On a slope the mower drives at most speed (m/s): from a tilt above angle (rad) on, until the tilt stayed below
// release for release_time s. speed 0: no such cap.
struct SlopeConfig {
  double speed = 0;
  double angle = 8.0 * M_PI / 180.0;
  double release = 6.5 * M_PI / 180.0;
  double release_time = 2.0;
};

// Whether the cap of SlopeConfig holds, from the roll and pitch of base_link.
class SlopeCap {
 public:
  explicit SlopeCap(const SlopeConfig& config) : config_(config) {}

  // Roll and pitch (rad) at t (s); an unknown tilt (no number) leaves the cap as it is and, like a gap of more than
  // kSlopeGap s between calls, starts the release time again. The cap in m/s, infinite while it does not hold.
  double Update(double roll, double pitch, double t);
  bool active() const { return active_; }
  // rad off the vertical by the last known roll and pitch.
  double tilt() const { return tilt_; }

 private:
  SlopeConfig config_;
  bool active_ = false;
  double tilt_ = 0;
  std::optional<double> below_since_;
  std::optional<double> last_;
};

// s between two tilts of SlopeCap beyond which the release time starts again.
constexpr double kSlopeGap = 0.5;

// The highest speed along a path, computed once per path: a cap per segment and, going back from every stop (corners
// and the end), the speed from which the mower can still brake to creep_speed there.
class SpeedPlan {
 public:
  SpeedPlan() = default;
  // pose_speeds: m/s at most on the stretch that leads to each pose given to Path::Build, 0 for none; empty for none.
  SpeedPlan(const Path& path, const SpeedLimits& limits, const std::vector<double>& pose_speeds = {});

  // m/s at most anywhere on the segment.
  double cap(size_t segment) const { return cap_[segment]; }
  // m/s at most at pose i.
  double at_pose(size_t i) const { return at_pose_[i]; }
  // m/s at most on the segment with remaining m to its end.
  double At(size_t segment, double remaining) const;
  // m/s the mower does not go below while it drives on the segment.
  double Floor(size_t segment) const;

 private:
  SpeedLimits limits_;
  std::vector<double> cap_;
  std::vector<double> at_pose_;
};

}  // namespace mowbite_follower

#endif  // MOWBITE_FOLLOWER_SPEED_PLAN_H
