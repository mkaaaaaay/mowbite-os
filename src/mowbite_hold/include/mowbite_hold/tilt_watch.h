#ifndef MOWBITE_HOLD_TILT_WATCH_H
#define MOWBITE_HOLD_TILT_WATCH_H

#include <algorithm>
#include <optional>

namespace mowbite_hold {

// How long the mower lies tilted and whether it stands level again, from samples of which single ones may be wrong: an
// angle out of raw gravity jumps with every vibration. For mowbite_safety and a driver with a check of its own.
class TiltWatch {
 public:
  // s without a steep sample until a mower counts as level again.
  static constexpr double kLevelFor = 0.1;
  // The time over the limit goes this much faster than it came: 0.1 s level end 0.5 s of tilt, one sample does not.
  static constexpr double kEnds = 5.0;

  // limit: the angle a latch counts over, release: the one a release needs it below.
  void Add(double deg, double limit, double release, double now) {
    const double dt = at_ ? std::max(0.0, now - *at_) : 0.0;
    at_ = now;
    const bool over = deg > limit;
    if (!over) {
      time_ = std::max(0.0, time_ - kEnds * dt);
    } else if (over_) {
      time_ += dt;
    }
    over_ = over;
    if (!(deg < release)) {
      steep_at_ = now;
      steep_deg_ = deg;
    }
  }

  // s over the limit, 0 while the last sample is not.
  double Over() const {
    return over_ ? time_ : 0.0;
  }

  // The last angle that bars a release, until the samples were level for kLevelFor since.
  std::optional<double> Steep() const {
    if (!steep_at_ || *at_ - *steep_at_ >= kLevelFor - 1e-9) return std::nullopt;
    return steep_deg_;
  }

  void Restart() {
    time_ = 0.0;
    over_ = false;
  }

 private:
  std::optional<double> at_;
  double time_ = 0.0;
  bool over_ = false;
  std::optional<double> steep_at_;
  double steep_deg_ = 0.0;
};

}  // namespace mowbite_hold

#endif  // MOWBITE_HOLD_TILT_WATCH_H
