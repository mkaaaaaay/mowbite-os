#include "mowbite_bridge/shock.h"

#include <algorithm>
#include <cmath>

namespace mowbite_bridge {

namespace {

constexpr double kGravity = 9.80665;
// robot_state comes once a second; after a longer gap nobody knows what the mower did in it.
constexpr std::chrono::seconds kMaxStateGap{3};

}  // namespace

std::optional<double> ShockMeter::Add(double x, double y, double z) {
  const double g = std::hypot(x, y, z) / kGravity;
  if (!std::isfinite(g)) return std::nullopt;
  latest_ = std::max(latest_.value_or(g), g);
  since_state_ = std::max(since_state_.value_or(g), g);
  return g;
}

std::optional<double> ShockMeter::Take() {
  const std::optional<double> highest = latest_;
  latest_.reset();
  return highest;
}

void ShockMeter::OnState(const std::string& job_id, bool driving, SteadyTime now) {
  driving = driving && !job_id.empty();
  if (!job_id.empty() && job_id != job_id_) {
    job_id_ = job_id;
    peak_.reset();
    driving_ = false;
  }
  if (driving && driving_ && now - state_at_ <= kMaxStateGap && since_state_) {
    peak_ = std::max(peak_.value_or(*since_state_), *since_state_);
  }
  since_state_.reset();
  driving_ = driving;
  state_at_ = now;
}

}  // namespace mowbite_bridge
