#include "mowbite_localization/fix_gate.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mowbite_localization {

FixGate::FixGate(const GateConfig& config) : config_(config) {
}

std::optional<FixResult> FixGate::Reject(const GnssFix& fix, double t) {
  const bool fixed = fix.solution == kSolutionRtkFixed;
  if (!fixed && !(config_.float_counts && fix.solution == kSolutionRtkFloat)) return FixResult::kNotFixed;
  const double limit = fixed ? config_.max_accuracy : std::min(config_.max_accuracy, kFloatMaxAccuracy);
  if (!(fix.accuracy > 0.0 && fix.accuracy <= limit) || !std::isfinite(fix.x) || !std::isfinite(fix.y)) {
    return FixResult::kInaccurate;
  }
  if (fixed) return std::nullopt;
  if (!float_since_) float_since_ = t;
  if (!(t >= *float_since_ && t - *float_since_ <= kFloatMaxTime)) {
    // Also after a clock that went back.
    SpendFloat();
    return FixResult::kNotFixed;
  }
  return std::nullopt;
}

bool FixGate::Bridges(double t, const Eigen::Vector2d& antenna, const Eigen::Vector2d& expected) const {
  return initialized() && last_accepted_ && t - *last_accepted_ < config_.restart_gap &&
         (antenna - expected).norm() < config_.outlier_distance;
}

void FixGate::SpendFloat() {
  float_since_ = -std::numeric_limits<double>::infinity();
}

FixResult FixGate::StartWarmup(double t, const Eigen::Vector2d& antenna, const Eigen::Vector2d& expected,
                               WarmupReason reason) {
  initialized_ = false;
  warming_up_ = true;
  reason_ = reason;
  warmup_count_ = 0;
  outliers_ = 0;
  warmup_since_ = t;
  warmup_last_ = antenna;
  warmup_expected_ = expected;
  last_accepted_ = t;
  return FixResult::kRestarted;
}

FixResult FixGate::Classify(double t, const Eigen::Vector2d& antenna, const Eigen::Vector2d& expected) {
  const bool gap = !last_accepted_ || t - *last_accepted_ >= config_.restart_gap;
  if (gap) {
    // A warmup after outliers stays one when it is cut short.
    const WarmupReason reason = !ever_initialized_                                       ? WarmupReason::kFirst
                                : warming_up_ && reason_ == WarmupReason::kOutliers ? WarmupReason::kOutliers
                                                                                     : WarmupReason::kGap;
    return StartWarmup(t, antenna, expected, reason);
  }
  if (warming_up_) {
    // Fixes of a warmup have to agree with each other; of the estimate only the way counts, its heading may be wrong.
    const double way = (expected - warmup_expected_).norm();
    if ((antenna - warmup_last_).norm() > 2.0 * config_.max_accuracy + way) {
      return StartWarmup(t, antenna, expected, reason_);
    }
    warmup_last_ = antenna;
    warmup_expected_ = expected;
    last_accepted_ = t;
    const bool near = reason_ == WarmupReason::kGap && (antenna - expected).norm() <= config_.warmup_near;
    if (++warmup_count_ <= config_.warmup_fixes || (!near && t - warmup_since_ < config_.warmup_time)) {
      return FixResult::kWarmup;
    }
    warming_up_ = false;
    initialized_ = ever_initialized_ = true;
    return FixResult::kInitialized;
  }
  if (!initialized_) {
    return StartWarmup(t, antenna, expected, ever_initialized_ ? WarmupReason::kGap : WarmupReason::kFirst);
  }
  if ((antenna - expected).norm() >= config_.outlier_distance) {
    if (++outliers_ < config_.outlier_reset) return FixResult::kOutlier;
    StartWarmup(t, antenna, expected, WarmupReason::kOutliers);
    return FixResult::kOutlierReset;
  }
  outliers_ = 0;
  last_accepted_ = t;
  return FixResult::kFused;
}

void FixGate::Forget() {
  initialized_ = warming_up_ = ever_initialized_ = false;
  reason_ = WarmupReason::kFirst;
  warmup_count_ = outliers_ = 0;
  last_accepted_.reset();
}

}  // namespace mowbite_localization
