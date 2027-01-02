#include "mowbite_safety/safety_filter.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>

#include "mowbite_hold/drive_limits.h"

namespace mowbite_safety {

namespace {

// Tolerance for comparing times against limits.
constexpr double kTimeEpsilon = 1e-6;
constexpr double kRadToDeg = 180.0 / M_PI;
// s between two requests of a latch that hw/status does not show yet.
constexpr double kLatchResend = 1.0;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
// m/s forwards in the station frame at most: the pose from the dock marker holds for 5 cm past an image (G42).
constexpr double kDockMaxForward = 0.17;
// s of growth a command may take at most: the follower sends every 0.05 s, the app every 0.1 s.
constexpr double kRampStep = 0.1;
constexpr const char* kFirmwareHeld = "the firmware of a board is not finished";
constexpr const char* kLockClosed = "the setup program closed the lock: a safety check failed";

// Towards target from prev, growing by step at most; less, and the other direction from zero.
double Ramp(double prev, double target, double step) {
  const double from = prev * target > 0 ? std::abs(prev) : 0.0;
  return std::abs(target) <= from + step ? target : std::copysign(from + step, target);
}

std::string Format(const char* format, double a, double b = 0, double c = 0) {
  char text[200];
  std::snprintf(text, sizeof(text), format, a, b, c);
  return text;
}

}  // namespace

const char* SourceName(Source source) {
  switch (source) {
    case Source::kStop: return "stop";
    case Source::kTeleop: return "remote control";
    case Source::kFollower: return "follower";
    case Source::kCalibration: return "calibration";
    case Source::kDock: return "dock follower";
    case Source::kSetup: return "setup";
    case Source::kAlign: return "alignment";
  }
  return "unknown source";
}

namespace {

// The angle (degrees) between a direction of gravity in the IMU's frame and the one it reads on level ground with the
// mounting roll and pitch: roll atan2(ay, az), pitch atan2(-ax, hypot(ay, az)).
double TiltFromMounting(double gx, double gy, double gz, double roll, double pitch) {
  const double n = std::sqrt(gx * gx + gy * gy + gz * gz);
  if (!(n > 0) || !std::isfinite(n)) return kNaN;
  const double level_x = -std::sin(pitch);
  const double level_y = std::cos(pitch) * std::sin(roll);
  const double level_z = std::cos(pitch) * std::cos(roll);
  const double cos_tilt = (gx * level_x + gy * level_y + gz * level_z) / n;
  return std::acos(std::clamp(cos_tilt, -1.0, 1.0)) * kRadToDeg;
}

}  // namespace

double TiltFromOrientation(double x, double y, double z, double w, double roll, double pitch) {
  const double n = x * x + y * y + z * z + w * w;
  if (!(n > 0) || !std::isfinite(n)) return kNaN;
  // The vertical in the frame of the IMU: the last row of the rotation.
  const double gx = 2.0 * (x * z - w * y) / n;
  const double gy = 2.0 * (y * z + w * x) / n;
  const double gz = 1.0 - 2.0 * (x * x + y * y) / n;
  return TiltFromMounting(gx, gy, gz, roll, pitch);
}

double TiltFromGravity(double ax, double ay, double az, double roll, double pitch) {
  return TiltFromMounting(ax, ay, az, roll, pitch);
}

SafetyFilter::SafetyFilter(const SafetyConfig& config)
    : config_(config),
      dock_zone_(StationZone(Station{}, config.station_behind, config.station_ahead, config.station_half_width)) {
}

void SafetyFilter::OnHardware(bool emergency, uint32_t reason, double now) {
  hw_s_ = now;
  hw_emergency_ = emergency;
  hw_reason_ = reason;
  UpdateEmergency(now);
}

void SafetyFilter::OnCapabilities(bool safety_measured, double max_linear, double max_angular) {
  capabilities_ = true;
  safety_measured_ = safety_measured;
  // Limits that are no number or negative let nothing move.
  max_linear_ = std::isfinite(max_linear) ? std::max(0.0, max_linear) : 0.0;
  max_angular_ = std::isfinite(max_angular) ? std::max(0.0, max_angular) : 0.0;
}

void SafetyFilter::OnTilt(double tilt_deg, double now) {
  // A sample without an angle counts as none.
  if (!std::isfinite(tilt_deg)) return;
  imu_s_ = now;
  tilt_deg_ = tilt_deg;
  tilt_.Add(tilt_deg, config_.tilt_limit, config_.tilt_release, now);
  if (!(tilt_deg > config_.tilt_limit)) return;
  if ((latched_ & kReasonTilt) || tilt_.Over() + kTimeEpsilon < config_.tilt_time) return;
  Latch(kReasonTilt, Format("tilted by %.0f deg for %.1f s, more than %.0f deg", tilt_deg, tilt_.Over(),
                            config_.tilt_limit));
  UpdateEmergency(now);
}

void SafetyFilter::OnPose(double x, double y, double accuracy, bool heading_valid, double now) {
  pose_ = Pose{x, y, accuracy, heading_valid, now};
}

void SafetyFilter::SetRtkFloat(bool rtk_float) {
  rtk_float_ = rtk_float;
}

void SafetyFilter::OnDockPose(double x, double y, double accuracy, bool heading_valid, double now) {
  dock_pose_ = Pose{x, y, accuracy, heading_valid, now};
}

void SafetyFilter::SetMap(const std::string& map_json) {
  region_ = ParseRegion(map_json, &region_error_);
  allowed_.clear();
  leaving_.clear();
  map_new_ = true;
  align_spent_ = align_start_.has_value();
  if (!region_) return;
  allowed_ = region_->allowed;
  if (region_->station) {
    allowed_.push_back(StationZone(*region_->station, config_.station_behind, config_.station_ahead,
                                   config_.station_half_width));
  }
}

void SafetyFilter::SetMapFits(bool fits) {
  map_fits_ = fits;
}

void SafetyFilter::SetMaxPositionAccuracy(double accuracy) {
  if (accuracy > 0 && std::isfinite(accuracy)) {
    config_.max_position_accuracy = std::min(accuracy, kMaxPositionAccuracyCeiling);
  }
}

void SafetyFilter::SetBodyRadius(double radius) {
  body_radius_ = std::isfinite(radius) && radius > 0 ? radius : 0;
}

bool SafetyFilter::Emergency(double now) const {
  return latched_ != 0 || !hw_s_ || now - *hw_s_ > config_.hw_timeout || hw_emergency_;
}

void SafetyFilter::UpdateEmergency(double now) {
  const bool emergency = Emergency(now);
  if (emergency == emergency_) return;
  emergency_ = emergency;
  DisarmAll();
}

void SafetyFilter::DisarmAll() {
  for (auto& source : sources_) source.armed = false;
}

SafetyFilter::SourceState& SafetyFilter::State(Source source) {
  return sources_[static_cast<size_t>(source)];
}

bool SafetyFilter::ImuFresh(double now) const {
  return imu_s_ && now - *imu_s_ <= config_.imu_timeout + kTimeEpsilon;
}

std::string SafetyFilter::AutonomousProblem(double now) const {
  if (!capabilities_ || !safety_measured_) return "no safety measurement of this platform (hw/capabilities)";
  if (lock_closed_) return kLockClosed;
  if (!pose_ || now - pose_->s > config_.pose_timeout + kTimeEpsilon) return "no recent pose from the localization";
  if (!(pose_->accuracy <= config_.max_position_accuracy)) {
    return Format("position accuracy %.3f m, %.3f m needed", pose_->accuracy, config_.max_position_accuracy);
  }
  if (!pose_->heading_valid) return "the heading is not aligned";
  if (!region_) return region_error_;
  if (!map_fits_) return "the map does not fit the datum or waits for map.frame.confirm (map/status)";
  if (allowed_.empty()) return "the map has no active mow or navigation area";
  return "";
}

bool SafetyFilter::AutonomousOk(double now) const {
  return AutonomousProblem(now).empty();
}

std::string SafetyFilter::DockProblem(double now) const {
  if (!capabilities_ || !safety_measured_) return "no safety measurement of this platform (hw/capabilities)";
  if (lock_closed_) return kLockClosed;
  if (!dock_pose_ || now - dock_pose_->s > config_.pose_timeout + kTimeEpsilon) {
    return "no recent pose from the dock marker";
  }
  const double limit =
      config_.dock_max_position_accuracy + config_.dock_accuracy_per_m * std::hypot(dock_pose_->x, dock_pose_->y);
  if (!(dock_pose_->accuracy <= limit)) {
    return Format("position accuracy from the dock marker %.3f m, %.3f m needed", dock_pose_->accuracy, limit);
  }
  if (!dock_pose_->heading_valid) return "no heading from the dock marker";
  return "";
}

bool SafetyFilter::DockOk(double now) const {
  return DockProblem(now).empty();
}

std::string SafetyFilter::AlignProblem(double now) const {
  if (!capabilities_ || !safety_measured_) return "no safety measurement of this platform (hw/capabilities)";
  if (lock_closed_) return kLockClosed;
  if (!pose_ || now - pose_->s > config_.pose_timeout + kTimeEpsilon) return "no recent pose from the localization";
  if (rtk_float_) return "the position is RTK float, RTK fixed needed for the alignment";
  const double limit = align_start_ ? kAlignAccuracy : config_.dock_max_position_accuracy;
  if (!(pose_->accuracy <= limit)) {
    return Format("position accuracy %.3f m, %.3f m needed for the alignment", pose_->accuracy, limit);
  }
  if (!region_) return region_error_;
  if (!map_fits_) return "the map does not fit the datum or waits for map.frame.confirm (map/status)";
  if (!(body_radius_ > 0)) return "the size of the body is not known (robot.geometry)";
  return "";
}

std::string SafetyFilter::AlignMoveProblem(double now) {
  // AlignProblem found nothing, so pose_ and region_ are there.
  const Pose& pose = *pose_;        // NOLINT(bugprone-unchecked-optional-access)
  const Region& region = *region_;  // NOLINT(bugprone-unchecked-optional-access)
  if (!align_start_) {
    const double radius = body_radius_ + kAlignDistance + kAlignMargin;
    std::string room = CircleProblem(region, pose.x, pose.y, radius);
    if (!room.empty() && !BladeMayTurn(now)) {
      Region inactive;
      inactive.allowed = region.inactive;
      inactive.obstacles = region.obstacles;
      if (CircleProblem(inactive, pose.x, pose.y, radius).empty()) room.clear();
    }
    if (!room.empty()) return "too little room for the alignment: " + room;
    align_start_ = Point2{pose.x, pose.y};
    align_start_s_ = now;
    align_spent_ = false;
  }
  const double away = std::hypot(pose.x - align_start_->x, pose.y - align_start_->y);
  // The heading, once known, places base_link anew, up to twice the lever of the antenna away: no way driven.
  if (!pose.heading_valid && away > kAlignDistance + kAlignMargin) {
    const std::string fence =
        Format("the alignment is %.2f m from its start, %.2f m at most", away, kAlignDistance + kAlignMargin);
    Latch(kReasonFence, "autonomous drive with " + fence);
    UpdateEmergency(now);
    return fence;
  }
  if (now - align_start_s_ > kAlignMaxMove + kTimeEpsilon) align_spent_ = true;
  if (align_spent_) {
    return Format("the alignment drives %.1f s at most and on one map, it waits for a zero", kAlignMaxMove);
  }
  return "";
}

void SafetyFilter::EndAlign() {
  align_start_.reset();
  align_spent_ = false;
}

double SafetyFilter::OutsideDistance(double x, double y) const {
  double closest = std::numeric_limits<double>::infinity();
  for (const auto& ring : allowed_) {
    if (InsideRing(ring, x, y)) return 0;
    closest = std::min(closest, DistanceToRing(ring, x, y));
  }
  return closest;
}

std::string SafetyFilter::FenceProblem(double x, double y) const {
  // Called only after AutonomousProblem found nothing, which needs region_.
  for (const auto& ring : region_->obstacles) {  // NOLINT(bugprone-unchecked-optional-access)
    if (!InsideRing(ring, x, y)) continue;
    const double depth = DistanceToRing(ring, x, y);
    if (depth > config_.obstacle_margin) {
      return Format("base_link is %.2f m inside an obstacle at (%.2f, %.2f)", depth, x, y);
    }
  }
  double outside = OutsideDistance(x, y);
  for (const auto& ring : leaving_) {
    outside = InsideRing(ring, x, y) ? 0 : std::min(outside, DistanceToRing(ring, x, y));
  }
  if (outside > config_.fence_margin) {
    return Format("base_link is %.2f m outside of the allowed areas at (%.2f, %.2f)", outside, x, y);
  }
  return "";
}

std::string SafetyFilter::LeaveProblem(double x, double y, double now) {
  const bool begins = moving_ != Source::kFollower || map_new_;
  map_new_ = false;
  const double outside = OutsideDistance(x, y);
  if (begins) {
    leaving_.clear();
    for (const auto& ring : region_->inactive) {  // NOLINT(bugprone-unchecked-optional-access)
      if (!InsideRing(ring, x, y)) continue;
      if (outside > config_.fence_margin || DistanceToRing(ring, x, y) > kInactiveDepth) leaving_.push_back(ring);
    }
  }
  if (leaving_.empty()) return "";
  const bool here = std::any_of(leaving_.begin(), leaving_.end(), [&](const Ring& r) { return InsideRing(r, x, y); });
  if (outside == 0 && !here) leaving_.clear();
  if (outside > config_.fence_margin && BladeMayTurn(now)) {
    if (begins || !blade_on_) return "on an inactive area, waits for the blade to stand";
    // Commanded on, the plain fence counts.
    leaving_.clear();
  }
  return "";
}

std::string SafetyFilter::DockFenceProblem(double x, double y) const {
  const double outside = InsideRing(dock_zone_, x, y) ? 0.0 : DistanceToRing(dock_zone_, x, y);
  if (outside > config_.fence_margin) {
    return Format("base_link is %.2f m outside of the zone of the station at (%.2f, %.2f) in its frame", outside, x, y);
  }
  return "";
}

std::string SafetyFilter::MoveProblem(Source source, double linear, double angular, double quiet, double now,
                                      bool* conflict) {
  if (emergency_) return "emergency";
  if (firmware_held_) return kFirmwareHeld;
  // Backwards it would leave the strip it checked (G9: behind the mower is not watched everywhere).
  if (source == Source::kCalibration && linear < 0) return "the calibration drives forward only";
  if (source == Source::kAlign && (linear < 0 || angular != 0)) return "the alignment drives straight forwards only";
  if (owner_ != Source::kStop && owner_ != source && now - owner_s_ <= config_.owner_timeout + kTimeEpsilon) {
    *conflict = true;
    return std::string("the ") + SourceName(owner_) + " drives";
  }
  SourceState& state = State(source);
  if (!state.armed) {
    if (quiet + kTimeEpsilon < config_.arm_quiet) {
      return Format("waits for a zero or %.1f s without commands", config_.arm_quiet);
    }
    state.armed = true;
  }
  if (!capabilities_) return "no hw/capabilities from the driver";
  if (!ImuFresh(now)) return imu_s_ ? Format("no IMU sample for %.1f s", now - *imu_s_) : "no IMU sample yet";
  std::string fence;
  if (source == Source::kDock) {
    std::string problem = DockProblem(now);
    if (!problem.empty()) return problem;
    // DockProblem found nothing, so dock_pose_ is there.
    fence = DockFenceProblem(dock_pose_->x, dock_pose_->y);  // NOLINT(bugprone-unchecked-optional-access)
  } else if (source == Source::kSetup) {
    std::string problem = SetupProblem(now);
    if (!problem.empty()) return problem;
    if (SetupMoveOver(now)) setup_spent_ = true;
    if (setup_spent_) return Format("a move of the setup lasts %.0f s at most, it waits for a zero", kSetupMaxMove);
  } else if (source == Source::kFollower || source == Source::kCalibration) {
    std::string problem = AutonomousProblem(now);
    if (!problem.empty()) return problem;
    // AutonomousProblem found nothing, so pose_ and region_ are there.
    if (source == Source::kFollower) {
      problem = LeaveProblem(pose_->x, pose_->y, now);  // NOLINT(bugprone-unchecked-optional-access)
      if (!problem.empty()) return problem;
    } else {
      leaving_.clear();
    }
    fence = FenceProblem(pose_->x, pose_->y);  // NOLINT(bugprone-unchecked-optional-access)
  } else if (source == Source::kAlign) {
    std::string problem = AlignProblem(now);
    return problem.empty() ? AlignMoveProblem(now) : problem;
  }
  if (fence.empty()) return "";
  Latch(kReasonFence, "autonomous drive with " + fence);
  UpdateEmergency(now);
  return fence;
}

void SafetyFilter::Latch(uint32_t bits, const std::string& reason) {
  if ((latched_ & bits) == bits) return;
  latched_ |= bits;
  latch_reason_ = reason;
  latch_new_ = true;
}

Decision SafetyFilter::OnCommand(Source source, double linear, double angular, double now) {
  UpdateEmergency(now);
  Decision decision;
  if (source == Source::kStop) {
    owner_ = Source::kStop;
    moving_.reset();
    EndAlign();
    decision.out = Twist2{};
    return decision;
  }
  SourceState& state = State(source);
  const double quiet = state.last_s ? now - *state.last_s : std::numeric_limits<double>::infinity();
  state.last_s = now;
  const bool valid = std::isfinite(linear) && std::isfinite(angular);
  if (!valid || (linear == 0 && angular == 0)) {
    // A zero arms its source; it stops whatever moves, and so does a command that is no number.
    if (valid) state.armed = true;
    if (valid && source == Source::kSetup) setup_spent_ = false;
    if (valid && source == Source::kAlign) EndAlign();
    if (owner_ == source) owner_ = Source::kStop;
    moving_.reset();
    decision.out = Twist2{};
    if (!valid) {
      refused_++;
      last_refusal_ = std::string(SourceName(source)) + ": a command that is not a number, stopped";
      decision.refusal = "a command that is not a number, stopped";
    }
    return decision;
  }
  const std::string problem = MoveProblem(source, linear, angular, quiet, now, &decision.conflict);
  if (!problem.empty()) {
    refused_++;
    last_refusal_ = std::string(SourceName(source)) + ": " + problem;
    decision.refusal = problem;
    // Its own motion stops at once instead of after the cmd_vel timeout of the driver.
    if (moving_ == source) {
      moving_.reset();
      decision.out = Twist2{};
    }
    return decision;
  }
  if (owner_ != source) {
    // A source takes the drive: the others have to arm again.
    for (size_t i = 0; i < sources_.size(); i++) {
      if (i != static_cast<size_t>(source)) sources_[i].armed = false;
    }
    if (source != Source::kAlign) EndAlign();
    owner_ = source;
  }
  const bool goes_on = moving_ == source;
  owner_s_ = now;
  moving_ = source;
  const bool follower = source == Source::kFollower || source == Source::kDock;
  const double forward = source == Source::kDock    ? std::min(max_linear_, kDockMaxForward)
                         : source == Source::kAlign ? std::min(max_linear_, kAlignMaxLinear)
                                                    : max_linear_;
  const bool by_hand = source == Source::kTeleop || source == Source::kSetup;
  const bool blind = follower || (by_hand && BladeMayTurn(now));
  const double reverse = blind ? std::min(max_linear_, mowbite_hold::kBlindMaxReverse) : max_linear_;
  Twist2 out{std::clamp(linear, -reverse, forward), std::clamp(angular, -max_angular_, max_angular_)};
  if (source == Source::kSetup) {
    // SetupProblem passed, so setup_ is there.
    const SetupMotion& motion = *setup_;  // NOLINT(bugprone-unchecked-optional-access)
    const double linear_cap = std::min(motion.max_linear, motion.raised ? kSetupMaxLinear : kSetupGroundMaxLinear);
    const double angular_cap =
        std::min(motion.max_angular, motion.raised ? kSetupMaxAngular : kSetupGroundMaxAngular);
    if (!goes_on) setup_move_s_ = now;
    out.linear = std::clamp(out.linear, -linear_cap, linear_cap);
    out.angular = std::clamp(out.angular, -angular_cap, angular_cap);
  }
  const Twist2 before = goes_on ? out_ : Twist2{};
  const double dt = goes_on ? std::clamp(now - out_s_, 0.0, kRampStep) : kRampStep;
  if (config_.ramp_linear > 0) out.linear = Ramp(before.linear, out.linear, config_.ramp_linear * dt);
  if (config_.ramp_angular > 0) out.angular = Ramp(before.angular, out.angular, config_.ramp_angular * dt);
  out_ = out;
  out_s_ = now;
  decision.out = out;
  return decision;
}

std::optional<Twist2> SafetyFilter::Tick(double now) {
  UpdateEmergency(now);
  if (owner_ != Source::kStop && now - owner_s_ > config_.owner_timeout + kTimeEpsilon) owner_ = Source::kStop;
  if (!moving_) return std::nullopt;
  const bool setup = moving_ == Source::kSetup;
  if (setup && SetupMoveOver(now)) setup_spent_ = true;
  // The alignment stops here too when its pose goes, its time runs out or it leaves its circle (FENCE).
  const bool align_stops = moving_ == Source::kAlign && align_start_ &&
                           (!AlignProblem(now).empty() || !AlignMoveProblem(now).empty());
  if (emergency_ || firmware_held_ || !ImuFresh(now) ||
      (setup && (setup_spent_ || !SetupProblem(now).empty())) || align_stops) {
    moving_.reset();
    return Twist2{};
  }
  // A source that went silent was stopped by the cmd_vel timeout of the driver.
  const auto& last = sources_[static_cast<size_t>(*moving_)].last_s;
  if (!last || now - *last > config_.owner_timeout + kTimeEpsilon) moving_.reset();
  return std::nullopt;
}

void SafetyFilter::OnSetupMotion(bool active, bool raised, double max_linear, double max_angular, double now) {
  if (!active) {
    setup_.reset();
    setup_spent_ = false;
    return;
  }
  setup_ = SetupMotion{raised, max_linear, max_angular, now};
}

std::string SafetyFilter::SetupProblem(double now) const {
  if (!setup_) return "no step of the setup program runs";
  if (now - setup_->s > kSetupMotionTimeout + kTimeEpsilon) {
    return Format("no setup/motion for %.1f s", now - setup_->s);
  }
  if (!(setup_->max_linear > 0) || !(setup_->max_angular >= 0)) return "setup/motion without limits";
  return "";
}

bool SafetyFilter::SetupMoveOver(double now) const {
  return moving_ == Source::kSetup && setup_move_s_ && now - *setup_move_s_ > kSetupMaxMove + kTimeEpsilon;
}

void SafetyFilter::OnRestartHold(bool present) {
  if (present && !restart_hold_) Latch(kReasonUnexpectedRestart, "unexpected restart: the mower waits for a release");
  restart_hold_ = present;
}

void SafetyFilter::OnSafetyLock(bool closed, bool unreadable, uint32_t failures) {
  lock_closed_ = closed;
  // An unreadable file and an open lock keep the count to compare with; an open lock at the start counts as none.
  if (unreadable) return;
  if (!closed) {
    if (!lock_failures_) lock_failures_ = 0;
    return;
  }
  if (lock_failures_ && failures > *lock_failures_) {
    Latch(kReasonHighLevel, kLockClosed);
  }
  lock_failures_ = failures;
}

void SafetyFilter::OnFirmwareHold(bool closed) {
  firmware_held_ = closed;
}

bool SafetyFilter::LockClosed() const {
  return lock_closed_;
}

std::optional<LatchRequest> SafetyFilter::TakeLatchRequest(double now) {
  if (latched_ == 0) return std::nullopt;
  const bool shown = (hw_reason_ & latched_) == latched_;
  if (!latch_new_ && (shown || (latch_sent_s_ && now - *latch_sent_s_ + kTimeEpsilon < kLatchResend))) {
    return std::nullopt;
  }
  LatchRequest request{latched_, latch_reason_, !latch_new_};
  latch_new_ = false;
  latch_sent_s_ = now;
  return request;
}

Release SafetyFilter::OnRelease(double now) {
  if (!ImuFresh(now)) {
    Release refused{false, "no IMU sample yet, the tilt is unknown", "TILT_UNKNOWN"};
    if (imu_s_) {
      refused.message = Format("no IMU sample for %.1f s, the tilt is unknown", now - *imu_s_);
      refused.value = now - *imu_s_;
    }
    return refused;
  }
  if (const auto steep = tilt_.Steep()) {
    return {false, Format("still tilted by %.0f deg, below %.0f deg needed", *steep, config_.tilt_release),
            "STILL_TILTED", *steep, config_.tilt_release};
  }
  if (latched_ != 0) {
    released_ |= latched_;
    released_reason_ = latch_reason_;
  }
  latched_ = 0;
  latch_reason_.clear();
  latch_new_ = false;
  latch_sent_s_.reset();
  tilt_.Restart();
  owner_ = Source::kStop;
  moving_.reset();
  EndAlign();
  DisarmAll();
  UpdateEmergency(now);
  return {true, "", ""};
}

void SafetyFilter::OnReleaseAnswer(bool released, double now) {
  const uint32_t bits = std::exchange(released_, 0);
  if (released || bits == 0) return;
  // A latch that came meanwhile keeps its reason.
  Latch(bits, latched_ != 0 ? latch_reason_ : released_reason_);
  // What the driver still shows needs no new request.
  if (hw_emergency_ && (hw_reason_ & latched_) == latched_) latch_new_ = false;
  UpdateEmergency(now);
}

void SafetyFilter::OnRest(bool wheels_at_rest, bool blade_at_rest, bool blade_may_turn, double now) {
  rest_s_ = now;
  wheels_at_rest_ = wheels_at_rest;
  blade_at_rest_ = blade_at_rest;
  blade_may_turn_ = blade_may_turn;
}

void SafetyFilter::OnBlade(bool on) {
  blade_on_ = on;
}

void SafetyFilter::OnLogicState(bool idle, double now) {
  logic_s_ = now;
  logic_idle_ = idle;
  if (idle || !stop_at_rest_s_) return;
  if (now - *std::exchange(stop_at_rest_s_, std::nullopt) > kStopSettles) return;
  UpdateEmergency(now);
  Latch(kReasonRemoteStop, "stop without a login: a start was under way");
  UpdateEmergency(now);
}

bool SafetyFilter::BladeMayTurn(double now) const {
  return !rest_s_ || now - *rest_s_ > config_.hw_timeout + kTimeEpsilon || blade_may_turn_;
}

std::string SafetyFilter::RestProblem(double now) const {
  if (!hw_s_ || now - *hw_s_ > config_.hw_timeout + kTimeEpsilon || !rest_s_ ||
      now - *rest_s_ > config_.hw_timeout + kTimeEpsilon) {
    return "no recent hw/status";
  }
  if (!wheels_at_rest_) return "the wheels are not proven at rest";
  if (!blade_at_rest_) return "the blade is not proven at rest";
  if (blade_may_turn_) return "the blade may turn";
  if (!logic_s_ || now - *logic_s_ > kLogicStateTimeout + kTimeEpsilon) return "no recent robot_state";
  if (!logic_idle_) return "a job of the logic runs";
  if (Owner(now) != Source::kStop || moving_) {
    return std::string("the ") + SourceName(moving_.value_or(Owner(now))) + " drives";
  }
  if (setup_) return "a step of the setup program moves";
  return "";
}

StopDecision SafetyFilter::OnStop(double now) {
  UpdateEmergency(now);
  StopDecision decision;
  const bool before = (latched_ & kReasonRemoteStop) || RemoteStopShown(now);
  decision.why = RestProblem(now);
  if (decision.why.empty() && !before) {
    stop_at_rest_s_ = now;
    return decision;
  }
  decision.latch = true;
  decision.first = !before;
  // Also while hw/status shows it: a release asked for meanwhile must not end this stop.
  if (!decision.why.empty()) {
    Latch(kReasonRemoteStop, "stop without a login: " + decision.why);
    UpdateEmergency(now);
  }
  return decision;
}

bool SafetyFilter::RemoteStopShown(double now) const {
  return hw_s_ && now - *hw_s_ <= config_.hw_timeout + kTimeEpsilon && hw_emergency_ &&
         (hw_reason_ & kReasonRemoteStop) != 0;
}

uint32_t SafetyFilter::Latched() const {
  return latched_;
}

double SafetyFilter::TiltDeg(double now) const {
  return ImuFresh(now) ? tilt_deg_ : kNaN;
}

double SafetyFilter::FenceDistance(double now) const {
  if (!region_ || !map_fits_ || allowed_.empty() || !pose_ || now - pose_->s > config_.pose_timeout + kTimeEpsilon) {
    return kNaN;
  }
  return OutsideDistance(pose_->x, pose_->y);
}

Source SafetyFilter::Owner(double now) const {
  if (owner_ != Source::kStop && now - owner_s_ > config_.owner_timeout + kTimeEpsilon) return Source::kStop;
  return owner_;
}

uint32_t SafetyFilter::Refused() const {
  return refused_;
}

const std::string& SafetyFilter::LastRefusal() const {
  return last_refusal_;
}

}  // namespace mowbite_safety
