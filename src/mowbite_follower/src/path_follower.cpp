#include "mowbite_follower/path_follower.h"

#include <algorithm>
#include <cstdio>
#include <limits>
#include <utility>

#include "mowbite_follower/guard.h"

namespace mowbite_follower {

namespace {

// m before a corner or the end at which the mower counts as there.
constexpr double kStopDistance = 0.01;
// m ahead of the foot point the next foot point may lie: the path never jumps to a later part of itself.
constexpr double kWindow = 0.5;
// m a mower has to move to count as moving, along the path or anywhere.
constexpr double kMoved = 0.05;
// A straight path: every pose within this many m of the line and facing along it within this many rad.
constexpr double kStraightOffset = 0.01;
constexpr double kStraightAngle = 2.0 * M_PI / 180.0;
// s the difference of the command of a turn on the spot and the turn of the heading is smoothed over, and the rad/s
// a step of the heading counts as at most (a heading set anew is no turn).
constexpr double kTurnFilterS = 0.15;
constexpr double kMaxTurnRate = 2.0;
// s a step counts as at most; a longer one came late.
constexpr double kMaxStep = 0.2;
// m along its heading from the place of a turn at which the drive back to it ends.
constexpr double kReturnTolerance = 0.02;

std::string Format(const char* format, double a, double b = 0) {
  char text[200];
  std::snprintf(text, sizeof(text), format, a, b);
  return text;
}

bool Turning(Phase phase) {
  return phase == Phase::kStartTurn || phase == Phase::kCornerTurn || phase == Phase::kRealign ||
         phase == Phase::kGoalTurn;
}

}  // namespace

EffectiveSpeeds Effective(const FollowerConfig& config, double driver_max_linear, double driver_max_angular) {
  auto under = [](double value, double limit) { return limit > 0 && std::isfinite(limit) ? std::min(value, limit) : value; };
  const double linear = under(config.speed.max_linear, driver_max_linear);
  EffectiveSpeeds out;
  out.speed_fast = std::min(config.speed.speed_fast, linear);
  out.speed_slow = std::min(config.speed.speed_slow, linear);
  out.max_angular = under(config.max_angular, driver_max_angular);
  return out;
}

std::string ParamsJson(const std::string& node, const EffectiveSpeeds& speeds) {
  char text[200];
  std::snprintf(text, sizeof(text), "{\"node\":\"%s\",\"params\":{\"speed_fast\":%.6g,\"speed_slow\":%.6g,"
                "\"max_angular\":%.6g}}", node.c_str(), speeds.speed_fast, speeds.speed_slow, speeds.max_angular);
  return text;
}

std::string PathFollower::Start(const std::vector<Pose2>& poses, const std::vector<Kind>& kinds, size_t start_index,
                                const std::vector<double>& pose_speeds) {
  phase_ = Phase::kIdle;
  if (!pose_speeds.empty() && pose_speeds.size() != poses.size()) return "max_speeds must be empty or one per pose";
  for (const double speed : pose_speeds) {
    if (!(speed >= 0) || !std::isfinite(speed)) return "max_speeds must be 0 or more";
  }
  std::string problem = path_.Build(poses, kinds, config_.corner_angle, config_.straight ? 0.0 : config_.min_arc_radius);
  if (!problem.empty()) return problem;
  if (start_index + 1 >= poses.size()) return "start_index must lie before the last pose";
  if (config_.straight) {
    const Pose2& a = path_.pose(0);
    const Pose2& b = path_.pose(path_.size() - 1);
    const double line = std::atan2(b.y - a.y, b.x - a.x);
    const double facing = config_.reverse ? NormalizeAngle(line + M_PI) : line;
    for (size_t i = 0; i < path_.size(); i++) {
      const Pose2& p = path_.pose(i);
      const double side = std::cos(line) * (p.y - a.y) - std::sin(line) * (p.x - a.x);
      const bool along = i + 1 == path_.size() || std::abs(NormalizeAngle(path_.direction(i) - line)) <= kStraightAngle;
      if (std::abs(side) > kStraightOffset || !along || std::abs(NormalizeAngle(p.yaw - facing)) > kStraightAngle) {
        return "a straight path must lie on one line, its poses facing along it";
      }
    }
  }
  plan_ = SpeedPlan(path_, config_.speed, pose_speeds);
  failure_kind_ = Failure::kNone;
  failure_.clear();
  escape_ways_.clear();
  begun_ = false;
  joined_ = false;
  start_cross_.reset();
  segment_ = std::min(path_.Merged(start_index), path_.size() - 2);
  stop_ = path_.NextStop(segment_);
  along_ = path_.s(segment_);
  time_ = 0;
  speed_ = 0;
  pivot_.reset();
  turn_heading_.reset();
  turn_command_ = {};
  turn_missing_ = hold_sum_ = 0;
  turn_ = {};
  turns_ = 0;
  slide_tries_ = 0;
  start_returned_ = false;
  slow_turn_ = false;
  returns_ = 0;
  return_reason_.clear();
  stuck_wheels_ = 0;
  driven_from_.reset();
  ways_.clear();
  fix_gap_ = 0;
  phase_ = Phase::kFollowing;
  phase_start_ = 0;
  return "";
}

PathFollower::Command PathFollower::Step(const Pose2& pose, double dt, double wheel_turn, bool fresh_fix,
                                         double wheel_travel) {
  if (phase_ == Phase::kIdle || phase_ == Phase::kDone || phase_ == Phase::kFailed) return {};
  // A late step counts as kMaxStep, one without a time (negative, not a number) as none.
  step_dt_ = dt > 0 ? std::min(dt, kMaxStep) : 0.0;
  // The driver stops the mower when the commands stay away: after a late step the ramp starts again like in Halted.
  if (dt > kMaxStep) speed_ = 0;
  time_ += step_dt_;
  at_ = pose;
  wheel_turn_ = wheel_turn;
  fresh_fix_ = fresh_fix;
  if (fresh_fix) fix_gap_ = 0;
  wheel_travel_ = wheel_travel;
  const Pose2 travel = Travel(pose);
  if (!start_cross_ && std::isfinite(pose.x) && std::isfinite(pose.y)) start_cross_ = std::abs(Foot(pose).cross);
  if (!begun_) {
    begun_ = true;
    const Pose2& first = path_.pose(segment_);
    const double distance = std::hypot(pose.x - first.x, pose.y - first.y);
    if (distance > config_.max_start_distance) {
      return Fail(Failure::kStart, Format("the mower is too far from the start of the path: %.2f m, at most %.2f m",
                                          distance, config_.max_start_distance));
    }
    if (config_.straight) {
      const double off = NormalizeAngle(travel.yaw - path_.direction(segment_));
      if (std::abs(off) > config_.corner_angle) {
        return Fail(Failure::kStart, Format("the mower faces %.0f deg off the start of the path, more than %.0f deg, "
                                            "and a straight path does not turn",
                                            std::abs(off) * 180.0 / M_PI, config_.corner_angle * 180.0 / M_PI));
      }
      Enter(Phase::kFollowing);
    } else {
      const double off = NormalizeAngle(travel.yaw - DesiredCourse(config_.steering, Foot(pose)));
      Enter(std::abs(off) > config_.corner_angle ? Phase::kStartTurn : Phase::kFollowing);
    }
  }
  if (phase_ == Phase::kReturn) return Return();
  if (phase_ == Phase::kGoalTurn) {
    if (auto turn = TurnTowards(pose.yaw, path_.pose(path_.size() - 1).yaw)) return *turn;
    Enter(Phase::kDone);
    return {};
  }
  if (Turning(phase_)) {
    if (auto turn = TurnTowards(travel.yaw, DesiredCourse(config_.steering, Foot(pose)))) return *turn;
    Enter(Phase::kFollowing);
  }
  return Follow(pose, travel);
}

PathFollower::Command PathFollower::Follow(const Pose2& pose, const Pose2& travel) {
  const Projection foot = Foot(pose);
  segment_ = foot.segment;
  along_ = std::max(along_, foot.along);
  if (!joined_ && std::abs(foot.cross) <= config_.steering.approach_distance) joined_ = true;
  if (CheckSlip(travel.yaw) || CheckMoving(pose, foot)) return {};

  const size_t last = path_.size() - 1;
  const double remaining = path_.s(stop_) - foot.along;
  if (stop_ == last && config_.end_tolerance > 0) {
    if (remaining <= config_.end_tolerance) {
      Enter(Phase::kDone);
      return {};
    }
  } else if (remaining <= kStopDistance) {
    if (stop_ != last) {
      // On the corner: from now on the path goes on after it.
      segment_ = stop_;
      along_ = path_.s(stop_);
      stop_ = path_.NextStop(stop_);
      Enter(Phase::kCornerTurn);
      if (auto turn = TurnTowards(travel.yaw, DesiredCourse(config_.steering, Foot(pose)))) return *turn;
      Enter(Phase::kFollowing);
      return Follow(pose, travel);
    }
    const Pose2& goal = path_.pose(last);
    const double distance = std::hypot(pose.x - goal.x, pose.y - goal.y);
    if (distance > config_.goal_tolerance) {
      return Fail(Failure::kTimeout, Format("the mower got to the end of the path %.2f m from its last pose, more than "
                                            "%.2f m",
                                            distance, config_.goal_tolerance));
    }
    if (config_.straight) {
      Enter(Phase::kDone);
      return {};
    }
    Enter(Phase::kGoalTurn);
    if (auto turn = TurnTowards(pose.yaw, goal.yaw)) return *turn;
    Enter(Phase::kDone);
    return {};
  }

  const double to_next = path_.s(foot.segment + 1) - foot.along;
  // Onto a lower cap the mower brakes as before a corner.
  const double cap = std::max(speed_cap_, speed_ - config_.speed.deceleration * step_dt_);
  double speed = std::min({plan_.At(foot.segment, to_next), speed_ + config_.speed.acceleration * step_dt_, cap});
  speed = std::max(speed, plan_.Floor(foot.segment));
  double angular = 0;
  if (!config_.straight) {
    const double error = NormalizeAngle(travel.yaw - DesiredCourse(config_.steering, foot));
    if (std::abs(error) > config_.max_drive_angle) {
      Enter(Phase::kRealign);
      if (auto turn = TurnTowards(travel.yaw, DesiredCourse(config_.steering, foot))) return *turn;
      Enter(Phase::kFollowing);
    }
    angular = TurnRate(config_.steering, foot, travel.yaw, speed);
    // Too sharp for max_angular: slower on the same curve.
    if (std::abs(angular) > config_.max_angular) {
      speed *= config_.max_angular / std::abs(angular);
      angular = std::copysign(config_.max_angular, angular);
    }
  }
  speed_ = speed;
  return FromTravel(speed, angular);
}

void PathFollower::Cancel() {
  EndTurn();
  phase_ = Phase::kIdle;
  speed_ = 0;
}

size_t PathFollower::index() const {
  if (path_.size() == 0) return 0;
  return path_.source(phase_ == Phase::kDone ? path_.size() - 1 : segment_);
}

bool PathFollower::OnPath() const {
  // A straight path does not steer onto its line: it counts from its start.
  return (joined_ || config_.straight) && (phase_ == Phase::kFollowing || phase_ == Phase::kCornerTurn || phase_ == Phase::kRealign ||
                     phase_ == Phase::kGoalTurn);
}

double PathFollower::CrossTrack(const Pose2& pose) const {
  if (path_.size() == 0) return 0.0;
  return Foot(pose).cross;
}

double PathFollower::CrossBeyondStart(const Pose2& pose) const {
  if (path_.size() == 0 || !start_cross_ || OnPath()) return 0.0;
  return std::max(0.0, std::abs(Foot(pose).cross) - *start_cross_);
}

double PathFollower::OffPath(const Pose2& pose) const {
  if (path_.size() == 0) return 0.0;
  return path_.Project(pose.x, pose.y, 0, path_.size()).distance;
}

double PathFollower::TurnSlide(const Pose2& pose) const {
  if (phase_ == Phase::kReturn) return std::hypot(pose.x - return_target_.x, pose.y - return_target_.y);
  if (!Turning(phase_) || !pivot_) return 0.0;
  return std::hypot(pose.x - pivot_->x, pose.y - pivot_->y);
}

bool PathFollower::ReturnsOnSlide() const {
  return config_.turn_slide_limit > 0 &&
         (phase_ == Phase::kReturn || (Turning(phase_) && slide_tries_ < config_.turn_slide_retries));
}

Projection PathFollower::Foot(const Pose2& pose) const {
  size_t last = segment_;
  const double reach = std::max(along_, path_.s(segment_)) + kWindow;
  while (last + 1 < stop_ && path_.s(last + 1) <= reach) last++;
  return path_.Project(pose.x, pose.y, segment_, last);
}

Pose2 PathFollower::Travel(const Pose2& pose) const {
  if (!config_.reverse) return pose;
  return {pose.x, pose.y, NormalizeAngle(pose.yaw + M_PI)};
}

PathFollower::Command PathFollower::Fail(Failure kind, const std::string& message) {
  EndTurn();
  phase_ = Phase::kFailed;
  failure_kind_ = kind;
  failure_ = message;
  speed_ = 0;
  return {};
}

std::optional<PathFollower::Command> PathFollower::TurnTowards(double heading, double target) {
  TrackTurn(heading);
  const double error = NormalizeAngle(target - heading);
  // Slid off its place: back there and the turn again, slower, as long as tries are left; else the guard stops.
  if (fresh_fix_ && config_.turn_slide_limit > 0 && turn_.end_slide > config_.turn_slide_limit &&
      slide_tries_ < config_.turn_slide_retries) {
    slide_tries_++;
    slow_turn_ = true;
    return BackTo(*pivot_, phase_, error, Failure::kTurnSlide,
                  Format("slid %.2f m from the place of the turn on the spot (limit %.2f m)", turn_.end_slide,
                         config_.turn_slide_limit));
  }
  if (std::abs(error) <= config_.turn_tolerance) return std::nullopt;
  // A corner of the path is the planner's, checked there; the turns at its start and end and back onto it are not.
  if (!room_checked_ && phase_ != Phase::kCornerTurn) {
    room_checked_ = true;
    const std::string problem = turn_room_ ? turn_room_(at_, error) : "";
    if (!problem.empty()) {
      // Off the start of the path, as a turn that slid leaves the mower: back to it once and the turn there.
      const Pose2& start = path_.pose(segment_);
      const double off = std::hypot(at_.x - start.x, at_.y - start.y);
      if (phase_ == Phase::kStartTurn && !start_returned_ && config_.turn_slide_limit > 0 && off > kReturnTolerance &&
          off <= config_.turn_slide_limit + kTurnSlideAllowance) {
        start_returned_ = true;
        return BackTo(start, phase_, error, Failure::kTurnRoom, problem);
      }
      if (phase_ == Phase::kStartTurn && escape_) escape_ways_ = escape_(at_, error);
      return Fail(Failure::kTurnRoom, problem);
    }
  }
  if (!fresh_fix_) {
    phase_start_ += step_dt_;
    progress_since_ += step_dt_;
    fix_wait_ += step_dt_;
    fix_gap_ += step_dt_;
    if (fix_wait_ > config_.phase_timeout) {
      return Fail(Failure::kTimeout, Format("no fresh fix for a turn on the spot for %.0f s", config_.phase_timeout));
    }
    turn_command_ = {};
    return turn_command_;
  }
  if (time_ - phase_start_ > config_.phase_timeout) {
    return Fail(Failure::kTimeout, Format("turning on the spot took longer than %.0f s", config_.phase_timeout));
  }
  double cap = config_.spot_max_angular > 0 ? config_.spot_max_angular : config_.max_angular;
  if (slow_turn_) cap = std::min(cap, std::max(cap * config_.turn_retry_rate, config_.min_turn_rate));
  const double slowing = config_.turn_deceleration > 0 ? std::sqrt(2.0 * config_.turn_deceleration * std::abs(error))
                                                       : config_.steering.heading_gain * std::abs(error);
  const double sign = error > 0 ? 1.0 : -1.0;
  const double planned = std::clamp(slowing, std::min(config_.min_turn_rate, cap), cap);
  const double rate = std::min(planned + TurnBoost(sign), cap);
  turn_command_ = {HoldSpeed(rate), sign * rate};
  return turn_command_;
}

PathFollower::Command PathFollower::BackTo(const Pose2& target, Phase phase, double delta, Failure kind,
                                          const std::string& why) {
  // Straight along the heading, forwards or backwards, to the point of that line nearest to target: what slid beside
  // the heading (a slide follows the heading as it turns) stays, the turn there measures its slide anew.
  const double c = std::cos(at_.yaw);
  const double s = std::sin(at_.yaw);
  const double along = c * (target.x - at_.x) + s * (target.y - at_.y);
  const Pose2 end{at_.x + c * along, at_.y + s * along, at_.yaw};
  const std::string problem = turn_room_ ? turn_room_(end, delta) : "";
  if (!problem.empty()) {
    if (kind == Failure::kTurnRoom && phase == Phase::kStartTurn && escape_) escape_ways_ = escape_(at_, delta);
    return Fail(kind, why + "; no way back to the place of the turn: " + problem);
  }
  Enter(Phase::kReturn);
  return_target_ = end;
  return_phase_ = phase;
  return_side_ = along >= 0 ? 1.0 : -1.0;
  returns_++;
  return_reason_ = why;
  return Return();
}

PathFollower::Command PathFollower::Return() {
  const double along =
      std::cos(at_.yaw) * (return_target_.x - at_.x) + std::sin(at_.yaw) * (return_target_.y - at_.y);
  if (std::abs(along) <= kReturnTolerance || along * return_side_ <= 0) {
    Enter(return_phase_);
    return {};
  }
  if (time_ - phase_start_ > config_.phase_timeout) {
    return Fail(Failure::kTurnSlide, Format("driving back to the place of the turn on the spot took longer than %.0f s",
                                            config_.phase_timeout));
  }
  if (CheckSlip(return_side_ > 0 ? at_.yaw : at_.yaw + M_PI)) return {};
  const SpeedLimits& v = config_.speed;
  const double brake = std::sqrt(2.0 * v.deceleration * std::abs(along));
  const double cap = std::min({v.speed_slow, v.max_linear, speed_cap_, std::max(v.creep_speed, brake)});
  speed_ = std::min(cap, speed_ + v.acceleration * step_dt_);
  return {std::copysign(speed_, along), 0.0};
}

void PathFollower::TrackTurn(double heading) {
  if (!pivot_) pivot_ = at_;
  const double slide = std::hypot(at_.x - pivot_->x, at_.y - pivot_->y);
  turn_.slide = std::max(turn_.slide, slide);
  turn_.end_slide = slide;
  if (turn_heading_ && step_dt_ > 0) {
    const double turned = std::clamp(NormalizeAngle(heading - *turn_heading_) / step_dt_, -kMaxTurnRate, kMaxTurnRate);
    // What the turn since the last step stayed behind its command, smoothed: a mower that follows shows none.
    turn_missing_ += (turn_command_.angular - turned - turn_missing_) * std::min(1.0, step_dt_ / kTurnFilterS);
    turn_.seconds += step_dt_;
    turn_.commanded += turn_command_.angular * step_dt_;
    turn_.wheels += wheel_turn_;
    turn_.turned += turned * step_dt_;
    turn_.hold += std::abs(turn_command_.linear) * step_dt_;
  }
  turn_heading_ = heading;
}

void PathFollower::EndTurn() {
  if (turn_.seconds > 0) {
    turn_.phase = phase_;
    last_turn_ = turn_;
    turns_++;
  }
  turn_ = {};
}

double PathFollower::TurnBoost(double sign) const {
  if (!(config_.turn_feedback > 0) || !(config_.turn_feedback_max > 0)) return 0.0;
  return std::min(config_.turn_feedback * std::max(0.0, sign * turn_missing_), config_.turn_feedback_max);
}

double PathFollower::HoldSpeed(double rate) {
  if (!(config_.turn_hold_gain > 0) || !(config_.wheel_distance > 0)) return 0.0;
  // The slower wheel of the turn runs at rate * wheel_distance / 2 less what the mower drives.
  const double room =
      std::min(std::abs(rate) * config_.wheel_distance / 2.0 - config_.wheel_min_speed, config_.speed.max_linear);
  if (!(room > 0)) return 0.0;
  const double along = std::cos(at_.yaw) * (pivot_->x - at_.x) + std::sin(at_.yaw) * (pivot_->y - at_.y);
  // Uneven slip pushes at a steady speed: the sum takes it, damped like the offset itself.
  const double sum_gain = config_.turn_hold_gain * config_.turn_hold_gain / 4.0;
  hold_sum_ = std::clamp(hold_sum_ + sum_gain * along * step_dt_, -room, room);
  const double off = std::max(0.0, std::abs(along) - config_.turn_hold_deadband);
  return std::clamp(std::copysign(config_.turn_hold_gain * off, along) + hold_sum_, -room, room);
}

void PathFollower::Enter(Phase phase) {
  if (phase == Phase::kFollowing && phase_ != Phase::kRealign) {
    // A planned turn on the spot is no lack of progress; a realignment is.
    progress_along_ = -std::numeric_limits<double>::infinity();
  }
  if (phase == Phase::kFollowing || Turning(phase)) still_at_.reset();
  if (Turning(phase) || phase == Phase::kReturn) speed_ = 0;
  driven_from_.reset();
  // A turn on the spot got done: the next one starts with all its tries, at its full rate.
  if (phase == Phase::kFollowing || phase == Phase::kDone) {
    slide_tries_ = 0;
    slow_turn_ = false;
  }
  EndTurn();
  pivot_.reset();
  turn_heading_.reset();
  turn_command_ = {};
  turn_missing_ = 0;
  hold_sum_ = 0;
  fix_wait_ = fix_gap_ = 0;
  room_checked_ = false;
  phase_ = phase;
  phase_start_ = time_;
}

PathFollower::Command PathFollower::FromTravel(double speed, double angular) const {
  return {config_.reverse ? -speed : speed, angular};
}

bool PathFollower::CheckMoving(const Pose2& pose, const Projection& foot) {
  if (config_.stall_time > 0) {
    if (!still_at_ || std::hypot(pose.x - still_at_->x, pose.y - still_at_->y) >= kMoved) {
      still_at_ = pose;
      still_since_ = time_;
      stuck_wheels_ = 0;
      return false;
    }
    CountWheels();
    const double stood = time_ - still_since_;
    return stood >= config_.stall_time &&
           Stuck(stood, Format("the mower does not move: it stood %.1f s while driven", stood));
  }
  if (foot.along >= progress_along_ + kMoved) {
    progress_along_ = foot.along;
    progress_since_ = time_;
    stuck_wheels_ = 0;
    return false;
  }
  CountWheels();
  const double stuck = time_ - progress_since_;
  return stuck >= config_.progress_timeout && Stuck(stuck, Format("no progress along the path for %.0f s", stuck));
}

void PathFollower::CountWheels() {
  if (std::isfinite(wheel_travel_)) stuck_wheels_ += std::abs(wheel_travel_);
}

bool PathFollower::CheckSlip(double course) {
  const std::optional<Pose2> from = std::exchange(driven_from_, at_);
  if (!from) return false;
  const double made = std::cos(course) * (at_.x - from->x) + std::sin(course) * (at_.y - from->y);
  if (!std::isfinite(wheel_travel_) || !std::isfinite(made)) return false;
  if (ways_.empty() || ways_.back().wheels >= kMoved) ways_.push_back({});
  ways_.back().wheels += std::abs(wheel_travel_);
  ways_.back().made += made;
  Way sum;
  for (const Way& way : ways_) {
    sum.wheels += way.wheels;
    sum.made += way.made;
  }
  while (sum.wheels - ways_.front().wheels >= kSlipWindow) {
    sum.wheels -= ways_.front().wheels;
    sum.made -= ways_.front().made;
    ways_.pop_front();
  }
  if (sum.wheels - sum.made < kSlipLoss) return false;
  Fail(Failure::kWheelsSlipping, Format("the wheels drove %.2f m while the mower made %.2f m", sum.wheels, sum.made));
  return true;
}

bool PathFollower::Stuck(double seconds, const std::string& message) {
  if (stuck_wheels_ >= kSlipTravel) {
    Fail(Failure::kWheelsSlipping,
         Format("the wheels drove %.2f m while the mower got nowhere for %.1f s", stuck_wheels_, seconds));
  } else {
    Fail(Failure::kTimeout, message);
  }
  return true;
}

}  // namespace mowbite_follower
