#include "mowbite_logic/docking.h"

#include <algorithm>
#include <cstdio>

namespace mowbite_logic {

namespace {

// The follower needs poses at most this far apart (m) on a straight path, and at least 3 of them.
constexpr double kPoseSpacing = 0.1;
// m before its end where the line to the gate and the way out are done.
constexpr double kLineEndTolerance = 0.02;
// m back along the line before the contacts are tried once more.
constexpr double kNudgeBack = 0.05;
// A try begins by driving out when base_link stands at most kOnLineAcross m beside the line, more than kOutMin m past
// the approach point and at most kOutMin m past the end of the line, facing along the line within kOnLineAngle either
// way. Within kOutMin of the approach point there is no straight way to drive.
constexpr double kOutMin = 0.1;
constexpr double kOnLineAcross = 0.3;
constexpr double kOnLineAngle = 20.0 * M_PI / 180.0;
// Within kOutMin of the approach point and facing within this of the way the mower faces on the station, a try begins
// with the line: the follower starts it without turning on the spot.
constexpr double kAtApproachHeading = 20.0 * M_PI / 180.0;
// m before the approach point a realign by the marker backs off to at most, and m it stays within the range of the
// marker.
constexpr double kRealignBack = 0.3;
constexpr double kRealignRangeMargin = 0.1;
// By the marker alone a realign begins at least kInViewDistance m from the station and at most kInViewAcross m beside
// the line: steering onto it (approach_angle and approach_distance of the follower) turns the camera away from the
// marker, which stays in its view (32 degrees either way, Tron) within these.
constexpr double kInViewDistance = 0.6;
constexpr double kInViewAcross = 0.11;

double Normalize(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

const char* DockingLegName(DockingLeg::Kind kind) {
  switch (kind) {
    case DockingLeg::Kind::kOut: return "out";
    case DockingLeg::Kind::kLine: return "line";
    case DockingLeg::Kind::kContact: return "contact";
    case DockingLeg::Kind::kDirect: return "direct";
    case DockingLeg::Kind::kClose: return "close";
    case DockingLeg::Kind::kRealign: return "realign";
    case DockingLeg::Kind::kEscape: return "escape";
    case DockingLeg::Kind::kNudge: return "nudge";
    case DockingLeg::Kind::kApproach:
    default: return "approach";
  }
}

bool OntoStation(DockingLeg::Kind kind) {
  return kind == DockingLeg::Kind::kLine || kind == DockingLeg::Kind::kClose || kind == DockingLeg::Kind::kContact;
}

StationOffset OffsetOnStation(const DockPose& station, bool contacts_back, double x, double y, double heading) {
  const double c = std::cos(station.heading);
  const double s = std::sin(station.heading);
  const double facing = contacts_back ? station.heading + M_PI : station.heading;
  return {(x - station.x) * c + (y - station.y) * s, (y - station.y) * c - (x - station.x) * s,
          Normalize(heading - facing)};
}

DockPose ShiftedStation(const DockPose& station, const StationOffset& offset) {
  const double c = std::cos(station.heading);
  const double s = std::sin(station.heading);
  return {station.x + offset.along * c - offset.across * s, station.y + offset.along * s + offset.across * c,
          Normalize(station.heading + offset.heading)};
}

UndockPath PlanLeave(double x, double y, double heading, bool reverse, UndockConfig out, const DockConfig& dock) {
  if (reverse) out.speed = std::min(out.speed, dock.speed);
  return PlanUndock(x, y, heading, reverse, out);
}

DockingSequence::DockingSequence(const DockConfig& config, const UndockConfig& out, const DockPose& station,
                                 bool contacts_back, const std::optional<StationLegs>& station_frame)
    : config_(config),
      out_(out),
      station_(station),
      contacts_back_(contacts_back),
      station_frame_(station_frame),
      facing_(Normalize(contacts_back ? station.heading + M_PI : station.heading)) {}

Point2 DockingSequence::ApproachPoint() const {
  return {station_.x - config_.approach_distance * std::cos(station_.heading),
          station_.y - config_.approach_distance * std::sin(station_.heading)};
}

double DockingSequence::Along(double x, double y) const {
  const Point2 a = ApproachPoint();
  return (x - a.x) * std::cos(station_.heading) + (y - a.y) * std::sin(station_.heading);
}

double DockingSequence::Across(double x, double y) const {
  const Point2 a = ApproachPoint();
  return (y - a.y) * std::cos(station_.heading) - (x - a.x) * std::sin(station_.heading);
}

double DockingSequence::HeadingOff(double heading) const {
  return Normalize(heading - facing_);
}

bool DockingSequence::OnLine(double x, double y, double heading) const {
  const double along = Along(x, y);
  return along > kOutMin && along <= config_.approach_distance + config_.overshoot + kOutMin &&
         std::abs(Across(x, y)) <= kOnLineAcross &&
         std::abs(std::sin(heading - station_.heading)) <= std::sin(kOnLineAngle);
}

DockingLeg DockingSequence::FirstLeg(double x, double y, double heading) const {
  if (OnLine(x, y, heading)) return Out(x, y, heading);
  if (std::abs(Along(x, y)) <= kOutMin && std::abs(Across(x, y)) <= kOutMin &&
      std::abs(Normalize(heading - facing_)) < kAtApproachHeading) {
    return Line();
  }
  return Approach();
}

DockingLeg DockingSequence::Approach() const {
  DockingLeg leg;
  leg.kind = DockingLeg::Kind::kApproach;
  const Point2 p = ApproachPoint();
  leg.goal = {p.x, p.y, facing_};
  return leg;
}

bool DockingSequence::OutLeft(double x, double y, double stop_along) const {
  return Along(x, y) - std::max(stop_along, 0.0) > kOutMin;
}

DockingLeg DockingSequence::Out(double x, double y, double heading, double stop_along) const {
  // Straight along the way it faces, away from the station whichever way it faces: backwards where it faces the way
  // in. As far as the approach point lies along the line, which then steers it back onto it.
  UndockConfig out = out_;
  out.distance = std::max(Along(x, y) - std::max(stop_along, 0.0), kPoseSpacing);
  const bool reverse = std::cos(heading - station_.heading) > 0;
  const UndockPath path = PlanLeave(x, y, heading, reverse, out, config_);
  DockingLeg leg;
  leg.kind = DockingLeg::Kind::kOut;
  leg.poses = path.poses;
  leg.corridor = path.corridor;
  leg.straight = true;
  leg.reverse = path.reverse;
  leg.speed = path.speed;
  leg.stall_time = path.stall_time;
  leg.end_tolerance = kLineEndTolerance;
  return Framed(std::move(leg));
}

DockingLeg DockingSequence::Onto(DockingLeg::Kind kind, double from, double to) const {
  DockingLeg leg;
  leg.kind = kind;
  leg.reverse = contacts_back_;
  const Point2 a = ApproachPoint();
  const double c = std::cos(station_.heading);
  const double s = std::sin(station_.heading);
  const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(to - from) / kPoseSpacing - 1e-9)));
  for (int i = 0; i <= steps; i++) {
    const double along = from + (to - from) * i / steps;
    leg.poses.push_back({a.x + along * c, a.y + along * s, facing_});
  }
  // The whole line, from corridor m before the approach point (or before from) to corridor m past its end.
  const double begin = std::min({0.0, from, to}) - out_.corridor;
  const double end = config_.approach_distance + config_.overshoot + out_.corridor;
  const double side_x = -s * out_.corridor;
  const double side_y = c * out_.corridor;
  leg.corridor = {{a.x + begin * c + side_x, a.y + begin * s + side_y},
                  {a.x + begin * c - side_x, a.y + begin * s - side_y},
                  {a.x + end * c - side_x, a.y + end * s - side_y},
                  {a.x + end * c + side_x, a.y + end * s + side_y}};
  return Framed(std::move(leg));
}

double DockingSequence::GateAlong() const {
  return std::max(config_.approach_distance - config_.gate_distance, kPoseSpacing);
}

double DockingSequence::BlindAlong() const {
  return config_.approach_distance - (station_frame_ ? station_frame_->blind_distance : 0.0);
}

DockingLeg DockingSequence::Framed(DockingLeg leg) const {
  if (!station_frame_) return leg;
  leg.frame = LegFrame::kDock;
  leg.max_cross_track = station_frame_->cross_track;
  return leg;
}

DockingLeg DockingSequence::Line(double from) const {
  DockingLeg leg = Onto(DockingLeg::Kind::kLine, from, GateAlong());
  leg.speed = config_.speed;
  // Nothing should stop the mower before the gate: standing there counts as stuck as soon as on the way out.
  leg.stall_time = out_.stall_time;
  leg.end_tolerance = kLineEndTolerance;
  return leg;
}

double DockingSequence::RealignBack() const {
  if (!station_frame_) return 0.0;
  return std::min(kRealignBack, station_frame_->range - config_.approach_distance - kRealignRangeMargin);
}

std::optional<DockingLeg> DockingSequence::Realign(double x, double y, double heading, bool in_view) const {
  const double back = RealignBack();
  const double along = Along(x, y);
  const double nearest = in_view ? config_.approach_distance - kInViewDistance : kOutMin;
  const double across = in_view ? kInViewAcross : kOnLineAcross;
  if (back < 2 * kPoseSpacing || along < -back || along > nearest + 1e-9 || std::abs(Across(x, y)) > across + 1e-9 ||
      std::abs(Normalize(heading - facing_)) > kOnLineAngle) {
    return std::nullopt;
  }
  DockingLeg leg = Onto(DockingLeg::Kind::kRealign, along, -back);
  // Away from the station: the other way than the line.
  leg.reverse = !contacts_back_;
  leg.speed = config_.speed;
  leg.stall_time = out_.stall_time;
  leg.end_tolerance = kLineEndTolerance;
  // It starts beside the line, at most kOnLineAcross.
  leg.max_cross_track = std::max(leg.max_cross_track, kOnLineAcross);
  return leg;
}

std::optional<DockingLeg> DockingSequence::LineAfterRealign(double x, double y, double heading, double lateral) const {
  const double along = Along(x, y);
  if (along >= -kOutMin || along < -RealignBack() - kOutMin || std::abs(Across(x, y)) > lateral ||
      std::abs(Normalize(heading - facing_)) >= kAtApproachHeading) {
    return std::nullopt;
  }
  return Line(along);
}

bool DockingSequence::Split() const {
  // The blind part needs a guided part before it: no split where the gate lies within it.
  return station_frame_ && station_frame_->blind_distance > 0 && BlindAlong() - GateAlong() >= kPoseSpacing;
}

DockingLeg DockingSequence::AfterGate() const {
  return Split() ? Close() : Contact();
}

DockingLeg DockingSequence::Close() const {
  DockingLeg leg = Onto(DockingLeg::Kind::kClose, GateAlong(), BlindAlong());
  leg.speed = config_.contact_speed;
  // Guided by the marker: standing counts as stuck as on the line.
  leg.stall_time = out_.stall_time;
  leg.end_tolerance = kLineEndTolerance;
  return leg;
}

DockingLeg DockingSequence::Contact(double from, double end_past) const {
  if (from < 0) from = Split() ? BlindAlong() : GateAlong();
  if (end_past < -1.0) end_past = ContactEnd();
  DockingLeg leg = Onto(DockingLeg::Kind::kContact, from, config_.approach_distance + end_past);
  leg.speed = config_.contact_speed;
  // At the station the contacts need some pushing.
  leg.stall_time = config_.contact_timeout;
  leg.end_tolerance = kContactEndTolerance;
  return leg;
}

DockingLeg DockingSequence::Nudge() const {
  const double end = config_.approach_distance + ContactEnd();
  DockingLeg leg = Onto(DockingLeg::Kind::kNudge, end, end - kNudgeBack);
  // Away from the station, at the speed onto the contacts.
  leg.reverse = !contacts_back_;
  leg.speed = config_.contact_speed;
  leg.stall_time = out_.stall_time;
  leg.end_tolerance = kContactEndTolerance;
  return leg;
}

DockingLeg DockingSequence::ContactAfterNudge() const {
  return Contact(config_.approach_distance + ContactEnd() - kNudgeBack, config_.overshoot);
}

std::optional<DockingLeg> DockingSequence::Direct(double x, double y) const {
  const Point2 a = ApproachPoint();
  const double length = std::hypot(a.x - x, a.y - y);
  if (length <= kOutMin) return std::nullopt;
  DockingLeg leg;
  leg.kind = DockingLeg::Kind::kDirect;
  const double course = std::atan2(a.y - y, a.x - x);
  const int steps = std::max(2, static_cast<int>(std::ceil(length / kPoseSpacing - 1e-9)));
  for (int i = 0; i < steps; i++) {
    const double part = static_cast<double>(i) / steps;
    leg.poses.push_back({x + (a.x - x) * part, y + (a.y - y) * part, course});
  }
  // At its end the follower turns the mower to where the line begins.
  leg.poses.push_back({a.x, a.y, facing_});
  leg.max_cross_track = config_.direct_margin;
  return leg;
}

std::string DockingSequence::CheckGate(double across, double heading, float accuracy, double accuracy_limit,
                                       GateMiss* miss) const {
  char text[200];
  GateMiss unused;
  if (!miss) miss = &unused;
  *miss = GateMiss::kNone;
  if (!(std::abs(across) <= config_.gate_lateral)) {
    *miss = GateMiss::kAcross;
    std::snprintf(text, sizeof(text),
                  "at the gate the mower stood %.3f m beside the line of the docking station, at most %.3f m allowed",
                  std::abs(across), config_.gate_lateral);
    return text;
  }
  const double off = std::abs(HeadingOff(heading));
  if (!(off <= config_.gate_heading)) {
    *miss = GateMiss::kHeading;
    std::snprintf(text, sizeof(text),
                  "at the gate the mower faced %.1f deg off the line of the docking station, at most %.1f deg allowed",
                  off * 180.0 / M_PI, config_.gate_heading * 180.0 / M_PI);
    return text;
  }
  if (!(accuracy <= accuracy_limit)) {
    *miss = GateMiss::kAccuracy;
    std::snprintf(text, sizeof(text), "at the gate the position accuracy %.3f m was worse than %.3f m", accuracy,
                  accuracy_limit);
    return text;
  }
  return "";
}

bool DockingSequence::Failed() {
  failures_++;
  return failures_ <= config_.retry_count;
}

ChargeCheck::ChargeCheck(const ChargeConfig& config, double start) : config_(config), start_(start) {}

ChargeCheck::Result ChargeCheck::OnSample(const ChargeSample& sample) {
  if (result_ != Result::kWaiting) return result_;
  if (!sample.contact) return result_ = Result::kContactLost;
  const bool charging = sample.battery_ok && sample.charge_current >= config_.current;
  const bool full = sample.battery_ok && sample.percentage >= config_.expected_below;
  if (sample.battery_ok) {
    max_current_ = std::max(max_current_, sample.charge_current);
    percentage_ = sample.percentage;
  }
  if (!charging && !full) {
    good_since_.reset();
  } else if (!good_since_) {
    good_since_ = sample.time;
  }
  if (good_since_ && sample.time - *good_since_ >= config_.time) {
    return result_ = charging ? Result::kCharging : Result::kFull;
  }
  return OnTick(sample.time);
}

ChargeCheck::Result ChargeCheck::OnTick(double now) {
  // A stretch that began before the deadline may still end it well.
  if (result_ == Result::kWaiting && !good_since_ && now - start_ >= config_.timeout) result_ = Result::kNoCharge;
  return result_;
}

namespace {

// Percent below expected_below from which a battery no charge was seen for since it was full is not charged any more.
constexpr double kRestDrop = 15.0;

}  // namespace

ChargeWatch::Change ChargeWatch::OnSample(const ChargeSample& sample, bool emergency) {
  if (!sample.contact) {
    good_since_.reset();
    current_gone_since_.reset();
    slow_since_.reset();
    slow_gone_since_.reset();
    charging_ = false;
    if (!on_station_) return Change::kNone;
    if (!contact_gone_since_) {
      contact_gone_since_ = sample.time;
      emergency_ = false;
    }
    emergency_ = emergency_ || emergency;
    if (sample.time - *contact_gone_since_ < config_.lost_time) return Change::kNone;
    // Lifted or stopped by hand: the emergency tells already.
    const bool tell = !emergency_;
    Leave();
    return tell ? Change::kContactLost : Change::kNone;
  }
  if (!on_station_) {
    on_station_ = true;
    stay_since_ = sample.time;
  }
  contact_gone_since_.reset();
  const bool current = sample.battery_ok && sample.charge_current >= config_.current;
  const bool full = sample.battery_ok && sample.percentage >= config_.expected_below;
  if (!current && !full) {
    good_since_.reset();
  } else if (!good_since_) {
    good_since_ = sample.time;
  }
  if (current) {
    charging_ = true;
    current_gone_since_.reset();
  }
  if (!confirmed_) {
    // The time without a current counts from the end of an emergency.
    if (emergency) stay_since_ = sample.time;
    if (good_since_ && sample.time - *good_since_ >= config_.time) {
      confirmed_ = true;
      ForgetSlow();
      return Change::kConfirmed;
    }
    const bool trickle =
        config_.slow_current > 0 && sample.battery_ok && sample.charge_current >= config_.slow_current && !current;
    const Change slow = WatchSlow(sample, trickle, emergency);
    if (slow != Change::kNone) return slow;
    if (no_current_told_ || good_since_ || slow_ || slow_since_ || emergency ||
        sample.time - stay_since_ < config_.timeout) {
      return Change::kNone;
    }
    no_current_told_ = true;
    return Change::kNoCurrent;
  }
  // Confirmed: a current that stops near full ends there, below it is lost after lost_time; unknown tells nothing.
  // Where none was seen since (full, or back in IDLE) the battery has to run down clearly first: a charger begins
  // again only below its own limit.
  if (full) charging_ = false;
  if (current || full || !sample.battery_ok ||
      (!charging_ && sample.percentage >= config_.expected_below - kRestDrop)) {
    current_gone_since_.reset();
    return Change::kNone;
  }
  if (!current_gone_since_) {
    current_gone_since_ = sample.time;
    emergency_ = false;
  }
  emergency_ = emergency_ || emergency;
  if (sample.time - *current_gone_since_ < (charging_ ? config_.lost_time : config_.timeout)) return Change::kNone;
  const Change lost = charging_ ? Change::kCurrentLost : Change::kNoCurrent;
  charging_ = false;
  current_gone_since_.reset();
  confirmed_ = false;
  // An emergency takes the current away as well: told after it, when the current stays away.
  no_current_told_ = !emergency_;
  stay_since_ = sample.time;
  return emergency_ ? Change::kNone : lost;
}

ChargeWatch::Change ChargeWatch::WatchSlow(const ChargeSample& sample, bool trickle, bool emergency) {
  if (!trickle) {
    slow_since_.reset();
  } else if (!slow_since_) {
    slow_since_ = sample.time;
  }
  if (!slow_) {
    if (!slow_since_ || emergency || sample.time - *slow_since_ < config_.time) return Change::kNone;
    slow_ = true;
    slow_gone_since_.reset();
    return Change::kSlow;
  }
  if (trickle) {
    slow_gone_since_.reset();
    return Change::kNone;
  }
  if (!slow_gone_since_) slow_gone_since_ = sample.time;
  if (sample.time - *slow_gone_since_ < config_.lost_time) return Change::kNone;
  ForgetSlow();
  no_current_told_ = !emergency;
  return emergency ? Change::kNone : Change::kSlowStopped;
}

void ChargeWatch::ForgetSlow() {
  slow_ = false;
  slow_since_.reset();
  slow_gone_since_.reset();
}

void ChargeWatch::OnBusy(bool contact_ended) {
  on_station_ = false;
  contact_gone_since_.reset();
  current_gone_since_.reset();
  good_since_.reset();
  slow_since_.reset();
  slow_gone_since_.reset();
  charging_ = false;
  emergency_ = false;
  if (contact_ended) Leave();
}

void ChargeWatch::Confirm() {
  confirmed_ = true;
  no_current_told_ = false;
  ForgetSlow();
}

void ChargeWatch::Unconfirm(bool told) {
  confirmed_ = false;
  no_current_told_ = told;
  ForgetSlow();
}

void ChargeWatch::Leave() {
  on_station_ = false;
  confirmed_ = false;
  no_current_told_ = false;
  contact_gone_since_.reset();
  current_gone_since_.reset();
  good_since_.reset();
  charging_ = false;
  emergency_ = false;
  ForgetSlow();
}

}  // namespace mowbite_logic
