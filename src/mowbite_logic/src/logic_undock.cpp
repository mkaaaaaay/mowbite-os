#include "mowbite_logic/logic_core.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>

namespace mowbite_logic {

double LogicCore::DockedHeading() const {
  const double heading = dock_ ? dock_->heading : 0.0;
  const double facing = ContactsBack() ? heading + M_PI : heading;
  return std::atan2(std::sin(facing), std::cos(facing));
}

const char* LogicCore::LeaveWords() const {
  return ContactsBack() ? "straight ahead" : "straight back";
}

namespace {
// m the way out may be shortened to where a longer one ends outside of the areas, and its steps.
constexpr double kUndockShortest = 0.8;
constexpr double kUndockStep = 0.1;
}  // namespace

std::optional<double> LogicCore::UndockDistance(double x, double y, double at_most) const {
  // The way off the station runs against the way in, whichever way the mower faces.
  const double way_in = dock_ ? dock_->heading : 0.0;
  const double longest = std::min(config_.undock.distance, at_most);
  const double shortest = std::min(longest, kUndockShortest);
  // The end in an area, and the whole way there clear of the obstacles and the inactive areas; out of one the station
  // stands in it may lead.
  std::vector<Ring> inactive;
  for (const Ring& ring : inactive_) {
    if (!InsideRing(ring, x, y)) inactive.push_back(ring);
  }
  const auto fits = [&](double d) {
    const Point2 end{x - d * std::cos(way_in), y - d * std::sin(way_in)};
    return Reachable(drivable_, obstacles_, end.x, end.y) && !Reachable(inactive_, {}, end.x, end.y) &&
           !WayTouches(obstacles_, Point2{x, y}, end) && !WayTouches(inactive, Point2{x, y}, end);
  };
  for (double d = longest; d > shortest + 1e-9; d -= kUndockStep) {
    if (fits(d)) return d;
  }
  if (fits(shortest)) return shortest;
  return std::nullopt;
}

Reason LogicCore::UndockEndProblem(double x, double y, double at_most) const {
  if (UndockDistance(x, y, at_most)) return {};
  const double distance = std::min(config_.undock.distance, kUndockShortest);
  return Reason("DOCK_UNREACHABLE", "Leaving the docking station " + Metres(distance) + " m " + LeaveWords() +
                                        " ends outside of the mowing and navigation areas or on an inactive one: let "
                                        "an active area reach there, "
                                        "or place the station closer to one")
      .With("distance", distance);
}

void LogicCore::SetUndockDistance(double distance) {
  config_.undock.distance = distance;
}

bool LogicCore::Undocking() const {
  return state_ == State::kUndocking;
}

void LogicCore::OnChargeOff(bool ok, const std::string& message) {
  if (state_ == State::kDocking && docking_part_.out_after_charge_off()) {
    DockingChargeOff(ok, message);
    return;
  }
  undocking_.OnChargeOff(CoreAccess(*this), ok, message);
}

Reason LogicCore::AccuracyReason(float accuracy, double limit) const {
  char text[160];
  std::snprintf(text, sizeof(text), "Position accuracy %.3f m is worse than %.3f m", accuracy, limit);
  return Reason("POSITION_ACCURACY", text).With("accuracy", accuracy).With("limit", limit);
}

Reason LogicCore::DockPositionProblem() const {
  return PositionLacks(false);
}

bool LogicCore::DocksWithoutFix() const {
  return docking_part_.Guided(CoreFacts(*this));
}

bool LogicCore::DockedLast() const {
  return docking_part_.learner().docked_last();
}

Reason LogicCore::PositionProblem(bool need_heading) const {
  Reason why = PositionLacks(need_heading);
  if (why.empty() || !DockContact() || !config_.undock.by_wheels) return why;
  const Reason wheels = undocking_.WheelsProblem(CoreFacts(*this));
  if (wheels.empty()) return {};
  why.message += "; " + wheels.message;
  return why;
}

Reason LogicCore::PositionLacks(bool need_heading) const {
  if (!pose_) return Reason("NO_POSITION", "No position from the localization");
  // On the docking station the reference check sets the heading, and it wants a better position; until then the
  // spread of the heading counts not.
  const bool docked = DockContact();
  const double limit = docked ? DockAccuracyLimit() : config_.max_position_accuracy;
  const float accuracy =
      docked ? std::min(pose_->position_accuracy, pose_->position_accuracy_at_heading) : pose_->position_accuracy;
  if (!(accuracy <= limit)) {
    Reason why = AccuracyReason(accuracy, limit);
    if (docked) why.message += " on the docking station";
    return why;
  }
  if (docked && pose_->rtk_float) {
    Reason why = AccuracyReason(accuracy, limit);
    why.message = "The position on the docking station comes from RTK float, its reference check needs RTK fixed";
    return why;
  }
  if (!pose_->orientation_valid && !docked && need_heading && !assume_heading_) {
    return Reason("NO_HEADING", "The heading is not aligned yet");
  }
  return {};
}

}  // namespace mowbite_logic
