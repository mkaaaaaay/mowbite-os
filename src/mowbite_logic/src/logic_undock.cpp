#include "mowbite_logic/logic_core.h"

#include <algorithm>
#include <cmath>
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

std::optional<double> LogicCore::UndockDistance(double x, double y) const {
  // The way off the station runs against the way in, whichever way the mower faces.
  const double way_in = dock_ ? dock_->heading : 0.0;
  const double longest = config_.undock.distance;
  const double shortest = std::min(longest, kUndockShortest);
  // The end in an area, and the whole way there clear of the obstacles.
  const auto fits = [&](double d) {
    const Point2 end{x - d * std::cos(way_in), y - d * std::sin(way_in)};
    return Reachable(drivable_, obstacles_, end.x, end.y) && !WayTouches(obstacles_, Point2{x, y}, end);
  };
  for (double d = longest; d > shortest + 1e-9; d -= kUndockStep) {
    if (fits(d)) return d;
  }
  if (fits(shortest)) return shortest;
  return std::nullopt;
}

Reason LogicCore::UndockEndProblem(double x, double y) const {
  if (UndockDistance(x, y)) return {};
  const double distance = std::min(config_.undock.distance, kUndockShortest);
  return Reason("DOCK_UNREACHABLE", "Leaving the docking station " + Metres(distance) + " m " + LeaveWords() +
                                        " ends outside of the mowing and navigation areas: let an area reach there, "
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

}  // namespace mowbite_logic
