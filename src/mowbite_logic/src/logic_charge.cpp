#include "mowbite_logic/docking_part.h"

#include <cmath>
#include <cstdio>

namespace mowbite_logic {

void DockingPart::WatchCharge(CoreAccess core) {
  // The stay ends where the mower does anything else or is carried off; an emergency in it (a lift too) keeps
  // docking again off.
  if (core.state() != State::kIdle && core.state() != State::kDocking) stay_ = Stay();
  if (core.state() == State::kIdle && core.emergency()) stay_.disturbed = true;
  const auto& pose = core.pose();
  if (core.state() == State::kIdle && stay_.docked_at && pose &&
      std::hypot(pose->x - stay_.docked_at->x, pose->y - stay_.docked_at->y) > core.config().dock.redock_distance) {
    stay_ = Stay();
  }
  if (core.state() != State::kIdle || !core.hw().telemetry_ok) {
    charge_watch_.OnBusy(core.hw().telemetry_ok && !core.hw().dock_contact);
    return;
  }
  const ChargeSample now = ChargeSampleNow(core);
  const ChargeConfig& c = core.config().charge;
  char text[200];
  switch (charge_watch_.OnSample(now, core.emergency())) {
    case ChargeWatch::Change::kConfirmed:
      core.AddEvent("DOCKED", json::object());
      BeginStay(core, false);
      core.Notify("Docked: charging confirmed on the docking station");
      return;
    case ChargeWatch::Change::kSlow:
      core.AddEvent("CHARGING_SLOW", {{"current", now.charge_current},
                                      {"limit", c.current},
                                      {"battery_percentage", now.percentage},
                                      {"severity", "info"},
                                      {"resume", "auto"}});
      std::snprintf(text, sizeof(text), "Charging slowly: %.2f A, below the %.2f A of a charge, the battery at %d %%",
                    now.charge_current, c.current, now.percentage);
      core.Notify(text);
      return;
    case ChargeWatch::Change::kContactLost:
      ChargingLost(core, Reason("NO_DOCK_CONTACT", "The mower lost the contact with the docking station"));
      ContactLost(core);
      return;
    case ChargeWatch::Change::kCurrentLost:
      std::snprintf(text, sizeof(text),
                    "The charge current on the docking station stopped for %.0f s (below %.2f A, the battery at "
                    "%d %%)",
                    c.lost_time, c.current, now.percentage);
      ChargingLost(core,
                   Reason("NO_CHARGE_CURRENT", text).With("current", now.charge_current).With("limit", c.current));
      return;
    case ChargeWatch::Change::kSlowStopped:
      std::snprintf(text, sizeof(text),
                    "The slow charge on the docking station stopped for %.0f s (below %.2f A, the battery at %d %%)",
                    c.lost_time, c.slow_current, now.percentage);
      ChargingLost(core, Reason("NO_CHARGE_CURRENT", text)
                             .With("current", now.charge_current)
                             .With("limit", c.slow_current));
      return;
    case ChargeWatch::Change::kNoCurrent:
      std::snprintf(text, sizeof(text),
                    "On the docking station, but no charge current for %.0f s (at least %.2f A, the battery at %d %%)",
                    c.timeout, c.current, now.percentage);
      ChargingLost(core,
                   Reason("NO_CHARGE_CURRENT", text).With("current", now.charge_current).With("limit", c.current));
      return;
    case ChargeWatch::Change::kNone:
    default: return;
  }
}

void DockingPart::ContactLost(CoreAccess core) {
  const auto& pose = core.pose();
  const bool still = stay_.docked_at && pose && !stay_.disturbed &&
                     std::hypot(pose->x - stay_.docked_at->x, pose->y - stay_.docked_at->y) <=
                         core.config().dock.redock_distance;
  // A loss without the mower moved counts for the contacts (D10), with a safe clock.
  if (still && core.clock_safe()) {
    learner_.AddLoss(static_cast<int64_t>(std::llround(core.hw().time_s + core.clock_offset())));
    CheckContacts(core);
  }
  Redock(core);
}

void DockingPart::ChargingLost(CoreAccess core, const Reason& why) {
  json details = json::object();
  PutReason(&details, "CHARGING_LOST", why);
  if (core.hw().battery_ok) details["battery_percentage"] = core.hw().battery_percentage;
  core.AddEvent("CHARGING_LOST", std::move(details));
  core.Notify("Charging lost: " + why.message);
}

}  // namespace mowbite_logic
