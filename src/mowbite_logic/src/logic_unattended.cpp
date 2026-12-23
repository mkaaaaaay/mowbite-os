// Going home by itself from a stand nobody attends to (UnattendedPart, G100).
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>

#include "mowbite_logic/unattended_part.h"

namespace mowbite_logic {

namespace {

// Faults that leave the drive alone: stuck or slipping, no way or no plan, the blade, and what sends the mower home
// where it could not go. Never OUTSIDE, DOCK_CONTACT, TURN_SLIDE, a doubt about the position or a changed map.
constexpr std::array<const char*, 11> kLeavesTheDrive = {
    "WHEELS_SLIPPING", "TIMEOUT",     "APPROACH_FAILED", "PLANNING_FAILED", "BLADE_REFUSED", "BLADE_SPINUP_FAILED",
    "RAIN",            "BATTERY_HOT", "MOTOR_HOT",       "DARK",            "SCHEDULE"};

}  // namespace

void UnattendedPart::OnRefusedOutside(const Reason& why) {
  refused_ = why.code;
  after_docking_ = false;
}

void UnattendedPart::OnDockingWithoutPosition(const Reason& why) {
  if (dockings_ >= kUnattendedDockings) return;
  ++dockings_;
  refused_ = why.code;
  after_docking_ = true;
}

void UnattendedPart::OnState(CoreAccess core, State to) {
  if (to != State::kIdle) refused_.clear();
  over_ = false;
  if (!stand_) return;
  Cancel(core, "rpc");
  stand_.reset();
}

std::string UnattendedPart::Standing(CoreFacts core) const {
  if (core.state() == State::kIdle) return core.DockContact() || !core.Busy().empty() ? "" : refused_;
  if (core.state() != State::kMowing) return "";
  const std::string& fault = core.MowingFault().code;
  const bool leaves = std::any_of(kLeavesTheDrive.begin(), kLeavesTheDrive.end(),
                                  [&fault](const char* code) { return fault == code; });
  return leaves ? fault : "";
}

bool UnattendedPart::Moved(CoreFacts core) {
  if (!core.PoseFixed() || !core.RtkFixed()) return false;
  const PoseSnapshot& pose = *core.pose();
  if (!stand_->place) stand_->place = pose;
  const PoseSnapshot& place = *stand_->place;
  return std::hypot(pose.x - place.x, pose.y - place.y) > kUnattendedMoved ||
         std::abs(std::remainder(pose.heading - place.heading, 2 * M_PI)) > kUnattendedTurned;
}

void UnattendedPart::Watch(CoreAccess core, double now_s) {
  now_ = now_s;
  wait_ = core.config().unattended_wait;
  last_ = std::max(core.config().unattended_last, wait_);
  const int pause = core.state() == State::kMowing ? core.MowingPause() : 0;
  if (core.state() == State::kMowing && pause == 0) over_ = false;
  if (core.DockContact()) dockings_ = 0;
  const std::string why = Standing(core);
  if (why.empty() || !(wait_ > 0) || !core.CanDock() || !core.dock()) {
    if (stand_) Cancel(core, "rpc");
    stand_.reset();
    return;
  }
  if (!stand_ || stand_->why != why) {
    if (stand_) Cancel(core, "rpc");
    stand_ = Stand();
    stand_->why = why;
    stand_->refused = core.state() == State::kIdle;
    stand_->begun = stand_->since = now_;
  }
  if (over_) return;
  if (core.emergency() || (pause & kPauseEmergency)) return Over(core, "emergency", "an emergency came");
  if (core.Held()) return Over(core, "hold", "an update holds it");
  if (pause & kPauseManual) return Over(core, "rpc", "the user paused it");
  if (Moved(core)) return Over(core, "moved", "someone moved it");
  if ((pause & kPauseObstacle) || (stand_->announced && !core.obstacle_part().StartProblem(true).empty())) {
    return Touched(core, "obstacle");
  }
  if (!stand_->announced && now_ > stand_->since + last_) Over(core, "", "no way home came in time");
}

bool UnattendedPart::OnBatteryLow(CoreFacts core, bool critical) {
  if (!stand_ || over_) return false;
  if (!stand_->low) stand_->low = now_;
  if (critical && !std::exchange(stand_->critical, true)) stand_->next_try = 0;
  if (stand_->announced) return true;
  // At the critical voltage it goes now or not at all.
  if (critical) return now_ >= NextTry() && Problem(core).empty();
  return now_ - *stand_->low <= last_;
}

bool UnattendedPart::TellsBattery(bool ends) {
  if (!stand_) return true;
  if (!ends && (stand_->announced || !stand_->low || now_ - *stand_->low < kUnattendedLowTold)) return false;
  return !std::exchange(stand_->low_told, true);
}

void UnattendedPart::Touched(CoreAccess core, const std::string& source) {
  touched_ = now_;
  if (source == "rpc") dockings_ = 0;
  if (!stand_ || over_) return;
  Cancel(core, source);
  stand_->since = now_;
  stand_->next_try = 0;
  stand_->told.clear();
}

void UnattendedPart::Cancel(CoreAccess core, const std::string& source) {
  if (!stand_->announced) return;
  stand_->announced.reset();
  core.AddEvent("HOME_CANCELED", {{"source", source}, {"severity", "info"}, {"resume", "user"}});
  core.Notify("The mower does not go home by itself now (" + source + ")");
}

void UnattendedPart::Over(CoreAccess core, const std::string& source, const std::string& why) {
  Cancel(core, source);
  over_ = true;
  core.Notify("The mower stays where it stands: " + why);
}

Reason UnattendedPart::Problem(CoreFacts core) {
  Reason why = core.Unsafe();
  if (why.empty()) why = core.HoldProblem();
  if (why.empty() && !core.hw().telemetry_ok) why = Reason("TELEMETRY", "No telemetry from the driver");
  if (why.empty() && core.hw().blade_may_turn) why = Reason("BLADE_RUNNING", "The blade still turns");
  if (why.empty()) why = core.PositionProblem();
  if (why.empty() && !(core.PoseFixed() && core.RtkFixed())) {
    why = Reason("POSITION_ACCURACY", "The way home by itself needs RTK fixed");
  }
  if (why.empty() && !core.HomeReachable()) why = Reason("DOCK_UNREACHABLE", "No way to the docking station");
  if (why.empty()) why = core.obstacle_part().StartProblem(true);
  return why;
}

bool UnattendedPart::Due(double now_s) const {
  if (!stand_ || over_) return false;
  if (stand_->announced) return now_s >= *stand_->announced + kUnattendedAnnounceS;
  return now_s >= NextTry();
}

std::string UnattendedPart::Cause(int minutes) const {
  if (stand_->low) return "the battery is low and nobody came";
  if (stand_->refused && after_docking_) return "the position is good enough for docking now";
  if (stand_->refused) return "the start beside the docking station was refused";
  return "nobody came for " + std::to_string(minutes) + " min";
}

double UnattendedPart::Wait() const {
  return stand_->refused ? std::min(wait_, kUnattendedRefused) : wait_;
}

double UnattendedPart::NextTry() const {
  if (!stand_->low) return std::max(stand_->since + Wait(), stand_->next_try);
  return std::max(touched_ ? *touched_ + std::min(Wait(), kUnattendedLowQuiet) : 0.0, stand_->next_try);
}

void UnattendedPart::Go(CoreAccess core, const Reason& node_problem, double now_s) {
  now_ = std::max(now_, now_s);
  if (!Due(now_)) return;
  Reason why = Problem(core);
  if (why.empty()) why = node_problem;
  if (!why.empty()) {
    Cancel(core, "refused");
    stand_->next_try = now_ + kUnattendedRetry;
    // Each reason once, not every minute.
    if (std::exchange(stand_->told, why.code) != why.code) {
      core.Notify("The mower does not go home by itself yet: " + why.message);
    }
    return;
  }
  const int minutes = static_cast<int>(std::lround((now_ - stand_->begun) / 60));
  if (!stand_->announced) {
    stand_->announced = now_;
    const auto until = std::llround(now_ + core.clock_offset() + kUnattendedAnnounceS);
    core.AddEvent("HOME_START", {{"paused_reason", stand_->why},
                                 {"minutes", minutes},
                                 {"seconds", static_cast<int>(kUnattendedAnnounceS)},
                                 {"until", static_cast<int64_t>(until)},
                                 {"severity", "info"},
                                 {"resume", "user"}});
    core.Notify("The mower goes home by itself in " + std::to_string(static_cast<int>(kUnattendedAnnounceS)) +
                " s: " + Cause(minutes));
    return;
  }
  const Reason home = Reason("UNATTENDED", "Going home: " + Cause(minutes))
                          .With("minutes", minutes)
                          .With("paused_reason", stand_->why);
  // One try, whatever comes of it.
  stand_.reset();
  refused_.clear();
  if (core.state() == State::kMowing) core.EndJob(false, true, home);
  else core.GoHome(home);
}

std::optional<WaitingData> UnattendedPart::Data(CoreFacts core) const {
  if (!stand_ || over_) return std::nullopt;
  const auto wall = [&core](double at) { return static_cast<int64_t>(std::llround(at + core.clock_offset())); };
  WaitingData data;
  data.what = "unattended";
  data.since = wall(stand_->since);
  // The earliest start: after the announcement.
  data.from = wall((stand_->announced ? *stand_->announced : NextTry()) + kUnattendedAnnounceS);
  data.until = wall(stand_->since + last_ + kUnattendedAnnounceS);
  return data;
}

}  // namespace mowbite_logic
