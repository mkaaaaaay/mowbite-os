// The emergency as the driver tells it and what it ends.
#include <optional>
#include <utility>

#include "mowbite_logic/logic_core.h"

namespace mowbite_logic {

bool LogicCore::Emergency() const {
  return emergency_;
}

int LogicCore::EmergencyReason() const {
  return hw_.emergency_reason | (hw_.telemetry_ok ? 0 : kEmergencyTimeoutInputs) |
         (restart_hold_ ? kEmergencyUnexpectedRestart : 0);
}

void LogicCore::UpdateEmergency(bool report) {
  const bool emergency = hw_.emergency || !hw_.telemetry_ok || restart_hold_;
  WatchDriveOn();
  // The driver sends no reason without an emergency; one that does not block is not shown either.
  reason_ = emergency ? EmergencyReason() : 0;
  remote_.OnEmergency(emergency, reason_);
  constexpr int kBoardInputs = kEmergencyLatch | kEmergencyStop | kEmergencyLiftAny | kEmergencyBumperAny;
  if (!emergency) {
    input_emergency_since_ = -1;
  } else if ((reason_ & ~kBoardInputs) != 0) {
    input_emergency_since_ = -2;
  } else if (input_emergency_since_ == -1) {
    input_emergency_since_ = hw_.time_s;
  }
  if (reason_ != logged_reason_) {
    effects_.push_back(ReasonChange{logged_reason_, reason_});
    logged_reason_ = reason_;
  }
  // The first report after the start only sets the state, it is no change worth an event.
  if (!hw_seen_) {
    hw_seen_ = report;
    if (emergency != emergency_) SetDue<ActionsChanged>(true);
    emergency_ = emergency;
    return;
  }
  if (emergency != emergency_) {
    emergency_ = emergency;
    if (emergency) recording_.DisarmTeleop();
    if (emergency) continue_.Stop(CoreAccess(*this), "emergency");
    const Reason why = EmergencyWhy(reason_);
    if (emergency && state_ == State::kDriving) CancelDrive(why);
    if (emergency && state_ == State::kMowing) Pause(kPauseEmergency, why);
    // Like OpenMower: the emergency tells, no UNDOCKING_FAILED or DOCKING_FAILED.
    if (emergency && state_ == State::kUndocking) StopUndocking(std::nullopt, why);
    if (emergency && state_ == State::kDocking) EndDocking(why);
    if (emergency && state_ == State::kCalibrating) calibration_.EndCalibration(CoreAccess(*this), why, true);
    if (emergency && state_ == State::kSetup) setup_.BladeStopped();
    if (emergency && state_ == State::kAligning) align_.Fail(CoreAccess(*this), why);
    // reason stays the bits of OpenMower; resetting is up to the user.
    json details = {{"emergency", emergency},
                    {"reason", reason_},
                    {"severity", emergency ? "error" : "info"},
                    {"resume", emergency ? "user" : "auto"}};
    release_.OnEmergencyChanged(emergency, &details);
    AddEvent("EMERGENCY", std::move(details));
    SetDue<ActionsChanged>(true);
  }
  WatchManual();
}

}  // namespace mowbite_logic
