// The standby in the core: what StandbyPart needs to know, and what waits for it.
#include <string>

#include "mowbite_logic/logic_core.h"

namespace mowbite_logic {

void LogicCore::SetStandby(bool on) {
  standby_.SetOn(on);
}

void LogicCore::OnStandbyOffered(bool offered) {
  standby_.SetOffered(offered);
}

void LogicCore::OnStandbyState(bool resting) {
  standby_.OnPlatform(resting);
}

void LogicCore::OnWatched(bool watched) {
  standby_.SetWatched(watched);
  if (watched) standby_.Use();
}

void LogicCore::OnSomeone() {
  standby_.Use();
}

bool LogicCore::StandbyAsked() const {
  return standby_.Asked();
}

void LogicCore::WatchStandby(double now_s) {
  // A pause only the user ends is a stand as well: what goes on waits until it is awake.
  const bool paused = state_ == State::kMowing && (mowing_.pause() & kPauseWaitsForUser) != 0 && !remote_.Announced();
  const bool stands = paused || (state_ == State::kIdle && Busy().empty());
  const bool quiet = stands && !schedule_.run() && !unattended_.Announced() && !Held() &&
                     alarm_.state() == AlarmState::kNone;
  const std::string before = standby_.Name();
  const bool sees = !obstacle_part_.Armed() || obstacle_part_.RunsFor(kBlindClear, now_s);
  standby_.Watch({quiet, sees, emergency_, DockContact()}, now_s);
  if (before != standby_.Name()) Notify(std::string("Standby: ") + standby_.Name());
}

Reason LogicCore::WakingProblem() const {
  if (!standby_.Waking()) return {};
  return Reason("BUSY", "The mower wakes from standby: try again in a few seconds").With("state", "waking");
}

}  // namespace mowbite_logic
