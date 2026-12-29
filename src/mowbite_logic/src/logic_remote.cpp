// Commands from away: announced before the mower drives (G101), the release of an emergency only at home (G102).
#include <cmath>
#include <string>
#include <utility>

#include "mowbite_logic/remote_part.h"

namespace mowbite_logic {

void RemotePart::Begin(const std::string& command, const json& params) {
  asked_ = AlignDone{command, params};
}

void RemotePart::End() {
  asked_.reset();
}

bool RemotePart::Announce(CoreAccess core, CommandOutcome* out) {
  if (!asked_) return false;
  announced_ = Announcement{*asked_, core.state(), core.DockContact(), std::nullopt};
  const int seconds = static_cast<int>(kAnnounceS);
  out->result["announced_s"] = seconds;
  core.AddEvent("REMOTE_START",
                {{"command", asked_->command},
                 {"seconds", seconds},
                 {"until", static_cast<int64_t>(std::llround(now_ + core.clock_offset() + kAnnounceS))},
                 {"severity", "info"},
                 {"resume", "auto"}});
  core.Notify(asked_->command + " from away: the mower drives in " + std::to_string(seconds) + " s");
  core.effects().SetDue<ActionsChanged>(true);
  return true;
}

void RemotePart::Watch(CoreAccess core) {
  if (!announced_) return;
  if (core.emergency()) {
    Cancel(core, "emergency");
  } else if (core.Held()) {
    Cancel(core, "hold");
  } else if (announced_->docked && !core.DockContact()) {
    Cancel(core, "undocked");
  } else if (core.state() != announced_->state || (core.state() == State::kMowing && core.MowingPause() == 0)) {
    Cancel(core, "state");
  }
}

void RemotePart::Tick(CoreAccess core, double now_s) {
  now_ = now_s;
  Watch(core);
  if (!announced_) return;
  if (!announced_->until) announced_->until = now_s + kAnnounceS;
  if (now_s < *announced_->until) return;
  AlignDone command = std::move(announced_->command);
  announced_.reset();
  core.effects().push_back(std::move(command));
  core.effects().SetDue<ActionsChanged>(true);
}

void RemotePart::Cancel(CoreAccess core, const std::string& source) {
  if (!announced_) return;
  const std::string command = announced_->command.command;
  announced_.reset();
  if (command == "undocking.start") {
    Reason why = core.Unsafe();
    if (why.empty()) why = core.HoldProblem();
    core.EndLeave(why.empty() ? Reason("STOPPED", "Stopped before the mower drove") : why);
  }
  core.AddEvent("REMOTE_CANCELED",
                {{"command", command}, {"source", source}, {"severity", "info"}, {"resume", "user"}});
  core.Notify("The mower does not drive for " + command + " from away (" + source + ")");
  core.effects().SetDue<ActionsChanged>(true);
}

void RemotePart::OnEmergency(bool emergency, int reason) {
  if (!emergency) {
    home_only_ = false;
  } else if ((reason & (kEmergencyStop | kEmergencyLiftAny)) != 0) {
    home_only_ = true;
  }
}

}  // namespace mowbite_logic
