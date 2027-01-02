#ifndef MOWBITE_LOGIC_REMOTE_PART_H
#define MOWBITE_LOGIC_REMOTE_PART_H

#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

// What a command from away (over rpc/remote, RpcRequest.remote) does differently: nobody who sent it sees the mower.
// G101: one that sets a standing mower going is announced for kAnnounceS first, then the node runs it again as one
// from home, under every check. G102: an emergency with STOP or a lift in it is released only at home.
// A command from home waits the same way, without an announcement, while the mower wakes from standby (StandbyPart).
class RemotePart {
 public:
  // A command runs between both.
  void Begin(const std::string& command, const json& params, bool away);
  void End();
  // One from away.
  bool Runs() const { return asked_ && asked_->away; }

  // The mower would drive now, nothing speaks against it: true when the command came from away and is announced
  // instead, or waits until the mower is awake. Every way a command sets a standing mower going asks here first.
  bool Announce(CoreAccess core, CommandOutcome* out);
  // Either of both is on its way.
  bool Announced() const { return announced_.has_value(); }
  bool AnnouncedAway() const { return announced_ && announced_->away; }
  std::string Command() const { return announced_ ? announced_->command.command : ""; }
  // s from now until it drives.
  double Left() const { return announced_ && announced_->until ? *announced_->until - now_ : kAnnounceS; }
  // The command is due and not carried out yet: still a start on its way.
  bool Due() const { return due_; }
  // An emergency, a hold, leaving the contacts or another state ends the announcement.
  void Watch(CoreAccess core);
  // The announcement is over and the mower awake: AlignDone with the command.
  void Tick(CoreAccess core, double now_s);
  // Any command, a button of the mower or a stop at rest: REMOTE_CANCELED with the source.
  void Cancel(CoreAccess core, const std::string& source);

  // The bits of the emergency now, 0 without one.
  void OnEmergency(bool emergency, int reason);
  // As it was at the end before (os-session.json), told before the first report.
  void RestoreHomeOnly(bool home_only) { home_only_ = home_only; }
  // STOP or a lift was in this emergency, also when both are over.
  bool HomeOnly() const { return home_only_; }

 private:
  struct Asked {
    AlignDone command;
    bool away = false;
  };
  struct Announcement {
    AlignDone command;
    bool away = false;
    State state = State::kIdle;
    bool docked = false;
    // Set by the first tick.
    std::optional<double> until;
  };

  double now_ = 0;
  std::optional<Asked> asked_;
  std::optional<Announcement> announced_;
  bool due_ = false;
  bool home_only_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_REMOTE_PART_H
