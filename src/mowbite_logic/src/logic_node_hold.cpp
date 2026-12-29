// The hold of the updater at the node: system.hold, hold.json across a restart, its end and mowbite/hold; the note of
// a way back of the data and the lock of the drive-on and the tries of docking across a restart.
#include <string>
#include <utility>

#include "logic_node.h"

namespace mowbite_logic {

namespace {

// mowbite/hold goes out again this often while nothing changes.
constexpr double kHoldMirrorS = 30.0;

// waiting of robot_state in an answer: null without, from null while it is not known.
json WaitingJson(const std::optional<WaitingData>& waiting) {
  if (!waiting) return nullptr;
  return {{"for", waiting->what},
          {"since", waiting->since},
          {"from", waiting->from ? json(*waiting->from) : json()},
          {"until", waiting->until}};
}

// leave of system.hold: how far undocking.start is, null without one since the start.
json LeaveJson(const std::optional<LeaveData>& leave) {
  if (!leave) return nullptr;
  const bool failed = !leave->going && !leave->left;
  return {{"owner", leave->owner},
          {"step", leave->going ? "leaving" : failed ? "failed" : "left"},
          {"reason", failed ? json(leave->why.code) : json()},
          {"message", failed ? json(leave->why.message) : json()}};
}

}  // namespace

// system.hold {"seconds": 0..1800, "owner"} of the updater: granted only in IDLE with nothing on its way; 0 lets go and
// a new call replaces the old one, a hold of a named owner only for that owner. A hold that stands is renewed also
// shortly before a start of the schedule, and a call that is not granted leaves it as it is. Without seconds nothing
// changes. The answer holds what the gate of the updater looks at.
void LogicNode::OnSystemHold(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  const json params = request.params.empty() ? json() : json::parse(request.params, nullptr, false);
  if (params.is_null() || (params.is_object() && !params.contains("seconds"))) {
    mowbite_msgs::msg::RpcResponse msg;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      msg.result = HoldAnswerLocked().dump();
    }
    msg.id = request.id;
    rpc_response_pub_->publish(msg);
    return;
  }
  const auto seconds = params.is_object() ? params["seconds"] : json();
  if (!seconds.is_number_integer() || seconds.get<int64_t>() < 0 ||
      seconds.get<int64_t>() > mowbite_hold::kMaxHoldSeconds) {
    PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS,
                    "seconds: a whole number from 0 to " + std::to_string(mowbite_hold::kMaxHoldSeconds));
    return;
  }
  const json named = params.contains("owner") ? params["owner"] : json();
  if (!named.is_null() && (!named.is_string() || named.get<std::string>().empty() ||
                           named.get<std::string>().size() > mowbite_hold::kMaxHoldOwner)) {
    PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS,
                    "owner: a name of 1 to " + std::to_string(mowbite_hold::kMaxHoldOwner) + " bytes");
    return;
  }
  const std::string owner = named.is_string() ? named.get<std::string>() : "";
  const int64_t wanted = seconds.get<int64_t>();
  std::string error;
  json answer;
  bool schedule_blocks = false;
  bool granted = false;
  bool of_another = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = MonotonicSeconds();
    const int64_t wall = WallSeconds();
    schedule_blocks = ScheduleBlocksHoldLocked(wall);
    of_another = hold_.OfAnother(owner, t);
    if (of_another) {
      // Stays as it is.
    } else if (wanted > 0 && core_.View().HoldAllowed() && !schedule_blocks) {
      const mowbite_hold::HoldRecord record{wall + wanted, wall, owner};
      if (hold_path_.empty() || mowbite_hold::WriteHoldFile(hold_path_, record, &error)) {
        hold_.Start(record, t, wall);
        core_.Call<&LogicCore::SetHold>(record.until);
        granted = true;
      }
    } else if (wanted == 0 && (hold_path_.empty() || mowbite_hold::RemoveHoldFile(hold_path_, &error))) {
      hold_.Clear();
      core_.Call<&LogicCore::SetHold>(0);
    }
    if (error.empty()) answer = HoldAnswerLocked();
  }
  if (!error.empty()) {
    RCLCPP_ERROR(get_logger(), "system.hold %lld: %s", static_cast<long long>(wanted), error.c_str());
    PublishRpcError(request.id, RpcError::ERROR_INTERNAL, "Cannot change the hold: " + error);
  } else {
    const int64_t until = answer["hold_until"].get<int64_t>();
    if (granted) {
      RCLCPP_INFO(get_logger(), "system.hold: held for %lld s until %lld (unix s), nothing starts",
                  static_cast<long long>(wanted), static_cast<long long>(until));
    } else if (of_another) {
      RCLCPP_WARN(get_logger(), "system.hold %lld: not granted, %s holds until %lld (unix s)",
                  static_cast<long long>(wanted), answer["owner"].dump().c_str(), static_cast<long long>(until));
    } else if (wanted > 0 && schedule_blocks) {
      RCLCPP_WARN(get_logger(), "system.hold %lld: not granted, the schedule starts at %s (unix s)",
                  static_cast<long long>(wanted), answer["next_start"].dump().c_str());
    } else if (wanted > 0 && until > 0) {
      RCLCPP_WARN(get_logger(), "system.hold %lld: not renewed, held until %lld (unix s) as before",
                  static_cast<long long>(wanted), static_cast<long long>(until));
    } else if (wanted > 0) {
      RCLCPP_WARN(get_logger(), "system.hold %lld: not granted, the mower is %s %s", static_cast<long long>(wanted),
                  answer["state"].get<std::string>().c_str(), answer["sub_state"].get<std::string>().c_str());
    } else {
      RCLCPP_INFO(get_logger(), "system.hold 0: no hold");
    }
    mowbite_msgs::msg::RpcResponse msg;
    msg.result = answer.dump();
    msg.id = request.id;
    rpc_response_pub_->publish(msg);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hold_mirror_due_ = true;
  }
  Step();
  MirrorHold();
}

// Called with the mutex held.
json LogicNode::HoldAnswerLocked() const {
  const RobotStateData state = core_.View().RobotState();
  const bool scheduled = ScheduleBlocksHoldLocked(WallSeconds());
  const int64_t until = HoldUntilLocked();
  const bool owned = until > 0 && hold_.record() && !hold_.record()->owner.empty();
  return json{{"state", state.state},
              {"is_charging", state.is_charging},
              {"hold_until", until},
              {"owner", owned ? json(hold_.record()->owner) : json()},
              {"sub_state", state.sub_state},
              {"idle", core_.View().HoldAllowed() && !scheduled},
              {"emergency_reason", state.emergency_reason},
              {"next_start", next_start_ > 0 ? json(next_start_) : json()},
              {"scheduled_start", scheduled},
              {"waiting", WaitingJson(state.waiting)},
              {"leave", LeaveJson(core_.View().Leave())}};
}

// In front of the station for undocking.start the core holds by itself: that hold goes into its file, for the driver
// and the host. Without the file it ends, and the host does not go on.
void LogicNode::HoldAfterLeave() {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::optional<LeaveData>& leave = core_.View().Leave();
  if (!leave || !leave->left || HoldUntilLocked() == 0 || hold_.record()) return;
  const int64_t wall = WallSeconds();
  const mowbite_hold::HoldRecord record{wall + leave->hold_s, wall, leave->owner};
  std::string error;
  hold_mirror_due_ = true;
  if (!hold_path_.empty() && !mowbite_hold::WriteHoldFile(hold_path_, record, &error)) {
    RCLCPP_ERROR(get_logger(), "The hold after leaving the docking station: %s", error.c_str());
    core_.Call<&LogicCore::SetHold>(0);
    return;
  }
  hold_.Start(record, MonotonicSeconds(), wall);
  core_.Call<&LogicCore::SetHold>(record.until);
  RCLCPP_INFO(get_logger(), "In front of the docking station, held for %lld s until %lld (unix s)",
              static_cast<long long>(leave->hold_s), static_cast<long long>(record.until));
}

// unix s while the logic holds, else 0. Called with the mutex held.
int64_t LogicNode::HoldUntilLocked() const {
  return core_.View().HoldUntil();
}

// A change of data in the hold of the logic: a rollback of the update would drop it without a word. The driver's own
// hold, still shown for up to 0.5 s after it ended, refuses none. Called with the mutex held.
void LogicNode::PublishHoldRefusal(const std::string& id, const std::string& what) {
  const int64_t until = HoldUntilLocked();
  PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_HOLD, "An update holds the mower. " + what,
                  json{{"reason", "HOLD"}, {"until", until}}.dump());
}

// A hold from before the restart stands for what is left of it, at most kMaxHoldSeconds from now; a file that cannot
// be read holds as long and is removed after it, like the drivers hold until it is gone.
void LogicNode::RestoreHold() {
  if (hold_path_.empty()) return;
  const mowbite_hold::HoldFile file = mowbite_hold::ReadHoldFile(hold_path_);
  if (file.state == mowbite_hold::HoldFile::State::kMissing) return;
  const double t = MonotonicSeconds();
  const int64_t wall = WallSeconds();
  if (file.state == mowbite_hold::HoldFile::State::kUnreadable) {
    RCLCPP_ERROR(get_logger(), "%s: held for %lld s, then it is removed", file.error.c_str(),
                 static_cast<long long>(mowbite_hold::kMaxHoldSeconds));
    hold_.Start({wall + mowbite_hold::kMaxHoldSeconds, wall}, t, wall);
  } else {
    hold_.Start(file.record, t, wall);
  }
  if (!hold_.Active(t)) return;
  core_.Call<&LogicCore::SetHold>(hold_.record()->until);
  RCLCPP_INFO(get_logger(), "Held for an update until %lld (unix s): nothing starts",
              static_cast<long long>(hold_.record()->until));
}

// The hold ran out: S3 lets go and the file goes, again at the next tick if it cannot. Another hold in the file by then
// (the host writes it for the driver where no answer comes from here) takes its place. Called with the mutex held.
void LogicNode::ExpireHoldLocked(double t) {
  if (!hold_.record() || hold_.Active(t)) return;
  if (!hold_path_.empty()) {
    const int64_t wall = WallSeconds();
    const mowbite_hold::HoldFile file = mowbite_hold::ReadHoldFile(hold_path_);
    if (file.state == mowbite_hold::HoldFile::State::kRecord &&
        mowbite_hold::HoldText(file.record) != mowbite_hold::HoldText(*hold_.record()) &&
        mowbite_hold::HoldSeconds(file.record, wall) > 0) {
      hold_.Start(file.record, t, wall);
      core_.Call<&LogicCore::SetHold>(file.record.until);
      hold_mirror_due_ = true;
      RCLCPP_INFO(get_logger(), "Hold goes on until %lld (unix s), as written into its file meanwhile",
                  static_cast<long long>(file.record.until));
      return;
    }
  }
  if (core_.View().HoldUntil() > 0) {
    core_.Call<&LogicCore::SetHold>(0);
    hold_mirror_due_ = true;
    RCLCPP_INFO(get_logger(), "Hold ended: its time ran out");
  }
  std::string error;
  if (!hold_path_.empty() && !mowbite_hold::RemoveHoldFile(hold_path_, &error)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "Hold: %s", error.c_str());
    return;
  }
  hold_.Clear();
}

void LogicNode::PublishHoldIfChanged() {
  std_msgs::msg::Int64 msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.data = HoldUntilLocked();
    if (published_hold_ == msg.data) return;
    published_hold_ = msg.data;
  }
  hold_pub_->publish(msg);
}

// mowbite/hold for scheduler.sh, the planner, App and HA, the OS its only writer on its host: {"until"} retained while
// held, again every kHoldMirrorS, and empty once after it and after the start. It waits for the bridge.
void LogicNode::MirrorHold() {
  if (publish_pub_->get_subscription_count() == 0) return;
  mowbite_msgs::msg::MqttPublish msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = MonotonicSeconds();
    const int64_t until = HoldUntilLocked();
    if (!hold_mirror_due_ && (until == 0 || t - hold_mirrored_s_ < kHoldMirrorS)) return;
    hold_mirror_due_ = false;
    hold_mirrored_s_ = t;
    msg.payload = until > 0 ? json{{"until", until}}.dump() : "";
  }
  msg.topic = "mowbite/hold";
  msg.retain = true;
  publish_pub_->publish(msg);
}

// The note data_store.py left after a way back of the data; one that cannot be read locks like one with confirm.
void LogicNode::RestoreDataRollback() {
  if (data_rollback_path_.empty()) return;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(data_rollback_path_, 4096, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  json note = read == mowbite_hold::FileRead::kText ? json::parse(text, nullptr, false) : json();
  if (!note.is_object()) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s: mowing waits for data.rollback.confirm",
                 data_rollback_path_.c_str(), error.empty() ? "" : (": " + error).c_str());
    note = json{{"confirm", true}};
  }
  core_.Call<&LogicCore::SetDataRollback>(note);
  if (core_.View().DataRollbackOpen()) {
    RCLCPP_WARN(get_logger(), "The data went back to an older backup and its map changed since the update: nothing "
                              "mows by itself until data.rollback.confirm");
  }
}

// The lock of the drive-on from before the restart; a file that cannot be read locks without a place.
void LogicNode::RestoreDriveOnLock() {
  if (data_dir_.empty()) return;
  drive_on_path_ = data_dir_ + "/" + kDriveOnLockFile;
  drive_on_saved_ = DriveOnLockText(DriveOnLock());
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(drive_on_path_, 4096, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  if (read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s", drive_on_path_.c_str(),
                 error.empty() ? "" : (": " + error).c_str());
    text.clear();
  }
  const DriveOnLock lock = ParseDriveOnLock(text);
  drive_on_saved_ = text;
  if (!lock.locked) return;
  core_.Call<&LogicCore::RestoreDriveOnLock>(lock.place.has_value(), lock.place ? lock.place->first : 0.0,
                                             lock.place ? lock.place->second : 0.0);
  if (lock.place) {
    RCLCPP_INFO(get_logger(), "No drive-on until %.1f m from (%.2f, %.2f): locked by an emergency before the restart",
                kDriveOnFreeM, lock.place->first, lock.place->second);
  } else {
    RCLCPP_INFO(get_logger(), "No drive-on until %.1f m from the first good position: locked before the restart",
                kDriveOnFreeM);
  }
}

// drive-on-lock.json follows the lock of the core; a write that failed is queued again. Without the mutex.
void LogicNode::SaveDriveOnLockIfChanged() {
  if (drive_on_path_.empty() || !writer_) return;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    text = DriveOnLockText(core_.View().DriveOnLockNow());
    if (text == drive_on_saved_ && !drive_on_failed_.exchange(false)) return;
    drive_on_saved_ = text;
  }
  writer_->Submit(drive_on_path_, text);
}

// The tries of docking from before the restart; a file that cannot be read starts an empty one.
void LogicNode::RestoreDockingHistory() {
  if (data_dir_.empty()) return;
  docking_history_path_ = data_dir_ + "/" + DockingHistory::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read =
      mowbite_hold::ReadSmallFile(docking_history_path_, 2 * DockingHistory::kMaxBytes, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  if (read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s", docking_history_path_.c_str(),
                 error.empty() ? "" : (": " + error).c_str());
    return;
  }
  core_.Call<&LogicCore::RestoreDockingHistory>(ParseDockingHistory(text));
  // Written again only once a try ends.
  docking_history_saved_ = core_.View().DockingHistoryNow().version();
}

// docking_history.jsonl follows the ring of the core; a write that failed is queued again. Without the mutex.
void LogicNode::SaveDockingHistoryIfChanged() {
  if (docking_history_path_.empty() || !writer_) return;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const DockingHistory& history = core_.View().DockingHistoryNow();
    if (history.version() == docking_history_saved_ && !docking_history_failed_.exchange(false)) return;
    docking_history_saved_ = history.version();
    text = history.Text();
  }
  writer_->Submit(docking_history_path_, std::move(text));
}

// data.rollback.confirm: the note goes first, then the lock; a note that cannot be removed keeps it.
void LogicNode::OnDataRollbackConfirm(const mowbite_msgs::msg::RpcRequest& request) {
  std::string error;
  bool released = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released = core_.View().DataRollback().is_object();
    if (released && !mowbite_hold::RemoveFileSynced(data_rollback_path_, &error)) released = false;
    if (released) core_.Call<&LogicCore::SetDataRollback>(json());
  }
  if (!error.empty()) {
    RCLCPP_ERROR(get_logger(), "data.rollback.confirm: %s", error.c_str());
    PublishRpcError(request.id, mowbite_msgs::msg::RpcError::ERROR_INTERNAL, "Cannot remove the note: " + error);
    return;
  }
  if (released) RCLCPP_INFO(get_logger(), "data.rollback.confirm: the map is confirmed, mowing by itself is free");
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = json{{"released", released}}.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

void LogicNode::PublishDataRollbackIfChanged() {
  std_msgs::msg::Bool msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.data = core_.View().DataRollbackOpen();
    if (published_data_rollback_ == msg.data) return;
    published_data_rollback_ = msg.data;
  }
  data_rollback_pub_->publish(msg);
}

}  // namespace mowbite_logic
