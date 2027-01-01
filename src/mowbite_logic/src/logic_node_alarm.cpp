// The alarm at the node: alarm.json over a restart, the methods alarm.*, the settings with their hours, and logic/alarm
// for mowbite_net and mowbite_sound with the last position of the GNSS receiver in WGS84.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "logic_node.h"

namespace mowbite_logic {

namespace {

// s between two messages on logic/alarm while there is an alarm, for a position that moves.
constexpr int kAlarmPeriodS = 10;
// s between two positions without RTK fixed for the core.
constexpr double kRoughPeriodS = 1;

}  // namespace

void LogicNode::SetUpAlarm() {
  alarm_pub_ = create_publisher<std_msgs::msg::String>("logic/alarm", LatchedQos(1));
  alarm_timer_ = create_wall_timer(std::chrono::seconds(kAlarmPeriodS), [this] { PublishAlarm(); });
  alarm_hours_ = std::make_unique<mowbite_time::QuietSource>(
      *this, [this](const mowbite_time::QuietFacts& facts, int64_t wall) {
        std::lock_guard<std::mutex> lock(mutex_);
        alarm_clock_.Update(alarm_settings_.hours, facts, wall);
        SetAlarmHours(alarm_clock_.state());
      });
  PublishAlarm();
}

// The alarm from before the restart; a file that cannot be read leaves none.
void LogicNode::RestoreAlarm() {
  LoadAlarmSettings();
  LoadAlarmCode();
  if (data_dir_.empty()) return;
  alarm_path_ = data_dir_ + "/" + AlarmPart::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(alarm_path_, 4096, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  if (read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s", alarm_path_.c_str(), error.empty() ? "" : (": " + error).c_str());
    return;
  }
  core_.Call<&LogicCore::RestoreAlarm>(json::parse(text, nullptr, false));
  alarm_saved_ = core_.View().Alarm().version();
  if (core_.View().Alarm().state() != AlarmState::kNone) {
    RCLCPP_WARN(get_logger(), "The alarm stands: %s", AlarmStateName(core_.View().Alarm().state()));
  }
}

// alarm.json follows the alarm of the core, logic/alarm with it; a write that failed is queued again, that of the
// settings too. Without the mutex.
void LogicNode::SaveAlarmIfChanged() {
  if (alarm_settings_failed_.exchange(false)) SaveAlarmSettings();
  if (alarm_code_failed_.exchange(false)) SaveAlarmCode();
  std::string text;
  bool shown = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shown = alarm_code_.Tick(MonotonicSeconds());
  }
  if (shown) PublishAlarm();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const AlarmPart& alarm = core_.View().Alarm();
    if (alarm.version() == alarm_saved_ && !alarm_failed_.exchange(false)) return;
    alarm_saved_ = alarm.version();
    json file = alarm.ToJson();
    file.update(alarm.Why());
    file["paused_until"] = alarm.PausedUntil();
    text = file.dump();
  }
  if (!alarm_path_.empty() && writer_) writer_->Submit(alarm_path_, text);
  PublishAlarm();
}

// {state, since, reason, distance, limit, watch, paused_until, siren, light, photos, mobile, report, code,
// code_presses, position}: position {lat, lon, accuracy m, t unix s of it} only with an alarm, a datum and a
// solution of the receiver, else null. Called with the mutex held.
json LogicNode::AlarmJsonLocked() const {
  json out = core_.View().Alarm().ToJson();
  out.update(core_.View().Alarm().Why());
  out["watch"] = AlarmWatchName(core_.View().Alarm().watch());
  out["paused_until"] = core_.View().Alarm().PausedUntil();
  out["siren"] = core_.View().Alarm().siren();
  out["light"] = core_.View().Alarm().light();
  const int photos = core_.View().Alarm().photos_every();
  out["photos"] = photos > 0 ? json(photos) : json();
  out["mobile"] = core_.View().Alarm().mobile();
  out["report"] = core_.View().Alarm().Report();
  out["code"] = alarm_code_.shown().empty() ? json() : json(alarm_code_.shown());
  out["code_presses"] = alarm_code_.presses();
  out["position"] = nullptr;
  if (core_.View().Alarm().state() == AlarmState::kNone || !frame_ || !alarm_fix_) return out;
  const mowbite_gnss::Geodetic where = frame_->ToGeodetic(alarm_fix_->x, alarm_fix_->y, 0.0);
  if (!std::isfinite(where.lat) || !std::isfinite(where.lon)) return out;
  const double age = MonotonicSeconds() - alarm_fix_->t;
  const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  out["position"] = json{{"lat", where.lat},
                         {"lon", where.lon},
                         {"accuracy", alarm_fix_->accuracy},
                         {"t", static_cast<int64_t>(std::floor(wall - age))}};
  return out;
}

// The localization follows RTK fixed only, which a mower driven off soon has no more: the alarm takes any solution.
void LogicNode::SeeAlarmFix(const mowbite_msgs::msg::GnssFix& msg) {
  using Fix = mowbite_msgs::msg::GnssFix;
  if (msg.solution == Fix::NONE || msg.solution == Fix::DEAD_RECKONING) return;
  if (!std::isfinite(msg.x) || !std::isfinite(msg.y) || !std::isfinite(msg.accuracy)) return;
  const double now = MonotonicSeconds();
  std::lock_guard<std::mutex> lock(mutex_);
  alarm_fix_ = AlarmFix{msg.x, msg.y, msg.accuracy, now};
  if (msg.solution == Fix::RTK_FIXED || now - rough_told_ < kRoughPeriodS) return;
  rough_told_ = now;
  core_.Call<&LogicCore::OnRoughFix>(msg.x, msg.y, msg.accuracy);
}

// logic/alarm when it changed: on a change of the alarm and, while there is one, every kAlarmPeriodS.
void LogicNode::PublishAlarm() {
  std_msgs::msg::String msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.data = AlarmJsonLocked().dump();
    if (msg.data == alarm_published_) return;
    alarm_published_ = msg.data;
  }
  alarm_pub_->publish(msg);
}

void LogicNode::OnAlarmGet(const mowbite_msgs::msg::RpcRequest& request) {
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.result = AlarmJsonLocked().dump();
  }
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

void LogicNode::OnAlarmClear(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!ReadMethodParams(request, &params)) return;
  bool cleared;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cleared = core_.Call<&LogicCore::ClearAlarm>(params.value("client", ""));
  }
  if (cleared) RCLCPP_INFO(get_logger(), "alarm.clear: the alarm is cleared");
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = json{{"cleared", cleared}}.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

void LogicNode::OnAlarmRaise(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!ReadMethodParams(request, &params)) return;
  bool raised;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    raised = core_.Call<&LogicCore::RaiseAlarm>(params.value("siren", true), params.value("light", true),
                                                params.value("photos", alarm_settings_.photos), MonotonicSeconds(),
                                                params.value("client", ""));
  }
  RCLCPP_INFO(get_logger(), "alarm.raise: %s", raised ? "the alarm stands" : "its signals begin anew");
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = json{{"raised", raised}}.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

bool LogicNode::AlarmTakesPress(Button button, Press press) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!AlarmTakesPressLocked(button, press)) return false;
    core_.Call<&LogicCore::OnTouched>();
  }
  PublishAlarm();
  Step();
  return true;
}

bool LogicNode::AlarmTakesPressLocked(Button button, Press press) {
  const double now = MonotonicSeconds();
  const bool rests = core_.View().Rests();
  switch (alarm_code_.Press(button, press, rests, now)) {
    case CodePress::kNone:
      break;
    case CodePress::kRight:
      RCLCPP_INFO(get_logger(), "The code at the buttons pauses the alarm");
      core_.Call<&LogicCore::PauseAlarm>(alarm_settings_.pause_minutes * 60.0, now, kButtonClient);
      return true;
    case CodePress::kLocked:
      RCLCPP_WARN(get_logger(), "Too many wrong codes at the buttons, none is taken for %.0f s", alarm_code_.lock_s());
      core_.Call<&LogicCore::TellAlarmCode>("code_locked", alarm_code_.lock_s(), kButtonClient);
      return true;
    case CodePress::kTaken:
    case CodePress::kWrong:
      return true;
  }
  // At rest every command of these buttons but the pause sets the mower moving.
  if (!rests || !alarm_code_.set() || core_.View().Alarm().state() == AlarmState::kNone) return false;
  const std::string name = core_.View().ButtonCommand(button, press);
  return !name.empty() && name != "mowing.pause";
}

// All or nothing. The code is in no answer, event or line of the log.
void LogicNode::OnAlarmCodeSet(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  json params;
  if (!ReadMethodParams(request, &params)) return;
  const auto names = params["code"].get<std::vector<std::string>>();
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (core_.View().HoldUntil() > 0) {
      PublishHoldRefusal(request.id, "The code changes after it");
      return;
    }
    const bool had = alarm_code_.set();
    const bool buttons = has_buttons_ || names.empty();
    if (!buttons || !alarm_code_.Set(names)) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS,
                      buttons ? "code: 4 to 10 of code_buttons, power at most three times, or [] for none"
                              : "code: the mower has no buttons",
                      json{{"field", "code"}, {"reason", buttons ? "value" : "no_buttons"}}.dump());
      return;
    }
    if (had || alarm_code_.set()) {
      core_.Call<&LogicCore::TellAlarmCode>(alarm_code_.set() ? "code_set" : "code_removed", 0.0,
                                            params.value("client", ""));
    }
    msg.result = json{{"code_set", alarm_code_.set()}}.dump();
  }
  SaveAlarmCode();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

void LogicNode::LoadAlarmCode() {
  if (data_dir_.empty()) return;
  alarm_code_path_ = data_dir_ + "/" + AlarmCode::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(alarm_code_path_, 4096, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  const json saved = json::parse(text, nullptr, false);
  std::vector<std::string> names;
  bool ok = read == mowbite_hold::FileRead::kText && saved.is_object() && saved.contains("code") &&
            saved["code"].is_array();
  for (size_t i = 0; ok && i < saved["code"].size(); ++i) {
    ok = saved["code"][i].is_string();
    if (ok) names.push_back(saved["code"][i].get<std::string>());
  }
  if (!ok || !alarm_code_.Set(names)) {
    RCLCPP_ERROR(get_logger(), "%s is not valid, the alarm has no code", alarm_code_path_.c_str());
  }
}

// In the writer thread. Without the mutex.
void LogicNode::SaveAlarmCode() {
  if (alarm_code_path_.empty() || !writer_) return;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    text = json{{"code", alarm_code_.names()}}.dump() + "\n";
  }
  writer_->Submit(alarm_code_path_, std::move(text));
}

json LogicNode::AlarmSettingsAnswerLocked() const {
  json out = alarm_settings_.ToJson();
  out["code_set"] = alarm_code_.set();
  out["code_buttons"] = has_buttons_ ? json(mowbite_api::AlarmCodeButtons()) : json::array();
  return out;
}

void LogicNode::OnAlarmPause(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!ReadMethodParams(request, &params)) return;
  int64_t seconds = 0;
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seconds = std::clamp<int64_t>(params.value("seconds", int64_t{alarm_settings_.pause_minutes} * 60), 0,
                                  AlarmPart::kPauseMaxS);
    core_.Call<&LogicCore::PauseAlarm>(static_cast<double>(seconds), MonotonicSeconds(), params.value("client", ""));
    msg.result = json{{"seconds", seconds}, {"paused_until", core_.View().Alarm().PausedUntil()}}.dump();
  }
  RCLCPP_INFO(get_logger(), "alarm.pause: nothing is watched for %d s", static_cast<int>(seconds));
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

// Before the node runs. A file that does not fit leaves the settings as they come.
void LogicNode::LoadAlarmSettings() {
  if (data_dir_.empty()) return;
  const std::string path = alarm_settings_path_ = data_dir_ + "/params/" + AlarmPart::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(path, 4096, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  std::string field;
  if (read == mowbite_hold::FileRead::kText &&
      !alarm_settings_.Take(json::parse(text, nullptr, false), &field, &error)) {
    error = field + ": " + error;
  }
  if (!error.empty() || read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s is not valid (%s), the alarm watches as it comes", path.c_str(), error.c_str());
    return;
  }
  core_.Call<&LogicCore::RestoreAlarmSettings>(alarm_settings_.ToJson());
}

// In the writer thread, the mower may be driving. Without the mutex.
void LogicNode::SaveAlarmSettings() {
  if (alarm_settings_path_.empty() || !writer_) return;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    text = alarm_settings_.ToJson().dump(2) + "\n";
  }
  writer_->Submit(alarm_settings_path_, std::move(text));
}

// Called with the mutex held.
void LogicNode::SetAlarmHours(const mowbite_time::QuietState& state) {
  const bool within = alarm_settings_.Watches(state);
  if (within == alarm_within_hours_) return;
  alarm_within_hours_ = within;
  core_.Call<&LogicCore::SetAlarmHours>(within);
}

void LogicNode::OnAlarmSettingsGet(const mowbite_msgs::msg::RpcRequest& request) {
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.result = AlarmSettingsAnswerLocked().dump();
  }
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

// All or nothing.
void LogicNode::OnAlarmSettingsSet(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  json params;
  if (!ReadMethodParams(request, &params)) return;
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (core_.View().HoldUntil() > 0) {
      PublishHoldRefusal(request.id, "The alarm changes after it");
      return;
    }
    AlarmSettings changed = alarm_settings_;
    std::string field;
    std::string error;
    if (!changed.Take(params, &field, &error)) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, field + ": " + error,
                      json{{"field", field}, {"reason", error}}.dump());
      return;
    }
    alarm_settings_ = changed;
    core_.Call<&LogicCore::SetAlarmSettings>(changed.ToJson(), params.value("client", ""));
    alarm_clock_.Update(changed.hours);
    SetAlarmHours(alarm_clock_.state());
    msg.result = AlarmSettingsAnswerLocked().dump();
  }
  SaveAlarmSettings();
  RCLCPP_INFO(get_logger(), "alarm.settings.set: %s", msg.result.c_str());
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

}  // namespace mowbite_logic
