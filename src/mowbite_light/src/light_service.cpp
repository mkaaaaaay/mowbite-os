#include "mowbite_light/light_service.h"

#include <algorithm>
#include <map>

#include "mowbite_bridge/json_rpc.h"
#include "mowbite_hold/file_io.h"

namespace mowbite_light {

namespace {

constexpr int kProfileSchema = 1;
constexpr size_t kProfileMaxBytes = size_t{64} * 1024;
// The announcements of a mower that drives off by itself, each with the event that cancels it.
const std::map<std::string, std::string> kAnnouncements = {{"SCHEDULE_START", "SCHEDULE_START_CANCELED"},
                                                           {"CONTINUE_START", "CONTINUE_CANCELED"},
                                                           {"HOME_START", "HOME_CANCELED"},
                                                           {"REMOTE_START", "REMOTE_CANCELED"}};

RpcOutcome Invalid(std::string message) {
  return mowbite_bridge::InvalidParams(std::move(message));
}

Json QuietToJson(const LightQuiet& quiet) {
  Json out = Json::object();
  mowbite_time::QuietTimeToJson(quiet.time, &out);
  out["effect"] = quiet.off ? "off" : "dim";
  out["brightness"] = quiet.brightness;
  return out;
}

// The quiet time of q; effect and brightness left out keep their defaults.
std::optional<LightQuiet> QuietFromJson(const Json& q, mowbite_time::QuietProblem* problem) {
  const auto time = mowbite_time::QuietTimeFromJson(q, problem);
  if (!time) return std::nullopt;
  const auto effect = mowbite_time::QuietChoice(q, "effect", {"off", "dim"}, "dim", problem);
  if (!effect) return std::nullopt;
  const auto brightness = mowbite_time::QuietPercent(q, "brightness", LightQuiet{}.brightness, problem);
  if (!brightness) return std::nullopt;
  return LightQuiet{*time, *effect == "off", *brightness};
}

}  // namespace

LightService::LightService(LightConfig config) : config_(std::move(config)), profile_(DefaultProfile()) {}

std::string LightService::Load() {
  profile_ = DefaultProfile();
  quiet_ = LightQuiet{};
  if (config_.profile_path.empty()) return "";
  std::string text;
  std::string error;
  switch (mowbite_hold::ReadSmallFile(config_.profile_path, kProfileMaxBytes, &text, &error)) {
    case mowbite_hold::FileRead::kMissing: return "";
    case mowbite_hold::FileRead::kFailed: return error;
    case mowbite_hold::FileRead::kTooLarge: return config_.profile_path + " is too large";
    case mowbite_hold::FileRead::kText: break;
  }
  const Json parsed = Json::parse(text, nullptr, false);
  if (parsed.is_discarded() || !parsed.is_object()) return config_.profile_path + " is not valid JSON";
  const auto schema = parsed.find("schema");
  if (schema == parsed.end() || !schema->is_number_integer() || schema->get<int>() != kProfileSchema) {
    return config_.profile_path + " has no schema " + std::to_string(kProfileSchema);
  }
  const auto profile = ProfileFromJson(parsed.value("profile", Json()), &error);
  if (!profile) return config_.profile_path + ": " + error;
  LightQuiet quiet;
  if (parsed.contains("quiet")) {
    mowbite_time::QuietProblem problem;
    const auto read = QuietFromJson(parsed["quiet"], &problem);
    if (!read) return config_.profile_path + ": " + mowbite_time::QuietProblemData(problem).dump();
    quiet = *read;
  }
  profile_ = *profile;
  quiet_ = quiet;
  return "";
}

const std::vector<std::string>& LightService::Methods() {
  static const std::vector<std::string> methods = {"light.get_profile", "light.set_profile", "light.preview",
                                                   "light.reset", "light.set_quiet"};
  return methods;
}

std::optional<RpcOutcome> LightService::Call(const std::string& method, const Json& params, double now) {
  if (method == "light.get_profile") return GetProfile();
  if (method == "light.set_profile") return SetProfile(params);
  if (method == "light.preview") return Preview(params, now);
  if (method == "light.reset") return Reset();
  if (method == "light.set_quiet") return SetQuiet(params);
  return std::nullopt;
}

void LightService::SetRobotState(const std::string& current_state, bool emergency, bool is_charging,
                                 double battery, const std::string& sub_state) {
  state_ = current_state;
  sub_state_ = sub_state;
  emergency_ = emergency;
  if (!InEmergency()) stop_ready_until_.reset();
  charging_ = is_charging;
  battery_ = battery;
}

void LightService::SetQuietFacts(const mowbite_time::QuietFacts& facts, int64_t wall) {
  quiet_clock_.Update(quiet_.time, facts, wall);
}

void LightService::OnEvent(const Json& event, double now) {
  if (!event.is_object()) return;
  const std::string type = event.value("type", "");
  const auto announced = kAnnouncements.find(type);
  if (announced != kAnnouncements.end()) {
    const Json seconds = event.value("seconds", Json());
    const double s = seconds.is_number() ? seconds.get<double>() : 0.0;
    if (!(s > 0)) return;
    announce_until_ = now + std::min(s, kMaxAnnouncementS);
    announce_state_ = state_;
    announce_end_ = announced->second;
    announce_fixed_ = type == "REMOTE_START";
  } else if (announce_until_ && type == announce_end_) {
    announce_until_.reset();
  }
}

void LightService::OnStopPress(StopPress press, double now) {
  if (!InEmergency() || press == StopPress::kCanceled) {
    stop_ready_until_.reset();
    return;
  }
  stop_ready_until_ = now + (press == StopPress::kHeld ? kStopReadyMaxS : kStopReleasingS);
}

void LightService::OnAlarm(const Json& alarm, double now) {
  const bool on = alarm.is_object() && alarm.value("light", Json()) == true;
  if (!on) {
    alarm_until_.reset();
  } else if (!alarm_until_) {
    alarm_until_ = now + kAlarmMaxS;
  }
  const Json code = alarm.is_object() ? alarm.value("code", Json()) : Json();
  const Json presses = alarm.is_object() ? alarm.value("code_presses", Json()) : Json();
  code_ = code.is_string() ? code.get<std::string>() : "";
  const int pressed = presses.is_number_integer() ? presses.get<int>() : 0;
  if (pressed > code_presses_) code_dark_until_ = now + kPressDarkS;
  code_presses_ = pressed;
}

std::optional<Effect> LightService::CodeNow(double now) const {
  const auto effect = CodeEffect(code_);
  return effect && now < code_dark_until_ ? std::optional(Effect{}) : effect;
}

std::vector<Rgb> LightService::Frame(double now) {
  if (preview_ && now >= preview_until_) preview_.reset();
  if (!InEmergency() || (stop_ready_until_ && now >= *stop_ready_until_)) stop_ready_until_.reset();
  const bool emergency = InEmergency();
  if (announce_until_ && (now >= *announce_until_ || emergency || state_ != announce_state_)) announce_until_.reset();
  std::string key;
  Effect effect;
  if (emergency && stop_ready_until_) {
    key = "STOP_READY";
    effect = StopReadyEffect();
  } else if (const auto code = CodeNow(now); code && !state_lost_) {
    key = "CODE " + code_;
    effect = *code;
  } else if (alarm_until_ && now < *alarm_until_ && !state_lost_) {
    key = "ALARM";
    effect = AlarmEffect();
  } else if (emergency) {
    key = "EMERGENCY";
    effect = EmergencyEffect();
  } else if (announce_until_) {
    key = "SCHEDULE_START";
    effect = announce_fixed_ ? DefaultProfile().at(key) : profile_.at(key);
  } else if (preview_) {
    key = "PREVIEW " + std::to_string(previews_);
    effect = *preview_;
  } else {
    key = ShownState(state_, charging_, battery_, config_.low_battery);
    effect = profile_.at(key);
    if (quiet_clock_.Holds(quiet_.time, state_, sub_state_)) {
      if (quiet_.off) {
        effect = Effect{};
      } else {
        effect.brightness *= quiet_.brightness / 100.0;
      }
    }
  }
  if (key != shown_) {
    shown_ = key;
    shown_since_ = now;
  }
  effect.brightness *= config_.max_brightness;
  auto leds = Render(effect, config_.strips, config_.leds, now - shown_since_, battery_);
  LimitCurrent(&leds, config_.max_current_ma, config_.ma_per_channel);
  return leds;
}

RpcOutcome LightService::GetProfile() const {
  Json result{{"states", ProfileStates()},
               {"effects", EffectNames()},
               {"profile", ToJson(profile_)},
               {"defaults", ToJson(DefaultProfile())},
               {"emergency", ToJson(EmergencyEffect())},
               {"limits",
                {{"colors", kMaxColors},
                 {"min_period", kMinPeriod},
                 {"max_period", kMaxPeriod},
                 {"max_preview", kMaxPreview}}},
               {"leds", config_.leds},
               {"quiet", QuietToJson(quiet_)}};
  quiet_clock_.StatusToJson(&result);
  return {true, result, 0, "", Json()};
}

RpcOutcome LightService::SetProfile(const Json& params) {
  if (hold_until_ > 0) return RefuseInHold();
  if (!params.is_object() || !params.contains("profile")) return Invalid("params are {\"profile\": {state: effect}}");
  std::string error;
  const auto profile = ProfileFromJson(params["profile"], &error);
  if (!profile) return Invalid(error);
  error = Store(*profile, quiet_);
  if (!error.empty()) return {false, Json(), mowbite_bridge::kInternalError, error, Json()};
  profile_ = *profile;
  return {true, Json{{"profile", ToJson(profile_)}}, 0, "", Json()};
}

RpcOutcome LightService::Preview(const Json& params, double now) {
  if (!params.is_object() || !params.contains("effect")) {
    return Invalid("params are {\"effect\": effect, \"duration\": s}");
  }
  std::string error;
  const auto effect = EffectFromJson(params["effect"], &error);
  if (!effect) return Invalid(error);
  const Json duration = params.value("duration", Json(kMaxPreview));
  if (!duration.is_number() || !(duration.get<double>() > 0 && duration.get<double>() <= kMaxPreview)) {
    return Invalid("duration is more than 0 and at most " + Json(kMaxPreview).dump() + " s");
  }
  preview_ = *effect;
  preview_until_ = now + duration.get<double>();
  ++previews_;
  return {true, Json{{"duration", duration.get<double>()}, {"emergency", InEmergency()}}, 0, "", Json()};
}

RpcOutcome LightService::RefuseInHold() const {
  return {false, Json(), mowbite_bridge::kHold, "An update holds the mower. The profile changes after it",
          Json{{"reason", "HOLD"}, {"until", hold_until_}}};
}

RpcOutcome LightService::Reset() {
  if (hold_until_ > 0) return RefuseInHold();
  // The quiet time stays.
  std::string error;
  if (quiet_ == LightQuiet{}) {
    if (!config_.profile_path.empty() && !mowbite_hold::RemoveFileSynced(config_.profile_path, &error)) {
      return {false, Json(), mowbite_bridge::kInternalError, error, Json()};
    }
  } else {
    error = Store(DefaultProfile(), quiet_);
    if (!error.empty()) return {false, Json(), mowbite_bridge::kInternalError, error, Json()};
  }
  profile_ = DefaultProfile();
  preview_.reset();
  return {true, Json{{"profile", ToJson(profile_)}}, 0, "", Json()};
}

RpcOutcome LightService::SetQuiet(const Json& params) {
  if (!params.is_object() || !params.contains("quiet")) return Invalid("params are {\"quiet\": quiet time}");
  mowbite_time::QuietProblem problem;
  const auto quiet = QuietFromJson(params["quiet"], &problem);
  if (!quiet) {
    const Json data = mowbite_time::QuietProblemData(problem);
    return {false, Json(), mowbite_bridge::kInvalidParams, data["field"].get<std::string>() + ": " + problem.reason,
            data};
  }
  if (hold_until_ > 0) return RefuseInHold();
  const std::string error = Store(profile_, *quiet);
  if (!error.empty()) return {false, Json(), mowbite_bridge::kInternalError, error, Json()};
  quiet_ = *quiet;
  quiet_clock_.Update(quiet_.time);
  return {true, Json{{"quiet", QuietToJson(quiet_)}}, 0, "", Json()};
}

std::string LightService::Store(const Profile& profile, const LightQuiet& quiet) const {
  if (config_.profile_path.empty()) return "";
  const Json file = {{"schema", kProfileSchema}, {"profile", ToJson(profile)}, {"quiet", QuietToJson(quiet)}};
  std::string error;
  if (!mowbite_hold::WriteFileAtomic(config_.profile_path, file.dump(2) + "\n", &error)) return error;
  return "";
}

}  // namespace mowbite_light
