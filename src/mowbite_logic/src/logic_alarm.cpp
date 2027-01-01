#include "mowbite_logic/alarm_part.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "mowbite_logic/reasons.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

const char* AlarmStateName(AlarmState state) {
  switch (state) {
    case AlarmState::kMoved:
      return "moved";
    case AlarmState::kTaken:
      return "taken";
    case AlarmState::kNone:
      break;
  }
  return "none";
}

const char* AlarmWatchName(AlarmWatch watch) {
  switch (watch) {
    case AlarmWatch::kDock:
      return "dock";
    case AlarmWatch::kGarden:
      return "garden";
    case AlarmWatch::kNone:
      break;
  }
  return "none";
}

void AlarmPart::Watch(CoreAccess core, double now_s) {
  for (auto* until : {&siren_until_, &light_until_, &photos_fast_until_, &report_fast_until_}) {
    if (!*until || now_s < **until) continue;
    until->reset();
    ++version_;
  }
  if (resumes_ && core.hw().telemetry_ok) {
    resumes_ = false;
    report_fast_until_ = now_s + kReportFastS;
    if (!core.DockContact()) Signal(settings_.siren, settings_.light, settings_.photos, now_s);
  }
  // What began within the hours goes on after them.
  const bool begun = state_ != AlarmState::kNone || moved_unsaid_;
  if (Paused(core, now_s) || !settings_.enabled || (!within_hours_ && !begun)) {
    ResetWatch();
    return;
  }
  const State state = core.state();
  const bool idle = state == State::kIdle && core.Busy().empty();
  const bool paused = state == State::kMowing && core.MowingPause() != 0;
  if ((idle || paused) && settings_.garden) {
    WatchGarden(core, now_s, idle);
  } else {
    ResetGarden();
    if (!idle) rough_since_.reset();
    drove_ = state == State::kMowing || state == State::kDriving || state == State::kUndocking ||
             state == State::kDocking;
  }
  if (idle && settings_.dock) {
    WatchDock(core, now_s);
  } else {
    ResetDock();
  }
}

void AlarmPart::WatchGarden(CoreAccess core, double now_s, bool idle) {
  const HardwareSnapshot& hw = core.hw();
  if (!hw.telemetry_ok) return;
  if (docked_ || core.DockContact() || state_ != AlarmState::kNone) {
    ResetGarden();
    return;
  }
  const bool lifted = (hw.emergency_reason & kEmergencyLiftAny) != 0;
  const auto& pose = core.pose();
  const std::optional<double> outside = pose && pose->position_accuracy <= kTakenAccuracy
                                            ? OutsideBy(core.drivable(), pose->x, pose->y)
                                            : std::nullopt;
  if (!rests_since_) rests_since_ = now_s;
  if (!parked_) {
    if (!outside || *outside > kParkedOutside) return;
    if (!drove_ && now_s - *rests_since_ < settings_.garden_minutes * 60) return;
    parked_ = true;
  }
  const bool turns = idle && ((hw.left.ok && std::abs(hw.left.rpm) >= kRollRpm) ||
                               (hw.right.ok && std::abs(hw.right.rpm) >= kRollRpm));
  if (!turns) {
    rolls_since_.reset();
  } else if (!rolls_since_) {
    rolls_since_ = now_s;
  }
  const bool rolled = rolls_since_ && now_s - *rolls_since_ >= kRollS;
  if (lifted || rolled) handled_ = true;
  // Without a good position what was seen last stands.
  if (!outside) {
    Reason why;
    if (handled_ && TakenRoughly(core, false, now_s, &why)) Raise(core, AlarmState::kTaken, why, now_s);
    return;
  }
  rough_since_.reset();
  const double limit = settings_.distance + 2 * pose->position_accuracy;
  if (*outside <= limit) {
    out_since_.reset();
    if (lifted || turns || !handled_) {
      inside_since_.reset();
    } else if (!inside_since_) {
      inside_since_ = now_s;
    } else if (now_s - *inside_since_ >= kPutDownS) {
      handled_ = false;
    }
    return;
  }
  inside_since_.reset();
  if (!out_since_) out_since_ = now_s;
  if (!handled_ || now_s - *out_since_ < kCarriedOutS) return;
  Raise(core, AlarmState::kTaken,
        Reason("OUTSIDE_AREAS", "The mower was carried out of the drivable areas")
            .With("distance", *outside)
            .With("limit", limit),
        now_s);
}

void AlarmPart::WatchDock(CoreAccess core, double now_s) {
  Reason why;
  if ((state_ == AlarmState::kMoved || moved_unsaid_) &&
      (Taken(core, &why) || TakenRoughly(core, core.dock().has_value(), now_s, &why))) {
    Raise(core, AlarmState::kTaken, why, now_s);
    return;
  }
  const HardwareSnapshot& hw = core.hw();
  if (!hw.telemetry_ok) {
    away_since_.reset();
    return;
  }
  const bool contact = core.DockContact();
  const bool lifted = (hw.emergency_reason & kEmergencyLiftAny) != 0;
  const auto& pose = core.pose();
  const bool good = pose && pose->position_accuracy <= kTakenAccuracy;
  if (contact && !lifted) {
    if (!docked_since_) docked_since_ = now_s;
    if (now_s - *docked_since_ >= kDockedS) {
      docked_ = true;
      moved_unsaid_ = false;
    }
    if (good) docked_at_ = Point2{pose->x, pose->y};
  } else {
    docked_since_.reset();
  }
  if (contact) {
    away_since_.reset();
  } else if (!away_since_) {
    away_since_ = now_s;
  }
  if (!docked_ || moved_unsaid_ || state_ != AlarmState::kNone) return;
  if (lifted) {
    Moved(core, Reason("LIFTED", "The mower was lifted on the docking station"), now_s);
  } else if (away_since_ && now_s - *away_since_ >= kContactAwayS && good && docked_at_) {
    const double distance = std::hypot(pose->x - docked_at_->x, pose->y - docked_at_->y);
    if (distance >= kLeftDockM) {
      Moved(core,
            Reason("LEFT_DOCK", "The mower left the docking station without a command")
                .With("distance", distance)
                .With("limit", kLeftDockM),
            now_s);
    }
  }
}

void AlarmPart::Moved(CoreAccess core, const Reason& why, double now_s) {
  if (settings_.dock_lift) {
    Raise(core, AlarmState::kMoved, why, now_s);
  } else {
    moved_unsaid_ = true;
  }
}

bool AlarmPart::Taken(CoreFacts core, Reason* why) const {
  const auto& pose = core.pose();
  if (!pose || !(pose->position_accuracy <= kTakenAccuracy)) return false;
  if (const auto& dock = core.dock()) {
    const double distance = std::hypot(pose->x - dock->x, pose->y - dock->y);
    if (distance > kTakenFromDock) {
      *why = Reason("FAR_FROM_DOCK", "The mower is far from the docking station")
                 .With("distance", distance)
                 .With("limit", kTakenFromDock);
      return true;
    }
  }
  const std::optional<double> outside = OutsideBy(core.drivable(), pose->x, pose->y);
  // A station outside of the areas is no way carried yet.
  double limit = settings_.distance + 2 * pose->position_accuracy;
  if (const auto& dock = core.dock()) limit += OutsideBy(core.drivable(), dock->x, dock->y).value_or(0.0);
  if (outside && *outside > limit) {
    *why = Reason("OUTSIDE_AREAS", "The mower is outside of the drivable areas")
               .With("distance", *outside)
               .With("limit", limit);
    return true;
  }
  return false;
}

bool AlarmPart::TakenRoughly(CoreFacts core, bool from_dock, double now_s, Reason* why) {
  const auto& pose = core.pose();
  const auto& fix = core.rough_fix();
  const bool good = pose && pose->position_accuracy <= kTakenAccuracy;
  std::optional<double> distance;
  if (!good && fix && now_s - fix->time_s <= kRoughAgeS && fix->accuracy <= kRoughAccuracy) {
    distance = from_dock ? std::hypot(fix->x - core.dock()->x, fix->y - core.dock()->y)
                         : OutsideBy(core.drivable(), fix->x, fix->y);
  }
  const double limit = distance ? kTakenFromDock + 2 * fix->accuracy : 0.0;
  if (!distance || *distance <= limit) {
    rough_since_.reset();
    return false;
  }
  if (!rough_since_) rough_since_ = now_s;
  if (now_s - *rough_since_ < kCarriedOutS) return false;
  *why = (from_dock ? Reason("FAR_FROM_DOCK", "The mower is far from the docking station")
                    : Reason("OUTSIDE_AREAS", "The mower is outside of the drivable areas"))
             .With("distance", *distance)
             .With("limit", limit);
  return true;
}

void AlarmPart::Begin(CoreAccess core, AlarmState state, double now_s) {
  // since stays the start of the alarm, also when moved turns into taken.
  if (state_ == AlarmState::kNone) {
    since_.reset();
    if (core.clock_safe()) since_ = static_cast<int64_t>(std::floor(core.clock_offset() + now_s));
  }
  state_ = state;
  report_fast_until_ = now_s + kReportFastS;
  if (state == AlarmState::kTaken) moved_unsaid_ = false;
}

void AlarmPart::Raise(CoreAccess core, AlarmState state, const Reason& why, double now_s) {
  Begin(core, state, now_s);
  const bool taken = state == AlarmState::kTaken;
  Signal(settings_.siren && (taken || settings_.siren_moved), settings_.light && (taken || settings_.light_moved),
         settings_.photos && (taken || settings_.photos_moved), now_s);
  Announce(core, why, "");
}

void AlarmPart::Signal(bool siren, bool light, bool photos, double now_s) {
  if (siren) siren_until_ = now_s + settings_.siren_seconds;
  if (light) light_until_ = now_s + settings_.light_seconds;
  if (photos) {
    photos_ = true;
    photos_fast_until_ = now_s + kPhotosFastS;
  }
  if (siren || light || photos) ++version_;
}

int AlarmPart::photos_every() const {
  if (!photos_) return 0;
  return photos_fast_until_ ? settings_.photos_seconds : std::max(settings_.photos_seconds, kPhotosSlowS);
}

json AlarmPart::Report() const {
  const bool position = state_ == AlarmState::kTaken && settings_.report_position;
  const bool photos = photos_ && settings_.report_photos;
  if (!position && !photos) return nullptr;
  const int wanted = settings_.report_minutes * 60;
  return {{"seconds", report_fast_until_ ? wanted : std::max(wanted, kReportSlowS)},
          {"position", position},
          {"photos", photos}};
}

void AlarmPart::EndSignals() {
  siren_until_.reset();
  light_until_.reset();
  photos_ = false;
  photos_fast_until_.reset();
  resumes_ = false;
}

bool AlarmPart::RaiseByUser(CoreAccess core, bool siren, bool light, bool photos, double now_s,
                            const std::string& client) {
  EndSignals();
  Signal(siren, light, photos, now_s);
  ++version_;
  if (state_ == AlarmState::kTaken) return false;
  Begin(core, AlarmState::kTaken, now_s);
  Announce(core, Reason("RAISED", "The user raised the alarm"), client);
  return true;
}

bool AlarmPart::Clear(CoreAccess core, const std::string& client) {
  if (state_ == AlarmState::kNone) return false;
  state_ = AlarmState::kNone;
  since_.reset();
  EndSignals();
  Announce(core, Reason("CLEARED", "The alarm was cleared"), client);
  return true;
}

void AlarmPart::SetSettings(CoreAccess core, const AlarmSettings& settings, const std::string& client) {
  json changed = json::array();
  const json before = settings_.ToJson();
  const json now = settings.ToJson();
  for (const auto& [key, value] : now.items()) {
    if (value != before[key]) changed.push_back(key);
  }
  const bool switched = settings.enabled != settings_.enabled;
  // What was off all along ends nothing: alarm.raise may have begun it.
  if (settings_.siren && !settings.siren) siren_until_.reset();
  if (settings_.light && !settings.light) light_until_.reset();
  if (settings_.photos && !settings.photos) photos_ = false;
  settings_ = settings;
  if (switched && !settings_.enabled) Clear(core, client);
  ++version_;
  if (changed.empty()) return;
  Tell(core, {{"what", !switched ? "changed" : settings_.enabled ? "on" : "off"}, {"changed", changed}}, client);
}

void AlarmPart::TellCode(CoreAccess core, const std::string& what, double seconds, const std::string& client) {
  json details = {{"what", what}};
  if (seconds > 0) details["seconds"] = static_cast<int64_t>(seconds);
  Tell(core, std::move(details), client);
}

void AlarmPart::Tell(CoreAccess core, json details, const std::string& client) {
  details["severity"] = "info";
  details["resume"] = "auto";
  if (!client.empty()) details["client"] = client;
  core.AddEvent("ALARM_SETTINGS", std::move(details));
}

void AlarmPart::Pause(CoreAccess core, double seconds, double now_s, const std::string& client) {
  Clear(core, client);
  ResetWatch();
  const bool paused = paused_until_ || paused_wall_;
  paused_until_.reset();
  paused_wall_.reset();
  if (seconds > 0) {
    paused_until_ = now_s + seconds;
    if (core.clock_safe()) {
      paused_wall_ = static_cast<int64_t>(std::floor(core.clock_offset() + *paused_until_));
    }
    Tell(core, {{"what", "paused"}, {"seconds", static_cast<int64_t>(seconds)}}, client);
  } else if (paused) {
    Tell(core, {{"what", "resumed"}}, client);
  }
  ++version_;
}

bool AlarmPart::Paused(CoreFacts core, double now_s) {
  if (!paused_until_ && !paused_wall_) return false;
  if (!paused_until_) {
    // From before a restart: only the clock tells how much is left, never more than a pause may take.
    if (!core.clock_safe()) return false;
    const double left = static_cast<double>(*paused_wall_) - (core.clock_offset() + now_s);
    paused_until_ = now_s + (left <= kPauseMaxS ? left : 0.0);
  }
  if (now_s < *paused_until_) return true;
  paused_until_.reset();
  paused_wall_.reset();
  ++version_;
  return false;
}

json AlarmPart::PausedUntil() const {
  return paused_wall_ ? json(*paused_wall_) : json(nullptr);
}

void AlarmPart::ResetWatch() {
  ResetDock();
  ResetGarden();
  rough_since_.reset();
}

void AlarmPart::ResetDock() {
  docked_since_.reset();
  away_since_.reset();
  docked_ = false;
  docked_at_.reset();
  moved_unsaid_ = false;
}

void AlarmPart::ResetGarden() {
  drove_ = false;
  rests_since_.reset();
  parked_ = false;
  handled_ = false;
  out_since_.reset();
  rolls_since_.reset();
  inside_since_.reset();
}

void AlarmPart::Announce(CoreAccess core, const Reason& why, const std::string& client) {
  ResetWatch();
  why_ = json::object();
  if (state_ != AlarmState::kNone) {
    why_["reason"] = why.code;
    for (const char* key : {"distance", "limit"}) {
      if (why.fields.contains(key)) why_[key] = why.fields[key];
    }
  }
  ++version_;
  json details = ToJson();
  PutReason(&details, "ALARM", why);
  if (!client.empty()) details["client"] = client;
  core.AddEvent("ALARM", std::move(details));
  core.Notify(std::string("Alarm ") + AlarmStateName(state_) + ": " + why.message);
}

void AlarmPart::Restore(const json& saved) {
  if (!saved.is_object()) return;
  const auto paused = saved.find("paused_until");
  if (paused != saved.end() && paused->is_number_integer()) paused_wall_ = paused->get<int64_t>();
  const auto state = saved.find("state");
  if (state == saved.end() || !state->is_string()) return;
  const std::string name = state->get<std::string>();
  if (name == "moved") {
    state_ = AlarmState::kMoved;
  } else if (name == "taken") {
    state_ = AlarmState::kTaken;
    resumes_ = true;
  } else {
    return;
  }
  const auto since = saved.find("since");
  since_.reset();
  if (since != saved.end() && since->is_number_integer()) since_ = since->get<int64_t>();
  why_ = json::object();
  if (saved.contains("reason") && saved["reason"].is_string()) why_["reason"] = saved["reason"];
  for (const char* key : {"distance", "limit"}) {
    if (saved.contains(key) && saved[key].is_number()) why_[key] = saved[key];
  }
  ++version_;
}

json AlarmPart::Why() const {
  json out = {{"reason", nullptr}, {"distance", nullptr}, {"limit", nullptr}};
  for (const auto& [key, value] : why_.items()) out[key] = value;
  return out;
}

json AlarmPart::ToJson() const {
  return json{{"state", AlarmStateName(state_)}, {"since", since_ ? json(*since_) : json(nullptr)}};
}

}  // namespace mowbite_logic
