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
  if (Paused(core, now_s)) {
    ResetWatch();
    return;
  }
  const State state = core.state();
  const bool idle = state == State::kIdle && core.Busy().empty();
  const bool paused = state == State::kMowing && core.MowingPause() != 0;
  if (idle || paused) {
    WatchGarden(core, now_s, idle);
  } else {
    ResetGarden();
    drove_ = state == State::kMowing || state == State::kDriving || state == State::kUndocking ||
             state == State::kDocking;
  }
  if (idle) {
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
    if (!drove_ && now_s - *rests_since_ < kParkedS) return;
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
  if (!outside) return;
  const double limit = kTakenOutside + 2 * pose->position_accuracy;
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
  if (state_ == AlarmState::kMoved && Taken(core, &why)) {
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
    if (now_s - *docked_since_ >= kDockedS) docked_ = true;
    if (good) docked_at_ = Point2{pose->x, pose->y};
  } else {
    docked_since_.reset();
  }
  if (contact) {
    away_since_.reset();
  } else if (!away_since_) {
    away_since_ = now_s;
  }
  if (!docked_ || state_ != AlarmState::kNone) return;
  if (lifted) {
    Raise(core, AlarmState::kMoved, Reason("LIFTED", "The mower was lifted on the docking station"), now_s);
  } else if (away_since_ && now_s - *away_since_ >= kContactAwayS && good && docked_at_) {
    const double distance = std::hypot(pose->x - docked_at_->x, pose->y - docked_at_->y);
    if (distance >= kLeftDockM) {
      Raise(core, AlarmState::kMoved,
            Reason("LEFT_DOCK", "The mower left the docking station without a command")
                .With("distance", distance)
                .With("limit", kLeftDockM),
            now_s);
    }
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
  if (outside && *outside > kTakenOutside) {
    *why = Reason("OUTSIDE_AREAS", "The mower is outside of the drivable areas")
               .With("distance", *outside)
               .With("limit", kTakenOutside);
    return true;
  }
  return false;
}

void AlarmPart::Raise(CoreAccess core, AlarmState state, const Reason& why, double now_s) {
  // since stays the start of the alarm, also when moved turns into taken.
  const bool begins = state_ == AlarmState::kNone;
  state_ = state;
  if (begins) {
    since_.reset();
    if (core.clock_safe()) since_ = static_cast<int64_t>(std::floor(core.clock_offset() + now_s));
  }
  Announce(core, why, "");
}

bool AlarmPart::Clear(CoreAccess core, const std::string& client) {
  if (state_ == AlarmState::kNone) return false;
  state_ = AlarmState::kNone;
  since_.reset();
  Announce(core, Reason("CLEARED", "The alarm was cleared"), client);
  return true;
}

void AlarmPart::Pause(CoreAccess core, double seconds, double now_s, const std::string& client) {
  Clear(core, client);
  ResetWatch();
  paused_until_.reset();
  paused_wall_.reset();
  if (seconds > 0) {
    paused_until_ = now_s + seconds;
    if (core.clock_safe()) {
      paused_wall_ = static_cast<int64_t>(std::floor(core.clock_offset() + *paused_until_));
    }
  }
  ++version_;
}

bool AlarmPart::Paused(CoreFacts core, double now_s) {
  if (!paused_until_ && !paused_wall_) return false;
  if (!paused_until_) {
    // From before a restart: only the clock tells how much is left, never more than a pause may take.
    if (!core.clock_safe()) return false;
    const double left = static_cast<double>(*paused_wall_) - (core.clock_offset() + now_s);
    paused_until_ = now_s + (left <= kPauseS ? left : 0.0);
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
}

void AlarmPart::ResetDock() {
  docked_since_.reset();
  away_since_.reset();
  docked_ = false;
  docked_at_.reset();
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
