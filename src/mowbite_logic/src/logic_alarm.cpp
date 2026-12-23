#include "mowbite_logic/alarm_part.h"

#include <algorithm>
#include <cmath>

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

std::optional<double> OutsideBy(const std::vector<Ring>& rings, double x, double y) {
  std::optional<double> nearest;
  for (const Ring& ring : rings) {
    if (ring.size() >= 3 && InsideRing(ring, x, y)) return 0.0;
  }
  for (const Ring& ring : rings) {
    if (ring.size() < 3) continue;
    const double d = DistanceToRing(ring, x, y);
    if (!nearest || d < *nearest) nearest = d;
  }
  return nearest;
}

void AlarmPart::Watch(CoreAccess core, double now_s) {
  const bool watching = core.state() == State::kIdle && core.Busy().empty();
  if (!watching) {
    ResetWatch();
    return;
  }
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
  const bool lifted = (hw.emergency_reason & (kEmergencyLift | kEmergencyLiftMultiple)) != 0;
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
  state_ = state;
  // since stays the start of the alarm, also when moved turns into taken.
  if (state == AlarmState::kMoved) {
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

void AlarmPart::ResetWatch() {
  docked_since_.reset();
  away_since_.reset();
  docked_ = false;
  docked_at_.reset();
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
