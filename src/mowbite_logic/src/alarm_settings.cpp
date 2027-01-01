#include "mowbite_logic/alarm_settings.h"

#include "mowbite_api/catalog.h"

namespace mowbite_logic {

namespace {

constexpr char kAlways[] = "always";
constexpr char kNever[] = "never";

const char* From(bool moved) {
  return moved ? "moved" : "taken";
}

}  // namespace

json AlarmSettings::ToJson() const {
  json times;
  mowbite_time::QuietTimeToJson(hours, &times);
  times.erase("scope");
  if (times["mode"] == kNever) times["mode"] = kAlways;
  return {{"enabled", enabled},
          {"dock", dock},
          {"dock_lift", dock_lift},
          {"garden", garden},
          {"garden_minutes", garden_minutes},
          {"distance", distance},
          {"pause_minutes", pause_minutes},
          {"siren", siren},
          {"siren_seconds", siren_seconds},
          {"siren_from", From(siren_moved)},
          {"light", light},
          {"light_from", From(light_moved)},
          {"light_seconds", light_seconds},
          {"photos", photos},
          {"photos_from", From(photos_moved)},
          {"photos_seconds", photos_seconds},
          {"mobile", mobile},
          {"report_minutes", report_minutes},
          {"report_position", report_position},
          {"report_photos", report_photos},
          {"hours", times}};
}

bool AlarmSettings::Take(const json& change, std::string* field, std::string* reason) {
  *reason = mowbite_api::CheckParams(*mowbite_api::FindMethod("alarm.settings.set"), change, field);
  if (!reason->empty()) return false;
  AlarmSettings taken = *this;
  if (change.contains("hours")) {
    json times = change["hours"];
    if (times["mode"] == kAlways) times["mode"] = kNever;
    mowbite_time::QuietProblem problem;
    const auto parsed = mowbite_time::QuietTimeFromJson(times, &problem);
    if (!parsed) {
      *field = "hours." + problem.field;
      *reason = problem.reason;
      return false;
    }
    taken.hours = *parsed;
  }
  taken.enabled = change.value("enabled", enabled);
  taken.dock = change.value("dock", dock);
  taken.dock_lift = change.value("dock_lift", dock_lift);
  taken.garden = change.value("garden", garden);
  taken.garden_minutes = change.value("garden_minutes", garden_minutes);
  taken.distance = change.value("distance", distance);
  taken.pause_minutes = change.value("pause_minutes", pause_minutes);
  taken.siren = change.value("siren", siren);
  taken.siren_seconds = change.value("siren_seconds", siren_seconds);
  taken.siren_moved = change.value("siren_from", From(siren_moved)) == From(true);
  taken.light = change.value("light", light);
  taken.light_moved = change.value("light_from", From(light_moved)) == From(true);
  taken.light_seconds = change.value("light_seconds", light_seconds);
  taken.photos = change.value("photos", photos);
  taken.photos_moved = change.value("photos_from", From(photos_moved)) == From(true);
  taken.photos_seconds = change.value("photos_seconds", photos_seconds);
  taken.mobile = change.value("mobile", mobile);
  taken.report_minutes = change.value("report_minutes", report_minutes);
  taken.report_position = change.value("report_position", report_position);
  taken.report_photos = change.value("report_photos", report_photos);
  *this = taken;
  return true;
}

std::optional<AlarmSettings> AlarmSettings::Read(const json& saved) {
  AlarmSettings settings;
  std::string field;
  std::string reason;
  return settings.Take(saved, &field, &reason) ? std::optional(settings) : std::nullopt;
}

bool AlarmSettings::Watches(const mowbite_time::QuietState& state) const {
  return hours.mode == mowbite_time::QuietMode::kNever || state.now || !state.off_reason.empty();
}

}  // namespace mowbite_logic
