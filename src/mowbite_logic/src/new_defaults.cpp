#include "mowbite_logic/new_defaults.h"

#include <utility>

namespace mowbite_logic {

NewDefaults::NewDefaults(const std::optional<std::string>& settings, const std::optional<std::string>& kept) {
  if (settings) {
    json parsed = json::parse(*settings, nullptr, false);
    if (parsed.is_object()) settings_ = std::move(parsed);
  }
  if (!kept) return;
  const json parsed = json::parse(*kept, nullptr, false);
  if (!parsed.is_object() || !parsed.contains("taken") || !parsed["taken"].is_object()) {
    for (const NewDefault& entry : kNewDefaults) taken_[entry.setting] = entry.now;
    return;
  }
  taken_ = parsed["taken"];
  if (!parsed.contains("notices") || !parsed["notices"].is_array()) return;
  for (const json& notice : parsed["notices"]) {
    if (notice.is_object() && notice.contains("setting") && notice["setting"].is_string() &&
        notice.contains("reason") && notice["reason"].is_string() && notice.contains("value") &&
        notice["value"].is_number()) {
      notices_.push_back(notice);
    }
  }
}

std::optional<NewDefaults::Step> NewDefaults::Due(const NewDefault& entry) const {
  if (taken_.contains(entry.setting)) return std::nullopt;
  Step step;
  const auto saved = settings_.find(entry.setting);
  if (saved != settings_.end() && saved->is_number()) step.before = *saved;
  step.save = step.before.is_number() && step.before.get<double>() == entry.before;
  step.changed = step.save || step.before.is_null();
  return step;
}

void NewDefaults::Take(const NewDefault& entry, const json& notice) {
  ChosenByUser(entry.setting);
  if (notice.is_object()) notices_.push_back(notice);
}

json NewDefaults::ChosenByUser(const std::string& setting) {
  for (const NewDefault& entry : kNewDefaults) {
    if (setting == entry.setting) taken_[setting] = entry.now;
  }
  for (auto it = notices_.begin(); it != notices_.end(); ++it) {
    if ((*it)["setting"] != setting) continue;
    json gone = std::move(*it);
    notices_.erase(it);
    return gone;
  }
  return nullptr;
}

json NewDefaults::Confirm(const std::string& setting, const std::string& reason) {
  for (const json& notice : notices_) {
    if (notice["setting"] == setting && notice["reason"] == reason) return ChosenByUser(setting);
  }
  return nullptr;
}

std::string NewDefaults::Text() const {
  return json{{"taken", taken_}, {"notices", notices_}}.dump(2) + "\n";
}

}  // namespace mowbite_logic
