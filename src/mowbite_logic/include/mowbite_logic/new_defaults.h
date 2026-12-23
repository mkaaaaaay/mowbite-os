// Settings whose default changed while mowers were in use: each new default counts once per mower.
#ifndef MOWBITE_LOGIC_NEW_DEFAULTS_H
#define MOWBITE_LOGIC_NEW_DEFAULTS_H

#include <array>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>

namespace mowbite_logic {

using json = nlohmann::ordered_json;

// A setting of params.set, its default before and now, and the reason of SETTING_CHANGED that tells the user.
struct NewDefault {
  const char* setting;
  double before;
  double now;
  const char* reason;
};
// Avoid instead of off.
constexpr NewDefault kObstacleModeDefault{"obstacle_mode", 0, 3, "OBSTACLE_MODE_AVOID"};
// New: the mower goes on by itself where it waited for the user before.
constexpr NewDefault kAutoContinueDefault{"auto_continue", 0, 1, "AUTO_CONTINUE_ON"};
constexpr std::array<NewDefault, 2> kNewDefaults{kObstacleModeDefault, kAutoContinueDefault};

// A saved value that is the old default becomes the new one once, any other stays; what the user saves after that
// holds. The user is told by a notice that stays until confirmed (setting_notices of system.info). Both are kept beside
// the settings: an older version writes those without what it does not know.
class NewDefaults {
 public:
  static constexpr const char* kFile = "params/new_defaults.json";
  static constexpr size_t kMaxBytes = 16384;

  struct Step {
    // What was saved, null without.
    json before;
    // The new default is to be saved in its place.
    bool save = false;
    // The mower does something else from now on.
    bool changed = false;
  };

  NewDefaults() = default;
  // The texts of mower_logic.json and of kFile as the start found them, none without the file. A kFile that cannot be
  // read counts as every new default taken: what is saved stays.
  NewDefaults(const std::optional<std::string>& settings, const std::optional<std::string>& kept);

  // What is to be done for a new default; none once it was taken.
  std::optional<Step> Due(const NewDefault& entry) const;
  // Taken, with a notice for the user {setting, value, before, reason, t} or null without one.
  void Take(const NewDefault& entry, const json& notice);
  // The user chose a value: what is saved holds from now on. The notice about the setting goes: what it said, null
  // without one.
  json ChosenByUser(const std::string& setting);
  // The user knows of the notice: it goes, the setting stays; null without that notice.
  json Confirm(const std::string& setting, const std::string& reason);

  const json& notices() const {
    return notices_;
  }
  std::string Text() const;

 private:
  json settings_ = json::object();
  json taken_ = json::object();
  json notices_ = json::array();
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_NEW_DEFAULTS_H
