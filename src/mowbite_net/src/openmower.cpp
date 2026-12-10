#include "mowbite_net/openmower.h"

#include <set>
#include <sstream>
#include <vector>

namespace mowbite_net {

namespace {

std::vector<std::string> Words(const std::string& text) {
  std::istringstream in(text);
  std::vector<std::string> words;
  for (std::string word; in >> word;) words.push_back(word);
  return words;
}

// A whole number of digits only, else none.
std::optional<int64_t> Number(const std::string& text) {
  if (text.empty() || text.size() > 18 || text.find_first_not_of("0123456789") != std::string::npos) {
    return std::nullopt;
  }
  return std::stoll(text);
}

json NumberOrNull(const std::string& text) {
  const auto number = Number(text);
  return number ? json(*number) : json(nullptr);
}

std::string Field(const json& status, const char* key) {
  const auto found = status.find(key);
  return found != status.end() && found->is_string() ? found->get<std::string>() : std::string();
}

json Status(const char* state) {
  return {{"state", state}, {"reason", nullptr}, {"progress", nullptr}, {"t", nullptr}, {"last_back", nullptr}};
}

// "<part> <step> <percent or -> <since> [<done> <of>]" as {step, percent, since}; null without a step.
json Progress(const std::string& text) {
  const auto words = Words(text);
  if (words.size() < 4) return nullptr;
  return {{"step", words[1]}, {"percent", NumberOrNull(words[2])}, {"since", NumberOrNull(words[3])}};
}

// "back <t> map|old [lost|unsafe]" as {t, map os|os_lost|old|old_unsafe}; null for another form.
json LastBack(const std::vector<std::string>& os) {
  if (os.size() < 3 || os[0] != "back") return nullptr;
  const auto t = Number(os[1]);
  const std::string extra = os.size() > 3 ? os[3] : "";
  std::string map;
  if (os[2] == "map" && extra.empty()) map = "os";
  if (os[2] == "map" && extra == "lost") map = "os_lost";
  if (os[2] == "old" && extra.empty()) map = "old";
  if (os[2] == "old" && extra == "unsafe") map = "old_unsafe";
  if (!t || map.empty()) return nullptr;
  return {{"t", *t}, {"map", map}};
}

}  // namespace

UpdaterView NoUpdater() {
  UpdaterView view;
  view.status = Status("unavailable");
  return view;
}

UpdaterView ReadUpdater(const std::string& body) {
  const json value = json::parse(body, nullptr, false);
  if (value.is_discarded() || !value.is_object() || !value.contains("status") || !value["status"].is_object()) {
    return NoUpdater();
  }
  const json& status = value["status"];
  UpdaterView view;
  view.answered = true;
  const auto os_switch = Words(Field(status, "os_switch"));
  view.offered = !os_switch.empty() && os_switch[0] == "on";
  view.switching = !Words(Field(status, "switch_os")).empty();
  if (!view.offered) {
    view.status = Status("unavailable");
    return view;
  }
  const auto os = Words(Field(status, "os"));
  if (view.switching) {
    view.status = Status("running");
    view.status["progress"] = Progress(Field(status, "progress"));
  } else if (!os.empty() && os[0] == "error") {
    static const std::set<std::string> kReasons = {"not_docked", "busy", "stop", "back", "keep"};
    view.status = Status("failed");
    view.status["reason"] = os.size() > 1 && kReasons.count(os[1]) ? os[1] : "other";
  } else {
    view.status = Status("ready");
  }
  view.status["t"] = NumberOrNull(Field(status, "os_at"));
  view.status["last_back"] = LastBack(os);
  return view;
}

std::optional<BackRefusal> CheckBack(const UpdaterView& updater, const MowerView& mower) {
  if (!updater.answered || !updater.offered) {
    return BackRefusal{"UPDATER", "The updater beside MowBite OS does not answer or offers no way back"};
  }
  if (updater.switching) return BackRefusal{"SWITCHING", "A switch is on its way already"};
  if (mower.hold_until > mower.now) return BackRefusal{"HOLD", "An update holds the mower", mower.hold_until};
  if (mower.alarm == "moved" || mower.alarm == "taken") {
    return BackRefusal{"ALARM", "The alarm stands (" + mower.alarm + "): alarm.clear first"};
  }
  if (mower.state_age < 0 || mower.state_age > kMowerMaxAge) {
    return BackRefusal{"NOT_AT_REST", "The state of the mower is not known"};
  }
  if (mower.state != "IDLE" || !mower.sub_state.empty() || mower.emergency) {
    return BackRefusal{"NOT_AT_REST", "Only at rest: idle, without an emergency"};
  }
  if (mower.hw_age < 0 || mower.hw_age > kMowerMaxAge || !mower.telemetry_ok) {
    return BackRefusal{"BLADE_ON", "The blade is not known to stand"};
  }
  if (mower.blade_may_turn) return BackRefusal{"BLADE_ON", "The blade runs"};
  if (!mower.dock_contact) return BackRefusal{"NOT_DOCKED", "Only on the docking station"};
  return std::nullopt;
}

std::optional<BackRefusal> CheckBackAnswer(long status, const std::string& body) {
  if (status == 0) return BackRefusal{"UPDATER", "The updater does not answer"};
  const auto words = Words(body);
  if (status == 200 && words == std::vector<std::string>{"ok"}) return std::nullopt;
  return BackRefusal{"UPDATER", "The updater did not take the switch"};
}

}  // namespace mowbite_net
