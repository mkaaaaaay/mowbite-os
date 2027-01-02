// The dimensions of the mower: what changed in them, and that the saved ones cannot be read.
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/logic_core.h"

namespace mowbite_logic {

void LogicCore::GeometryChanged(const std::vector<std::string>& changed, const std::vector<std::string>& below_default,
                                int version) {
  const auto list = [](const std::vector<std::string>& names) {
    std::string text;
    for (const auto& name : names) text += (text.empty() ? "" : ", ") + name;
    return text;
  };
  json details = json::object();
  details["changed"] = changed;
  details["below_default"] = below_default;
  details["version"] = version;
  std::string message = "The dimensions of the mower changed: " + list(changed);
  if (below_default.empty()) {
    details["severity"] = "info";
  } else {
    details["reason"] = "BELOW_DEFAULT";
    details["severity"] = "warning";
    message += ". " + list(below_default) + " below the platform's value: check the measurement";
  }
  if (!shape_outside_.empty()) {
    std::vector<std::string> parts;
    for (const auto& part : shape_outside_) parts.push_back(part.value("part", ""));
    details["outside_shape"] = shape_outside_;
    if (below_default.empty()) details["reason"] = "SHAPE_OUTSIDE";
    details["severity"] = "warning";
    message += ". The body leaves out " + list(parts) + " of the shape of the mower: check the outline";
  }
  details["message"] = message;
  AddEvent("GEOMETRY_CHANGED", std::move(details));
}

void LogicCore::SetShapeOutside(const std::string& parts) {
  const json parsed = json::parse(parts, nullptr, false);
  shape_outside_ = parsed.is_array() ? parsed : json::array();
}

void LogicCore::SetGeometryLost(const std::string& why) {
  const bool lost = !why.empty();
  if (std::exchange(geometry_lost_, lost) != lost) SetDue<ActionsChanged>(true);
  if (!lost) return;
  AddEvent("GEOMETRY_CHANGED",
           {{"changed", json::array()},
            {"below_default", json::array()},
            {"version", 0},
            {"reason", "GEOMETRY_LOST"},
            {"severity", "error"},
            {"message", "The saved dimensions of the mower cannot be read, the platform's hold: " + why}});
}

}  // namespace mowbite_logic
