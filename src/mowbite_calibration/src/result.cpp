#include "mowbite_calibration/result.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <utility>
#include <vector>

namespace mowbite_calibration {

namespace {

bool Number(const json& value) {
  return value.is_number() && std::isfinite(value.get<double>());
}

// The planner may answer with any types: a field of another type counts as missing.
bool True(const json& object, const char* key) {
  const auto it = object.find(key);
  return it != object.end() && it->is_boolean() && it->get<bool>();
}

std::string Text(const json& object, const char* key) {
  const auto it = object.find(key);
  return it != object.end() && it->is_string() ? it->get<std::string>() : "";
}

std::string Joined(const std::vector<std::string>& parts) {
  std::string text;
  for (const auto& part : parts) text += (text.empty() ? "" : ", ") + part;
  return text;
}

bool AnyOk(const json& evaluation) {
  const auto values = evaluation.find("values");
  if (values == evaluation.end() || !values->is_array()) return false;
  return std::any_of(values->begin(), values->end(),
                     [](const json& value) { return value.is_object() && True(value, "ok"); });
}

}  // namespace

// The values of the evaluation by name, sorted, each with its key of robot.geometry.
constexpr std::array<std::pair<const char*, const char*>, 6> kValueKeys = {{{"antenna_offset_x", "antenna_x"},
                                                                           {"antenna_offset_y", "antenna_y"},
                                                                           {"imu_pitch", "imu_pitch"},
                                                                           {"imu_roll", "imu_roll"},
                                                                           {"ticks_per_m", "ticks_per_m"},
                                                                           {"wheel_distance_m", "track"}}};

std::string GeometryKey(const std::string& name) {
  for (const auto& [value, key] : kValueKeys) {
    if (name == value) return key;
  }
  return "";
}

json FixedNames(const std::vector<std::string>& keys) {
  json names = json::array();
  for (const auto& [value, key] : kValueKeys) {
    if (std::find(keys.begin(), keys.end(), key) != keys.end()) names.push_back(value);
  }
  return names;
}

json EvaluationLimits(const json& params) {
  json out = json::object();
  if (!params.is_object() || !params.contains("limits") || !params["limits"].is_object()) return out;
  const json& limits = params["limits"];
  for (const auto& [name, key] : kValueKeys) {
    if (!limits.contains(key)) continue;
    const json& pair = limits[key];
    if (!pair.is_array() || pair.size() != 2 || !Number(pair[0]) || !Number(pair[1])) continue;
    if (pair[0].get<double>() < pair[1].get<double>()) out[name] = pair;
  }
  return out;
}

json Compose(const Ending& ending, const json& evaluation, double station_limit) {
  json result = json::object();
  result["id"] = ending.id;
  result["time"] = ending.time;
  const bool evaluated = evaluation.is_object() && !evaluation.contains("error");
  std::string status;
  if (ending.reason != "DONE") {
    status = "failed";
  } else if (evaluation.is_null()) {
    status = "not_evaluated";
  } else if (!evaluated) {
    status = "failed";
  } else if (True(evaluation, "ready")) {
    status = "done";
  } else {
    status = AnyOk(evaluation) ? "partial" : "failed";
  }
  result["status"] = status;
  result["reason"] = ending.reason;
  result["message"] = ending.message;
  result["recording"] = ending.recording;
  result["geometry_version"] = ending.geometry_version;
  bool station_again = false;
  if (evaluated) {
    for (const auto& item : evaluation.items()) {
      if (item.key() == "values" || result.contains(item.key())) continue;
      result[item.key()] = item.value();
    }
    json values = json::array();
    if (evaluation.contains("values") && evaluation["values"].is_array()) {
      for (json value : evaluation["values"]) {
        if (!value.is_object()) continue;
        const std::string name = Text(value, "name");
        const std::string key = GeometryKey(name);
        value["key"] = key.empty() ? json() : json(key);
        if ((key == "antenna_x" || key == "antenna_y") && True(value, "ok") && Number(value["value"]) &&
            Number(value["old"]) &&
            std::abs(value["value"].get<double>() - value["old"].get<double>()) > station_limit) {
          station_again = true;
        }
        values.push_back(std::move(value));
      }
    }
    result["values"] = std::move(values);
  } else {
    result["values"] = json::array();
    if (evaluation.is_object() && evaluation.contains("error")) result["error"] = evaluation["error"];
  }
  result["station_again"] = station_again;
  result["summary"] = Summary(result);
  return result;
}

std::string Summary(const json& result) {
  const std::string status = Text(result, "status");
  if (status == "not_evaluated") return "Not evaluated: the recording is kept for later";
  const std::string reason = Text(result, "reason");
  if (status == "failed" && reason != "DONE") return "The drive stopped: " + (reason.empty() ? "unknown" : reason);
  if (status == "failed") return "The evaluation found no usable values";
  // A value the platform cannot measure (skipped) is not asked for.
  size_t ok = 0;
  size_t all = 0;
  std::vector<std::string> open;
  if (result.contains("values") && result["values"].is_array()) {
    for (const auto& value : result["values"]) {
      if (value.is_object() && True(value, "skipped")) continue;
      all++;
      if (value.is_object() && True(value, "ok")) {
        ok++;
      } else if (value.is_object() && !Text(value, "name").empty()) {
        open.push_back(Text(value, "name"));
      }
    }
  }
  std::string summary = std::to_string(ok) + " of " + std::to_string(all) + " values ok";
  if (status != "partial") return summary;
  summary += ", not yet all that are needed";
  // What one more round would likely make ok, then what stays not ok after it.
  std::vector<std::string> more;
  const auto round = result.find("one_more_round");
  if (round != result.end() && round->is_array()) {
    for (const auto& name : *round) {
      if (!name.is_string()) continue;
      more.push_back(name.get<std::string>());
      open.erase(std::remove(open.begin(), open.end(), more.back()), open.end());
    }
  }
  std::vector<std::string> parts;
  if (!more.empty()) parts.push_back("one more round would likely make " + Joined(more) + " ok");
  if (!open.empty()) parts.push_back(Joined(open) + (open.size() == 1 ? " is not ok" : " are not ok"));
  return parts.empty() ? summary : summary + ": " + Joined(parts);
}

bool WriteWhole(const std::string& path, const std::string& text, std::string* why) {
  const auto fail = [why](const std::string& message) {
    if (why) *why = message;
    return false;
  };
  std::error_code error;
  const std::filesystem::path target(path);
  std::filesystem::create_directories(target.parent_path(), error);
  if (error) return fail("cannot create " + target.parent_path().string() + ": " + error.message());
  const std::string temp = path + ".tmp";
  const int fd = ::open(temp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0) return fail("cannot write " + temp);
  size_t done = 0;
  while (done < text.size()) {
    const ssize_t n = ::write(fd, text.data() + done, text.size() - done);
    if (n <= 0) break;
    done += static_cast<size_t>(n);
  }
  const bool synced = done == text.size() && ::fsync(fd) == 0;
  ::close(fd);
  if (!synced || std::rename(temp.c_str(), path.c_str()) != 0) {
    std::remove(temp.c_str());
    return fail("cannot write " + path);
  }
  const int folder = ::open(target.parent_path().c_str(), O_RDONLY | O_DIRECTORY);
  if (folder >= 0) {
    ::fsync(folder);
    ::close(folder);
  }
  return true;
}

}  // namespace mowbite_calibration
