#include "mowbite_net/counter.h"

#include <cstdio>
#include <ctime>
#include <random>
#include <regex>

namespace mowbite_net {

namespace {

constexpr char kUnknown[] = "unknown";

// The field as the counter takes it, else unknown.
std::string Field(const std::string& value, const std::regex& pattern) {
  return std::regex_match(value, pattern) ? value : kUnknown;
}

}  // namespace

CountState CountFromJson(const json& value) {
  CountState state;
  if (!value.is_object()) return state;
  const auto enabled = value.find("enabled");
  if (enabled != value.end() && enabled->is_boolean()) state.enabled = enabled->get<bool>();
  const auto id = value.find("id");
  static const std::regex kId("[0-9a-f]{32}");
  if (id != value.end() && id->is_string() && std::regex_match(id->get<std::string>(), kId)) {
    state.id = id->get<std::string>();
  }
  const auto day = value.find("day");
  if (day != value.end() && day->is_string()) state.day = day->get<std::string>();
  const auto off_from = value.find("off_from");
  if (off_from != value.end() && off_from->is_number_integer()) state.off_from = off_from->get<int64_t>();
  return state;
}

json CountToJson(const CountState& state) {
  json value = {{"schema", 1},
                {"enabled", state.enabled},
                {"id", state.id.empty() ? json() : json(state.id)},
                {"day", state.day.empty() ? json() : json(state.day)}};
  if (state.off_from != 0) value["off_from"] = state.off_from;
  return value;
}

bool TakeCountOff(const std::string& count_off, CountState* state) {
  static const std::regex kUnixTime("[1-9][0-9]{0,11}");
  if (!std::regex_match(count_off, kUnixTime)) return false;
  const int64_t from = std::stoll(count_off);
  if (from == state->off_from) return false;
  *state = CountState{false, "", "", from};
  return true;
}

std::optional<Rejection> ApplyCountSet(const json& params, CountState* state) {
  if (auto bad = CheckKeys(params, {"enabled"}, false)) return bad;
  if (!params.contains("enabled")) return Bad("enabled", "missing", "true or false");
  if (!params["enabled"].is_boolean()) return Bad("enabled", "type", "true or false");
  const bool enabled = params["enabled"].get<bool>();
  if (!enabled || !state->enabled) *state = CountState{enabled, "", "", state->off_from};
  return std::nullopt;
}

std::optional<Rejection> CheckCountGet(const json& params) {
  if (params.is_null() || (params.is_object() && params.empty())) return std::nullopt;
  return Bad("params", "unknown", "count.get takes nothing");
}

std::optional<std::string> CountReport(CountState* state, const std::string& day,
                                       const std::function<std::string()>& new_id, const std::string& platform,
                                       const std::string& version, const std::string& channel, const std::string& app) {
  if (!state->enabled || day.empty() || state->day == day) return std::nullopt;
  if (state->id.empty()) state->id = new_id();
  state->day = day;
  static const std::regex kPlatform("[a-z0-9_-]{1,32}");
  static const std::regex kVersion("[0-9A-Za-z.+-]{1,40}");
  static const std::regex kChannel("[a-z]{1,16}");
  const json body = {{"id", state->id},
                     {"system", "mowbite-os"},
                     {"platform", Field(platform, kPlatform)},
                     {"version", Field(version, kVersion)},
                     {"channel", Field(channel, kChannel)},
                     {"app", app.empty() ? app : Field(app, kVersion)}};
  return body.dump();
}

std::string AppVersion(const std::string& version_json) {
  const json value = json::parse(version_json, nullptr, false);
  if (value.is_object() && value.contains("version") && value["version"].is_string()) {
    return value["version"].get<std::string>();
  }
  return kUnknown;
}

std::string UtcDay(int64_t unix_s) {
  // 2026-01-01 UTC: an earlier clock is not set yet.
  constexpr int64_t kClockSet = 1767225600;
  if (unix_s < kClockSet) return "";
  const std::time_t t = static_cast<std::time_t>(unix_s);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char text[16];
  std::strftime(text, sizeof(text), "%Y-%m-%d", &tm);
  return text;
}

std::string NewCountId() {
  std::random_device random;
  char id[33];
  std::snprintf(id, sizeof(id), "%08x%08x%08x%08x", random(), random(), random(), random());
  return id;
}

}  // namespace mowbite_net
