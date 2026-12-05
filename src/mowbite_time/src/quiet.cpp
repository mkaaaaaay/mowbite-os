#include "mowbite_time/quiet.h"

#include <algorithm>
#include <cmath>

#include "mowbite_time/sun.h"

namespace mowbite_time {

namespace {

const std::vector<std::string> kModes = {"never", "time", "dark"};

struct Change {
  int64_t at = 0;
  bool starts = false;
};

// The quiet state at unix_s from its changes around it.
QuietState FromChanges(std::vector<Change> changes, int64_t unix_s) {
  std::sort(changes.begin(), changes.end(), [](const Change& a, const Change& b) { return a.at < b.at; });
  QuietState state;
  for (const Change& change : changes) {
    if (change.at <= unix_s) {
      state.now = change.starts;
    } else {
      state.next = change.at;
      break;
    }
  }
  return state;
}

}  // namespace

std::optional<std::string> QuietChoice(const QuietJson& q, const char* field, const std::vector<std::string>& choices,
                                       const char* fallback, QuietProblem* problem) {
  const auto it = q.find(field);
  if (it == q.end()) {
    if (!fallback) *problem = {field, "missing"};
    return fallback ? std::optional<std::string>(fallback) : std::nullopt;
  }
  if (!it->is_string() || std::find(choices.begin(), choices.end(), it->get<std::string>()) == choices.end()) {
    *problem = {field, "value"};
    return std::nullopt;
  }
  return it->get<std::string>();
}

std::optional<int> QuietPercent(const QuietJson& q, const char* field, int fallback, QuietProblem* problem) {
  const QuietJson value = q.value(field, QuietJson(fallback));
  if (!value.is_number_integer() || value.get<int64_t>() < 1 || value.get<int64_t>() > 100) {
    *problem = {field, "value"};
    return std::nullopt;
  }
  return value.get<int>();
}

std::optional<QuietTime> QuietTimeFromJson(const QuietJson& q, QuietProblem* problem) {
  if (!q.is_object()) {
    *problem = {"", "value"};
    return std::nullopt;
  }
  QuietTime quiet;
  const auto mode = QuietChoice(q, "mode", kModes, nullptr, problem);
  if (!mode) return std::nullopt;
  quiet.mode = static_cast<QuietMode>(std::find(kModes.begin(), kModes.end(), *mode) - kModes.begin());
  // Outside mode time a from or to that is no time keeps the default.
  for (const auto& [field, minutes] : {std::pair{"from", &quiet.from}, std::pair{"to", &quiet.to}}) {
    const auto it = q.find(field);
    const auto parsed = it != q.end() && it->is_string() ? ParseClockTime(it->get<std::string>()) : std::nullopt;
    if (parsed) {
      *minutes = *parsed;
    } else if (quiet.mode == QuietMode::kTime) {
      *problem = {field, it == q.end() ? "missing" : "time"};
      return std::nullopt;
    }
  }
  if (quiet.mode == QuietMode::kTime && quiet.from == quiet.to) {
    *problem = {"to", "same"};
    return std::nullopt;
  }
  const auto scope = QuietChoice(q, "scope", {"standing", "always"}, "standing", problem);
  if (!scope) return std::nullopt;
  quiet.always = *scope == "always";
  return quiet;
}

void QuietTimeToJson(const QuietTime& quiet, QuietJson* out) {
  (*out)["mode"] = kModes[static_cast<size_t>(quiet.mode)];
  (*out)["from"] = FormatClockTime(quiet.from);
  (*out)["to"] = FormatClockTime(quiet.to);
  (*out)["scope"] = quiet.always ? "always" : "standing";
}

QuietJson QuietProblemData(const QuietProblem& problem) {
  return {{"field", problem.field.empty() ? "quiet" : "quiet." + problem.field}, {"reason", problem.reason}};
}

QuietState QuietAt(const QuietTime& quiet, const QuietFacts& facts, int64_t unix_s) {
  QuietState state;
  if (quiet.mode == QuietMode::kNever) return state;
  if (!facts.clock_ok) {
    state.off_reason = "clock_unsafe";
    return state;
  }
  if (quiet.mode == QuietMode::kDark && (!facts.latitude || !facts.longitude)) {
    state.off_reason = "no_datum";
    return state;
  }
  const Date today = facts.tz.ToLocal(unix_s).date;
  std::vector<Change> changes;
  for (int64_t day = -1; day <= 2; ++day) {
    const Date date = AddDays(today, day);
    if (quiet.mode == QuietMode::kTime) {
      changes.push_back({facts.tz.ToUnix(date, quiet.from), true});
      changes.push_back({facts.tz.ToUnix(date, quiet.to), false});
      continue;
    }
    // The sun times of the local day as schedule.get has them.
    const SunDay sun = SunOfLocalDay(facts.tz, date, *facts.latitude, *facts.longitude);
    if (sun.set) changes.push_back({std::llround(*sun.set), true});
    if (sun.rise) changes.push_back({std::llround(*sun.rise), false});
  }
  state = FromChanges(std::move(changes), unix_s);
  // The sun itself decides now, also on a day without sunrise or sunset.
  if (quiet.mode == QuietMode::kDark) {
    state.now = SunElevation(*facts.latitude, *facts.longitude, static_cast<double>(unix_s)) < kSunsetElevation;
  }
  return state;
}

bool Standing(const std::string& state, const std::string& sub_state) {
  return (state == "IDLE" && sub_state.empty()) || state == "PAUSED";
}

void QuietClock::Update(const QuietTime& quiet, const QuietFacts& facts, int64_t wall) {
  facts_ = facts;
  wall_ = wall;
  state_ = QuietAt(quiet, facts_, wall_);
}

void QuietClock::StatusToJson(QuietJson* out) const {
  (*out)["quiet_now"] = state_.now;
  if (!state_.off_reason.empty()) (*out)["quiet_off_reason"] = state_.off_reason;
  (*out)["quiet_next"] = state_.next ? QuietJson(*state_.next) : QuietJson();
}

}  // namespace mowbite_time
