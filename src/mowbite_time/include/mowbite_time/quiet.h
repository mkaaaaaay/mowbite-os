#ifndef MOWBITE_TIME_QUIET_H
#define MOWBITE_TIME_QUIET_H

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "mowbite_time/tz.h"

namespace mowbite_time {

using QuietJson = nlohmann::ordered_json;

// A quiet time of the lights or the sounds: never, from..to in the time zone of the schedule, or while the sun is
// below kSunsetElevation; only while the mower stands, or always.
enum class QuietMode { kNever, kTime, kDark };

struct QuietTime {
  QuietMode mode = QuietMode::kNever;
  int from = 22 * 60;  // minutes of the local day
  int to = 7 * 60;
  bool always = false;  // scope always; else standing
  bool operator==(const QuietTime& other) const {
    return mode == other.mode && from == other.from && to == other.to && always == other.always;
  }
};

// Why a quiet time is refused: the field within it and the reason (missing, value, time, same).
struct QuietProblem {
  std::string field;
  std::string reason;
};

// mode, from, to and scope of q; a field left out keeps its default, from and to count only with mode time and must
// differ there.
std::optional<QuietTime> QuietTimeFromJson(const QuietJson& q, QuietProblem* problem);
// The word of field among choices; fallback when it is left out (none: it is needed).
std::optional<std::string> QuietChoice(const QuietJson& q, const char* field, const std::vector<std::string>& choices,
                                       const char* fallback, QuietProblem* problem);
// A whole percent of 1 to 100 of field; fallback when it is left out.
std::optional<int> QuietPercent(const QuietJson& q, const char* field, int fallback, QuietProblem* problem);
// mode, from, to, scope into out.
void QuietTimeToJson(const QuietTime& quiet, QuietJson* out);
// The data of a refusal with -32602: field as quiet.<field>, or quiet for the whole, and reason.
QuietJson QuietProblemData(const QuietProblem& problem);

// What the quiet time needs to know: the time zone of the schedule, whether the clock is safe, the place for the sun.
struct QuietFacts {
  TimeZone tz = TimeZone::Utc();
  bool clock_ok = false;
  std::optional<double> latitude;
  std::optional<double> longitude;
};

struct QuietState {
  bool now = false;
  // Unix s of the next start or end; none for mode never, without its facts or with no change ahead.
  std::optional<int64_t> next;
  // no_datum or clock_unsafe when the quiet time cannot start now; empty otherwise.
  std::string off_reason;
};

QuietState QuietAt(const QuietTime& quiet, const QuietFacts& facts, int64_t unix_s);

// Whether a state of robot_state is a mower that stands: IDLE without a sub state, or PAUSED.
bool Standing(const std::string& state, const std::string& sub_state);

// A quiet time with the facts and the wall clock it was last looked at with.
class QuietClock {
 public:
  void Update(const QuietTime& quiet, const QuietFacts& facts, int64_t wall);
  // After a change of the quiet time, with the facts it has.
  void Update(const QuietTime& quiet) { Update(quiet, facts_, wall_); }
  // Whether it holds for a mower in this state.
  bool Holds(const QuietTime& quiet, const std::string& state, const std::string& sub_state) const {
    return state_.now && (quiet.always || Standing(state, sub_state));
  }
  // quiet_now, quiet_off_reason (only with one) and quiet_next (null for none) into out.
  void StatusToJson(QuietJson* out) const;
  const QuietState& state() const { return state_; }

 private:
  QuietFacts facts_;
  int64_t wall_ = 0;
  QuietState state_;
};

}  // namespace mowbite_time

#endif  // MOWBITE_TIME_QUIET_H
