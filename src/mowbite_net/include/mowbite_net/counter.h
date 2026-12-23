#ifndef MOWBITE_NET_COUNTER_H
#define MOWBITE_NET_COUNTER_H

#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include "mowbite_net/notify_config.h"

namespace mowbite_net {

// The count of mowers (count.get, count.set): at most once on a UTC day a report of a random id (128 bits made on the
// mower, from nothing of it), mowbite-os, the platform, the version of the OS, its channel and the version of the app
// the mower serves to the counter of MowBite; nothing else, no retry. On from the start; off deletes the id, on again
// makes a new one at the next report.
constexpr char kCountUrl[] = "https://count.mowbite.com/v1/report";

// count.json in data_dir; day is the UTC date (YYYY-MM-DD) of the last report, id empty for none; off_from the last
// value of MOWBITE_COUNT_OFF that switched it off, 0 for none.
struct CountState {
  bool enabled = true;
  std::string id;
  std::string day;
  int64_t off_from = 0;
};
inline bool operator==(const CountState& a, const CountState& b) {
  return a.enabled == b.enabled && a.id == b.id && a.day == b.day && a.off_from == b.off_from;
}
inline bool operator!=(const CountState& a, const CountState& b) {
  return !(a == b);
}
CountState CountFromJson(const json& value);
json CountToJson(const CountState& state);
// The off the owner chose before the change to MowBite OS: MOWBITE_COUNT_OFF, the unix time of the change, switches the
// count off once; the same value never does so again, after it count.set decides. True when it did.
bool TakeCountOff(const std::string& count_off, CountState* state);

// count.set takes {enabled: bool} only. Off, or on after off, starts without an id and a day.
std::optional<Rejection> ApplyCountSet(const json& params, CountState* state);
// count.get takes nothing.
std::optional<Rejection> CheckCountGet(const json& params);

// The body of the report due on day while on and not yet reported on it: the id from new_id where there is none, day
// set in state before the report goes; none for an empty day. Values that do not fit the counter go as "unknown"; app
// empty for none.
std::optional<std::string> CountReport(CountState* state, const std::string& day,
                                       const std::function<std::string()>& new_id, const std::string& platform,
                                       const std::string& version, const std::string& channel, const std::string& app);

// Where the web server (web/mowbite_web.py) serves the app from, in its order: the own installation the host chose,
// else the one of the OS. The first folder there is the app served.
constexpr const char* kAppRoots[] = {"/opt/mowbite-app/active/app", "/opt/mowbite/current/app"};
// The version in the text of a version.json of the app, "unknown" when it has none.
std::string AppVersion(const std::string& version_json);

// The UTC date of unix_s as YYYY-MM-DD, empty before 2026 (a clock not set yet).
std::string UtcDay(int64_t unix_s);
// 128 random bits as 32 hex digits.
std::string NewCountId();

}  // namespace mowbite_net

#endif  // MOWBITE_NET_COUNTER_H
