#ifndef MOWBITE_LOGIC_REASONS_H
#define MOWBITE_LOGIC_REASONS_H

#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mowbite_logic {

using json = nlohmann::ordered_json;

// A way to get free for a turn the follower refused (FollowPath escape): m along it (above 0 ahead, below 0 back) and
// its curve (1/m, left above 0, 0 straight).
struct EscapeWay {
  double metres = 0;
  double curve = 0;
};

// Why something was refused, paused or ended (masterplan 3.1a): a fixed name in capitals, numbers as own fields with
// limit in the unit of the value, and an English message for the log and for apps that do not know the name.
struct Reason {
  std::string code;
  std::string message;
  json fields = json::object();
  // OUTSIDE of the follower: the ways out it found, shortest first; not part of what is told.
  std::vector<EscapeWay> ways;

  Reason() = default;
  Reason(std::string code_in, std::string message_in) : code(std::move(code_in)), message(std::move(message_in)) {}
  bool empty() const {
    return code.empty();
  }
  Reason& WithMessage(std::string text) {
    message = std::move(text);
    return *this;
  }
  template <typename T>
  Reason& With(const std::string& key, T value) {
    fields[key] = std::move(value);
    return *this;
  }
};

// Numbers for the message of a reason: metres with two decimals, radians as whole degrees.
std::string Metres(double value);
std::string Degrees(double radians);

// How bad it is and whether it goes on by itself (auto) or waits for the user (user); App and HA read both.
struct Rating {
  const char* severity;
  const char* resume;
};

// severity and resume per event and reason from the catalog (mowbite_api); details where the rating depends on a
// field (action of RECORDING_REFUSED, hold of UNEXPECTED_RESTART).
Rating RateReason(const std::string& event, const std::string& code, const json& details = json::object());

// Puts reason, its fields, message, severity and resume into the details of an event of this type.
void PutReason(json* details, const std::string& event, const Reason& reason);

// map/status of mowbite_map: whether the map fits the datum of the GNSS.
enum class MapDatum { kUnknown, kEmpty, kMatch, kMismatch, kUnbound };

// A release refused by the driver or by S2 (SetEmergency): angle and limit in degrees for STILL_TILTED, seconds for
// TILT_UNKNOWN when the driver knows them.
Reason ResetRefusal(const std::string& code, const std::string& message, double value, double limit);

// Why the map cannot be used in this datum state; message is the text of mowbite_map.
Reason MapReason(MapDatum datum, const std::string& message);
// Why nothing drives by itself while these parts of the map wait for map.frame.confirm.
Reason FrameReason(const std::vector<std::string>& open, const std::string& message);

// How a path of the follower ended; code is the name of its result (DONE, CANCELED, EMERGENCY, ...). A path the logic
// stopped tells the cause, the follower's message in brackets, also when the follower stopped for the same emergency
// before the cancel reached it.
Reason FollowerEndReason(const std::string& code, const std::string& message, const std::optional<Reason>& cancel);
// An OUTSIDE of the follower: the ways where it found room for the turn it refused, m along each and its curve
// (FollowPath escape, escape_curve); none when the lists do not go together.
void AddWaysOut(Reason* why, const std::vector<float>& escape, const std::vector<float>& escape_curve);
// A start the planner refused (cause START_OUTSIDE) where the follower found the body out of its room: its ways to
// get free there (WaysOut escape, escape_curve); none for any other reason or lists that do not go together.
void AddStartWays(Reason* why, const std::vector<float>& escape, const std::vector<float>& escape_curve);
// Getting free for such a start: OUTSIDE in the planner's words with those ways, as for a turn the follower refused.
Reason StartOutside(const Reason& refused);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_REASONS_H
