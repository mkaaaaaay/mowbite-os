#ifndef MOWBITE_LOGIC_ALARM_PART_H
#define MOWBITE_LOGIC_ALARM_PART_H

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

enum class AlarmState { kNone, kMoved, kTaken };

const char* AlarmStateName(AlarmState state);

// The alarm of a mower that was moved or carried off while it stood (alarm.get, alarm.clear, event ALARM). Watched
// only in IDLE with nothing on its way, so a job, a drive, recording, manual mowing, setup and calibration never set
// it. moved: after kDockedS on the contacts without the lift bit, the lift bit, or kContactAwayS without the contact
// and a good position kLeftDockM from where it stood docked (the contact alone also goes with the power of the
// station), both only with telemetry. taken: once moved, a position within kTakenAccuracy more than kTakenFromDock from the
// station or more than kTakenOutside outside of every drivable area; without a station only the areas count, without
// areas only the station. none, moved, taken; it stays until alarm.clear and over a restart (alarm.json of the node).
class AlarmPart {
 public:
  static constexpr double kDockedS = 60;
  static constexpr double kContactAwayS = 5;
  static constexpr double kLeftDockM = 1;
  static constexpr double kTakenFromDock = 30;
  static constexpr double kTakenOutside = 2;
  static constexpr double kTakenAccuracy = 5;
  static constexpr char kFile[] = "alarm.json";

  // Every tick of the core.
  void Watch(CoreAccess core, double now_s);
  // alarm.clear of client (empty: none): true when there was an alarm; event ALARM with the reason CLEARED.
  bool Clear(CoreAccess core, const std::string& client);
  // alarm.json as the node read it: {state, since} and Why; anything else leaves none.
  void Restore(const json& saved);
  AlarmState state() const {
    return state_;
  }
  // {state, since}: since in unix s when it began, null without a safe clock then or without an alarm.
  json ToJson() const;
  // {reason, distance, limit} of the last change to moved or taken (distance and limit where the reason has them),
  // nulls without an alarm.
  json Why() const;
  // Counts each change, for the node to write alarm.json.
  uint64_t version() const {
    return version_;
  }

 private:
  void Raise(CoreAccess core, AlarmState state, const Reason& why, double now_s);
  // The watch starts anew: a minute on the contacts again before moved.
  void ResetWatch();
  // A change of the alarm: version, event ALARM with why (and client) and the log line.
  void Announce(CoreAccess core, const Reason& why, const std::string& client);
  bool Taken(CoreFacts core, Reason* why) const;

  AlarmState state_ = AlarmState::kNone;
  std::optional<int64_t> since_;
  uint64_t version_ = 0;
  // Monotonic s since the contacts held without the lift bit, and since they went away.
  std::optional<double> docked_since_;
  std::optional<double> away_since_;
  // kDockedS on the contacts, until the watch stops or the alarm rose.
  bool docked_ = false;
  // Where base_link stood on the contacts by a good position, none without one.
  std::optional<Point2> docked_at_;
  // The reason of the last change to moved or taken, as Why answers it.
  json why_;
};

// m that (x, y) lies outside of the nearest of the rings, 0 inside one; none without rings.
std::optional<double> OutsideBy(const std::vector<Ring>& rings, double x, double y);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_ALARM_PART_H
