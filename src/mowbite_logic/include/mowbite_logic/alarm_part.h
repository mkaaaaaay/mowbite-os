#ifndef MOWBITE_LOGIC_ALARM_PART_H
#define MOWBITE_LOGIC_ALARM_PART_H

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_logic/alarm_settings.h"
#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

enum class AlarmState { kNone, kMoved, kTaken };
// What it watches now: nothing, the mower on its station, the mower standing in the garden.
enum class AlarmWatch { kNone, kDock, kGarden };

const char* AlarmStateName(AlarmState state);
const char* AlarmWatchName(AlarmWatch watch);

// The alarm of a mower that was moved or carried off while it stood (alarm.get, alarm.clear, alarm.pause, event
// ALARM), as alarm.settings has it. Recording, manual mowing, setup, calibration and what the mower drives itself never
// set it.
// At the station, watched in IDLE with nothing on its way. moved: after kDockedS on the contacts without the lift bit,
// the lift bit, or kContactAwayS without the contact and a good position kLeftDockM from where it stood docked (the
// contact alone also goes with the power of the station), both only with telemetry. taken: once moved, a position within
// kTakenAccuracy more than kTakenFromDock from the station or more than distance outside of every drivable area, which
// gets twice the accuracy on top and how far the station itself is outside; without a station only the areas count,
// without areas only the station. Without dock_lift moved is only noted, not raised.
// Off the RTK corrections, in a car or out of the WLAN, the localization loses the mower: then a position without RTK
// fixed, kTakenFromDock and twice its accuracy away for kCarriedOutS, is taken too, in the garden once it was moved.
// In the garden, watched in IDLE and PAUSED off the contacts, within kParkedOutside of the drivable areas: after
// garden_minutes at rest, or at once where its own drive ended. taken at once, without moved, once someone moved it
// (the lift bit, or in IDLE the wheels turning kRollRpm for kRollS) and it is for kCarriedOutS more than distance
// and twice the accuracy outside of the areas. Lifted, turned over or carried about within the garden it stays quiet,
// and so it does when only the position jumps. kPutDownS at rest inside again forgets that it was moved.
// none, moved, taken; it stays until alarm.clear or alarm.pause and over a restart (alarm.json of the node).
// Siren and lights signal from taken, or already from moved, for their seconds; taken begins them anew, and so does a
// restart off the contacts while it is taken: power held at the mower cuts everything off. Photos are taken as long as
// it stands, after kPhotosFastS at most one round each kPhotosSlowS.
class AlarmPart {
 public:
  static constexpr double kDockedS = 60;
  static constexpr double kContactAwayS = 5;
  static constexpr double kLeftDockM = 1;
  static constexpr double kTakenFromDock = 30;
  static constexpr double kTakenAccuracy = 5;
  // Of a position without RTK fixed: s it counts and m it must be good to.
  static constexpr double kRoughAgeS = 5;
  static constexpr double kRoughAccuracy = 20;
  static constexpr double kParkedOutside = 0.5;
  static constexpr double kCarriedOutS = 10;
  static constexpr double kPutDownS = 60;
  static constexpr int kRollRpm = 5;
  static constexpr double kRollS = 2;
  // s of alarm.pause at most; pause_minutes without a wish.
  static constexpr int kPauseMaxS = 12 * 3600;
  static constexpr double kPhotosFastS = 600;
  static constexpr int kPhotosSlowS = 60;
  // The reports are as often as the user wants for so long, then at most every kReportSlowS.
  static constexpr double kReportFastS = 3600;
  static constexpr int kReportSlowS = 1800;
  static constexpr char kFile[] = "alarm.json";

  // Every tick of the core.
  void Watch(CoreAccess core, double now_s);
  // alarm.raise of client: taken whatever the settings and the watch, with the signals the user wants. False when it
  // was taken already, then only the signals begin anew.
  bool RaiseByUser(CoreAccess core, bool siren, bool light, bool photos, double now_s, const std::string& client);
  // alarm.clear of client (empty: none): true when there was an alarm; event ALARM with the reason CLEARED.
  bool Clear(CoreAccess core, const std::string& client);
  // alarm.pause of client: ends an alarm like Clear and watches nothing for so many s, 0: watches again at once.
  void Pause(CoreAccess core, double seconds, double now_s, const std::string& client);
  // The settings as the node read them at the start.
  void RestoreSettings(const AlarmSettings& settings) { settings_ = settings; }
  // Event ALARM_SETTINGS of the code at the buttons: code_set, code_removed, or code_locked for seconds.
  void TellCode(CoreAccess core, const std::string& what, double seconds, const std::string& client);
  // alarm.settings.set of client, told by ALARM_SETTINGS; switched off it ends an alarm like Clear.
  void SetSettings(CoreAccess core, const AlarmSettings& settings, const std::string& client);
  // Whether it is within the hours of the settings.
  void SetWithinHours(bool within) { within_hours_ = within; }
  // Whether the speaker of the mower is to sound the siren now, and its lights are to flash.
  bool siren() const { return siren_until_.has_value(); }
  bool light() const { return light_until_.has_value(); }
  // s between two rounds of photos, 0 while none are taken.
  int photos_every() const;
  // {seconds, position, photos} of the reports that go out now, null without any.
  json Report() const;
  // Whether the modem is to be on for the alarm.
  bool mobile() const { return state_ != AlarmState::kNone && settings_.mobile; }
  // alarm.json as the node read it: {state, since}, Why and paused_until; anything else leaves none.
  void Restore(const json& saved);
  AlarmWatch watch() const {
    return docked_ ? AlarmWatch::kDock : parked_ ? AlarmWatch::kGarden : AlarmWatch::kNone;
  }
  // unix s, null while it is not paused or without a safe clock when it began.
  json PausedUntil() const;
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
  void Moved(CoreAccess core, const Reason& why, double now_s);
  void Raise(CoreAccess core, AlarmState state, const Reason& why, double now_s);
  void Begin(CoreAccess core, AlarmState state, double now_s);
  // Siren and lights from now on for their seconds, and photos until the alarm ends.
  void Signal(bool siren, bool light, bool photos, double now_s);
  void EndSignals();
  bool Paused(CoreFacts core, double now_s);
  void WatchDock(CoreAccess core, double now_s);
  void WatchGarden(CoreAccess core, double now_s, bool idle);
  // The watch starts anew: a minute on the contacts again before moved.
  void ResetWatch();
  void ResetDock();
  void ResetGarden();
  // A change of the alarm: version, event ALARM with why (and client) and the log line.
  void Tell(CoreAccess core, json details, const std::string& client);
  void Announce(CoreAccess core, const Reason& why, const std::string& client);
  bool Taken(CoreFacts core, Reason* why) const;
  // By the position without RTK fixed while the localization has no good one: from the station, else from the areas.
  bool TakenRoughly(CoreFacts core, bool from_dock, double now_s, Reason* why);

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
  // In the garden: whether its own drive ended there, since when it rests, whether it is watched and was moved by
  // someone, and since when it is outside, rolls or stands inside again.
  bool drove_ = false;
  std::optional<double> rests_since_;
  bool parked_ = false;
  bool handled_ = false;
  std::optional<double> out_since_;
  // Since when the position without RTK fixed is far off.
  std::optional<double> rough_since_;
  std::optional<double> rolls_since_;
  std::optional<double> inside_since_;
  AlarmSettings settings_;
  bool within_hours_ = true;
  // Moved on the station without dock_lift.
  bool moved_unsaid_ = false;
  std::optional<double> siren_until_;
  std::optional<double> light_until_;
  bool photos_ = false;
  // The end of the time with a round each photos_seconds.
  std::optional<double> photos_fast_until_;
  // The end of the time with a report each report_minutes, from the last change of the alarm on.
  std::optional<double> report_fast_until_;
  // Taken from before a restart: the signals begin anew once the driver tells where the mower is.
  bool resumes_ = false;
  // The end of the pause: monotonic s, and unix s where the clock was safe or alarm.json had it.
  std::optional<double> paused_until_;
  std::optional<int64_t> paused_wall_;
  // The reason of the last change to moved or taken, as Why answers it.
  json why_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_ALARM_PART_H
