#ifndef MOWBITE_LOGIC_CONTINUE_PART_H
#define MOWBITE_LOGIC_CONTINUE_PART_H

#include <optional>
#include <string>
#include <vector>

#include "mowbite_logic/core_access.h"
#include "mowbite_logic/home_watch.h"

namespace mowbite_logic {

// The run_id of a run that goes on with a job started by hand.
constexpr const char* kContinueRun = "continue";
// s: no start this near the end of the run, none later than kContinueLongest after going home.
constexpr double kContinueRest = 600.0;
constexpr double kContinueLongest = 12 * 3600.0;
// s between two tries; after a start refused at the end of its announcement.
constexpr double kContinueRetry = 60.0;
constexpr double kContinueRefused = 600.0;
// s in IDLE off the contacts until the mower counts as taken off the station.
constexpr double kContinueOff = 20.0;
// The battery is full: ChargeConfig::expected_below reached and the charge current gone for its lost_time, or at least
// kContinueFull % for kContinueHigh s; no longer kContinueDrop % below expected_below.
constexpr double kContinueFull = 95.0;
constexpr double kContinueHigh = 600.0;
constexpr double kContinueDrop = 5.0;
// °C the battery cools below battery_hot_temperature first.
constexpr double kContinueCool = 5.0;
// Mowed less than this (s) kContinueShort times in a row: the mower waits for the user or the schedule.
constexpr double kContinueShortRun = 300.0;
constexpr int kContinueShort = 2;

// G99, auto_continue: after going home for the battery, rain or heat the mower waits on the station and goes on with
// the open job by itself, announced like a start of the schedule and under its checks. Kept in memory only, so never
// after a start of the program; an emergency, a hold, a command that ends mowing, a start of the schedule or leaving
// the station end the wait.
class ContinuePart {
 public:
  void SetSettings(CoreAccess core, bool on, double rain_delay_s);
  // Whether the schedule may start the mower (schedule/released): no start without anyone there before that, by hand
  // begun or not. Taken back during an announcement or its check the mower stays and tries again later.
  void SetReleased(CoreAccess core, bool released);
  bool released() const {
    return released_;
  }
  // The mower goes home from mowing now for the reasons of due; request: the run that goes on with the job, end_due:
  // the end of its plan. Whether it waits to go on; else a line says why not.
  bool Begin(CoreAccess core, const std::vector<HomeReason>& due, ScheduleRun request, std::optional<double> end_due);
  // Every tick.
  void Watch(CoreAccess core, double now_s);
  void OnState(CoreAccess core, State to);
  // An emergency, a hold or leaving the contacts during the announcement.
  void WatchAnnouncement(CoreAccess core);
  // The wait ends: CONTINUE_CANCELED with source, an announcement or a check on its way as well; plan: one starts
  // instead.
  void Stop(CoreAccess core, const std::string& source, bool plan = false);
  // A start of the schedule asks: an announcement on its way makes room.
  void MakeRoom(CoreAccess core);
  bool WaitsFor(const std::string& run_id) const {
    return wait_ && wait_->request.run_id == run_id;
  }
  // The schedule pauses these areas, all for none, while it waits or the run that goes on is announced.
  Reason Drop(CoreAccess core, const std::vector<std::string>& area_ids);
  // The node asks for the start now.
  bool Due(CoreFacts core, double now_s) const;
  // Begins the announcement, or tries again later.
  void Start(CoreAccess core, const Reason& node_problem, double now_s);
  // The start was refused after its announcement.
  void Refused(CoreAccess core, const Reason& why);
  bool waiting() const {
    return wait_.has_value();
  }
  // waiting of robot_state, none without.
  std::optional<WaitingData> Data(CoreFacts core) const;

 private:
  struct Wait {
    ScheduleRun request;
    std::optional<double> end_due;
    // charge, rain or heat: the first reason of going home.
    std::string after;
    double since = 0;
    double until = 0;
    // Rain counted since the job began to wait: rain_delay_minutes from the last wet sample on.
    bool rained = false;
    std::optional<double> wet_since;
    std::optional<double> dry_since;
    std::optional<double> no_current_since;
    std::optional<double> high_since;
    std::optional<double> full_at;
    std::optional<double> cool_at;
    std::optional<double> off_since;
    double next_try = 0;
    std::string told;
  };

  // The latest time (monotonic s) of what is met, none while something is not.
  std::optional<double> ReadyAt() const;
  // What the mower waits for now: charge, rain or heat.
  std::string For() const;
  void WatchWeather(CoreAccess core);
  void WatchBattery(CoreFacts core);
  void WatchHeat(CoreFacts core);
  void TryAgain(CoreAccess core, const Reason& why, double after_s);
  static bool Announcing(CoreAccess core);

  bool on_ = true;
  bool released_ = false;
  double rain_delay_ = 1800.0;
  double now_ = 0;
  // s along the lanes in the run on its way or the last one, without its ways and pauses.
  double mowed_s_ = 0;
  int short_runs_ = 0;
  std::optional<Wait> wait_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_CONTINUE_PART_H
