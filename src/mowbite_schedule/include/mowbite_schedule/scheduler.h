#ifndef MOWBITE_SCHEDULE_SCHEDULER_H
#define MOWBITE_SCHEDULE_SCHEDULER_H

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_schedule/model.h"

namespace mowbite_schedule {

// The state of robot_state a start goes from, without a sub state.
constexpr char kIdle[] = "IDLE";
// A plan fires in this many seconds after its time, later only from waiting.
constexpr int64_t kWindow = 60;
// How long a plan waits for the battery or the end of a hold, from its time.
constexpr int64_t kWaitLimit = int64_t{2} * 3600;
// How long the answer of the weather may take.
constexpr double kWeatherDeadline = 15.0;
// Weather older than this counts as none.
constexpr double kWeatherMaxAge = 30 * 60.0;
// A start without an answer fails after this long; an accepted run ends after this long without word while the logic
// is idle.
constexpr double kRunSilence = 120.0;
// s after which a DropTasks not accepted goes again, also while the phase of the run stays.
constexpr double kDropRetry = 10.0;
constexpr size_t kLogEntries = 100;
// Rain now from this (mm), or in one of the coming hours from this (mm), skips the start.
constexpr double kRainNowMm = 0.05;
constexpr double kRainHourMm = 0.2;

struct Area {
  std::string id;
  bool mowable = false;  // active and mowed
};

// What the scheduler sees once a second.
struct Facts {
  int64_t wall = 0;  // unix s
  double mono = 0;   // s
  bool clock_ok = false;
  std::string clock_reason;
  bool logic_fresh = false;  // robot_state came within the last 5 s
  std::string state;         // of the logic, e.g. IDLE
  bool docked = false;       // on the contacts
  bool emergency = false;    // emergency stop, its latch or the restart hold
  int battery = 0;           // %
  bool rain_sensor = false;
  bool rain_wet = false;
  int rain_mode = 0;
  bool hold = false;  // system.hold or a driver holds
  bool data_rollback = false;  // the data went back to an older backup, the map waits for data.rollback.confirm
  bool setup_ready = false;    // the setup releases the schedule: its lock is open and dock_test passed
  std::string waiting_run;     // the run the logic waits to go on with, empty without
  std::optional<double> latitude;
  std::optional<double> longitude;
  std::vector<Area> areas;  // of the map, in its order
};

struct WeatherRequest {
  int64_t id = 0;
  double latitude = 0;
  double longitude = 0;
  int hours = 1;
};

struct Weather {
  int64_t id = 0;
  bool ok = false;
  double age_s = 0;
  bool has_rain = false;
  double rain_now_mm = 0;
  std::vector<double> rain_hour_mm;
  bool has_temp = false;
  double temp_c = 0;
};

// A start for the logic (StartRun).
struct RunRequest {
  std::string run_id;
  std::vector<std::string> area_ids;   // the list of the plan, the job it names; empty: every mowing area
  std::vector<std::string> pass_over;  // in area_ids or on the map: paused or unknown, left out by this run only
  bool restart = false;
  std::optional<double> angle_offset_deg;
  bool dark_allowed = false;  // starts and mows in the dark
  bool until_sunset = true;   // docks at the next sunset
  int64_t end_in_s = 0;       // home after this long; 0: no end
};

// Areas the running plan leaves out from now on (DropTasks); empty: all of them.
struct DropRequest {
  std::string run_id;
  std::vector<std::string> area_ids;
};

enum class Phase { kNone, kAnnouncing, kChecking, kUndocking, kMowing, kEnded };

// What the logic says of a run it took (RunStatus).
struct RunStatus {
  std::string run_id;
  Phase phase = Phase::kNone;
  std::string end_code;  // with kEnded
  std::string detail;
};

// mowbite/schedule/ready: whether the next start of a plan would go with the states of now.
struct Ready {
  bool ok = false;
  std::string reason;  // the word schedule.log would write for it; empty with ok
  bool operator==(const Ready& other) const { return ok == other.ok && reason == other.reason; }
};

struct LogEntry {
  int64_t t = 0;
  std::string what;
  json detail;  // text or null
  json more;    // text, number or null
  json at;      // "HH:MM" of the plan or null
};

// What the node has to do after a call.
struct Output {
  std::optional<WeatherRequest> weather;
  // Write the state first; if that fails, StartFailed("storage") instead of the start.
  std::optional<RunRequest> start;
  std::optional<DropRequest> drop;
  bool state_changed = false;
  bool log_changed = false;
  bool file_changed = false;
};

// What the scheduler starts from: file and state as stored (state: schedule-state.json, null when missing), log:
// schedule-log.json, now in unix s.
struct SchedulerStart {
  ScheduleFile file;
  bool available = false;
  json state;
  json log;
  int64_t now = 0;
};

// The decision of the schedule without clock, files or ROS: the node gives it the time and the states, carries out
// what it asks for and stores its texts. A plan fires at most once per local date (S4), only from the station (S1)
// with a safe clock (S3); one missed while the OS was off is not made up (S5).
class Scheduler {
 public:
  explicit Scheduler(const SchedulerStart& start);

  void Tick(const Facts& facts);
  void OnWeather(const Weather& weather);
  // The answer of the logic to a start: taken, or refused with the reason (3.1a) and its value.
  void OnStartAnswer(const std::string& run_id, bool accepted, const std::string& reason, const json& value);
  // The start did not reach the logic (detail: storage, service).
  void StartFailed(const std::string& run_id, const std::string& detail);
  void OnRunStatus(const RunStatus& status);
  // A stop that found the mower at rest: a plan that waits for its start is over for its day.
  void OnRestStop();
  // The answer of the logic to the areas left out of a run (DropTasks); one refused or not sent goes again with the
  // next phase of the run.
  void OnDropAnswer(const std::string& run_id, bool accepted);
  // schedule.set and schedule.leftovers; a pause during a run of the schedule leaves its areas out.
  std::optional<Invalid> SetSchedule(const json& change, int64_t now);
  std::optional<Invalid> SetLeftovers(const json& change);

  // What has to be done since the last call, then cleared.
  Output TakeOutput();

  const ScheduleFile& file() const { return file_; }
  // Whether the schedule may start the mower now; else UnavailableReason says why.
  bool available() const { return UnavailableReason() == nullptr; }
  // platform_off: neither the platform nor the setup (lock open, dock_test passed) releases it; data_rollback: the map
  // waits for its confirmation; else null.
  // The platform or the setup lets the schedule start the mower.
  bool Released() const;
  const char* UnavailableReason() const;
  // The next start (unix s): now while a plan waits or starts; nothing without one, switched off or with an unsafe
  // clock.
  std::optional<int64_t> NextStart() const;
  // Nothing while no start is to come; T2 to T13 without the weather, for the next plan or the one that waits.
  std::optional<Ready> ReadyNow() const;
  json StateJson() const;
  json LogJson() const;
  json LogEntries(size_t limit) const;

 private:
  struct PlanKey {
    Date date;
    int time = 0;
    bool operator<(const PlanKey& other) const;
    bool operator==(const PlanKey& other) const { return date == other.date && time == other.time; }
  };
  enum class WaitKind { kBattery, kHold };
  struct Waiting {
    PlanKey key;
    WaitKind kind = WaitKind::kBattery;
    bool battery_logged = false;
    bool hold_logged = false;
  };
  struct Pending {
    PlanKey key;
    int64_t id = 0;
    double deadline = 0;
    std::optional<Weather> answer;
  };
  struct Run {
    PlanKey key;
    std::string run_id;
    std::vector<std::string> area_ids;
    bool asked = false;  // StartRun sent, no answer yet
    bool mowing = false;    // its start is in the log
    bool leaves = true;     // it has not mowed yet since it started or went on
    bool drop_open = false;  // DropTasks sent, not accepted yet
    bool called_off = false;  // while it leaves its plan went, was paused or the schedule switched off
    bool stopped = false;    // STOP came before the answer to StartRun
    bool continued = false;  // the logic goes on with it by itself, after charging, rain or heat
    double drop_at = 0;      // mono of the last DropTasks
    Phase phase = Phase::kNone;
    double last_word = 0;  // mono
  };
  enum class Verdict { kGo, kDecided, kWaitOffline };
  // The first row a plan fails with the states of now: its word and detail, or kGo.
  struct Row {
    enum Kind { kGo, kSkip, kWait, kOffline } kind = kGo;
    const char* word = "";
    json detail;
    WaitKind wait = WaitKind::kBattery;
  };

  // The end asked of the logic for a run it waits to go on with; open until it took it.
  struct WaitDrop {
    std::string run_id;
    double at = 0;
    bool open = false;
  };
  // The key of the run_id of a plan, none for another run.
  static std::optional<PlanKey> KeyOf(const std::string& run_id);
  // The run the logic waits to go on with ends with its plan: deleted, paused for the day or the schedule switched off.
  void DropWaitingRun();
  // A run of a plan the logic goes on with by itself is watched again: a pause of the schedule still reaches it.
  void TakeUp(const RunStatus& status);
  void Log(const std::string& what, json detail, json more, const std::optional<PlanKey>& key);
  // Logs the word that decides the plan and ends its wait.
  void Decide(const PlanKey& key, const std::string& what, json detail);
  void Mark(const PlanKey& key);
  bool Handled(const PlanKey& key) const;
  int64_t PlanUnix(const PlanKey& key) const;
  std::optional<PlanKey> DuePlan() const;
  void SweepMissed();
  void EndWait(const char* battery_word, const char* hold_word);
  void TickWaiting();
  // Rows T3 to T13 without a side effect.
  Row Rows(const PlanKey& key, const Plan& plan, bool from_wait) const;
  // Rows T3 to T13 with their log and wait; kGo when it may start.
  Verdict Check(const PlanKey& key, const Plan& plan, bool from_wait);
  bool Planning() const;
  // A plan waits, asks for the weather or its start has not reached mowing.
  bool Starting() const;
  // The next plan that has not fired yet.
  std::optional<PlanKey> NextPlan() const;
  void Ask(const PlanKey& key, const Plan& plan, bool from_wait);
  void ResolveWeather();
  void Start(const PlanKey& key, const Plan& plan);
  // DropTasks for the areas the pause covers today while a run of the schedule goes on.
  void DropPaused();
  // Whether a plan does not run any more: the schedule off, the plan changed or gone, or all of it paused.
  bool Gone(const PlanKey& key) const;
  // Whether the run is to end before it mows, by the schedule as it is now.
  void WatchRun();

  ScheduleFile file_;
  const bool available_;
  WaitDrop wait_drop_;
  Facts facts_;
  bool ticked_ = false;
  std::map<Date, std::set<int>> handled_;
  // Due while the logic was silent, skip_offline once the window is over.
  std::set<PlanKey> seen_offline_;
  // Logged skip_clock: with an unsafe clock the date may be wrong, so these marks are not stored.
  std::set<PlanKey> clock_skipped_;
  std::optional<Waiting> waiting_;
  std::optional<Pending> pending_;
  std::optional<Run> run_;
  std::deque<LogEntry> log_;
  int64_t next_weather_id_ = 1;
  Output out_;
};

json EntryToJson(const LogEntry& entry);

// The index in entries (oldest first) of the first one after noticed, the last entry told; entries.size() when none
// came since. All are new when noticed is null (the log was empty) or no longer among them (more came than it keeps).
size_t FirstUnnoticed(const json& entries, const json& noticed);

}  // namespace mowbite_schedule

#endif  // MOWBITE_SCHEDULE_SCHEDULER_H
