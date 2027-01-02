#ifndef MOWBITE_LOGIC_LOGIC_TYPES_H
#define MOWBITE_LOGIC_LOGIC_TYPES_H

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_logic/area_recorder.h"
#include "mowbite_logic/docking.h"
#include "mowbite_logic/home_watch.h"
#include "mowbite_logic/marker_dock.h"
#include "mowbite_logic/mowing_job.h"
#include "mowbite_logic/obstacle_part.h"
#include "mowbite_logic/reasons.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

// What the logic needs from hw/status.
struct HardwareSnapshot {
  bool telemetry_ok = false;
  // Blocked by the driver; the reason bits come from it, numbered like the EMERGENCY event.
  bool emergency = false;
  int emergency_reason = 0;
  bool rain = false;
  bool dock_contact = false;
  // The contact as the last report had it, not debounced: docking stops at the first one.
  bool dock_contact_raw = false;
  // The driver holds motion and blade for an update (hold.json), also one it cannot read.
  bool hold = false;
  bool battery_ok = false;
  // The blade is commanded on or its motor reports any rpm (BladeMayTurn of mowbite_msgs).
  bool blade_may_turn = false;
  float battery_voltage = 0;
  // Positive while discharging.
  float battery_current = 0;
  uint8_t battery_percentage = 0;
  int8_t battery_temperature = 0;
  struct Motor {
    bool ok = false;
    int16_t rpm = 0;
    float current = 0;
    int8_t temperature = 0;
  };
  Motor blade;
  Motor left;
  Motor right;
  // Monotonic s when the node got the report: the check of the charge and its watch measure time with it.
  double time_s = 0;
};

// What the logic needs from localization/pose.
struct PoseSnapshot {
  double x = 0;
  double y = 0;
  double heading = 0;
  float position_accuracy = 999;
  float orientation_accuracy = 999;
  bool orientation_valid = false;
  // The position comes from RTK float: not for the station, a recording or a start again near a hard edge.
  bool rtk_float = false;
  // position_accuracy without the part of the heading, for the station: its reference check sets the heading.
  float position_accuracy_at_heading = 999;
};

// A position of the GNSS receiver without RTK fixed in the map frame, accuracy in m, with the time of the last hardware
// status (monotonic s). The localization does not follow it: it is for the alarm of a mower carried off.
struct RoughFix {
  double x = 0;
  double y = 0;
  double accuracy = 999;
  double time_s = 0;
};

// The lock of the drive-on of the planner (PlanTransit drive_on) after an emergency: place is where base_link
// stood when the emergency ended, none while it lasts or until a good position came. It ends kDriveOnFreeM m from
// the place.
constexpr double kDriveOnFreeM = 1.0;
struct DriveOnLock {
  bool locked = false;
  std::optional<std::pair<double, double>> place;
};
// The lock as <data_dir>/drive-on-lock.json keeps it over a restart: {"locked", and with a place "x", "y"}. A text
// that is no such record reads as locked without a place.
constexpr char kDriveOnLockFile[] = "drive-on-lock.json";
std::string DriveOnLockText(const DriveOnLock& lock);
DriveOnLock ParseDriveOnLock(const std::string& text);

// The calibration drive: before a start a position this accurate (m) with a heading and min_battery percent of
// charge; the status of the program counts for status_timeout (s), and without a sign of the drive for timeout (s) the
// logic ends it.
struct CalibrationConfig {
  double max_position_accuracy = 0.03;
  int min_battery = 30;
  double status_timeout = 2.0;
  double timeout = 2.0;
};

// A path of the job that got stuck (TIMEOUT, WHEELS_SLIPPING): the mower gets free back_distance m at back_speed m/s
// (at most kStuckMaxSpeed), the blade off, straight back along its heading or on an arc ahead where the follower finds
// room (StuckWayFor), and goes on along the path from there, up to tries times at one place.
struct StuckConfig {
  double back_distance = 0.3;
  double back_speed = 0.1;
  int tries = 2;
};

struct LogicConfig {
  // Empty is 0 % for the app and where mowing goes home (the highest voltage of battery_low_window s below it). The
  // values here are those of the tests (6S Li-ion), each platform sets its own.
  double battery_empty_voltage = 21.0;
  double battery_full_voltage = 25.2;
  double battery_low_window = 20.0;
  // The MCU reports no charge voltage, dock contact stands in for it.
  double dock_charge_voltage = 28.0;
  // GPS counts as good up to this accuracy (m), like max_position_accuracy of OpenMower. The localization and the
  // follower take it from the logic (logic/gps_limits).
  double max_position_accuracy = 0.1;
  // Its max_position_accuracy is the one above.
  RecorderConfig recorder;
  // Mowing. The blade only with mow_with_blade, and then only on mow segments (perimeter, lanes, turns).
  bool mow_with_blade = false;
  // The platform offers MANUAL_MOWING (manual_mowing.*).
  bool manual_mowing = false;
  // Before a path starts on a mow segment the blade has to reach this rpm within mower_spinup_timeout (s); 0: no wait.
  int mower_spinup_rpm = 0;
  double mower_spinup_timeout = 10.0;
  // The blade counts as running from this rpm on, for BLADES events.
  int blade_running_rpm = 100;
  // s with a good position before mowing or docking goes on after the GPS got bad; docking fails after gps_timeout s
  // without one.
  double gps_wait_time = 10.0;
  double gps_timeout = 10.0;
  // Mowing goes home below this voltage (V), held for battery_critical_time (s) against dips under load; below empty.
  // Assumption until the discharge curve is measured: 3.28 V per cell.
  double battery_critical_voltage = 19.7;
  double battery_critical_time = 2.0;
  // Mowing goes home with the battery this hot (°C), 0 for never, and does not start then.
  double battery_hot_temperature = 0;
  // Settings of params.set: the blade motor this hot (°C) sends mowing home, a start needs it below cold; rain_mode
  // other than 0 sends it home after rain_check_seconds of rain.
  double motor_hot_temperature = 70.0;
  double motor_cold_temperature = 40.0;
  int rain_mode = 0;
  double rain_check_seconds = 20.0;
  // m: farther from the start of a path the mower first drives there over the drivable areas.
  double approach_distance = 0.5;
  // s between checkpoints while a path is mowed.
  double checkpoint_period = 30.0;
  // m ahead of base_link where the charging contacts of the mower are. Below 0 they are behind it: it backs onto the
  // docking station and stands there facing away from the heading of the station in the map. Above 0 it drives on
  // forwards and faces that heading. 0: the platform has no charging contacts and does not dock (NO_CHARGE_CONTACTS).
  double dock_contact_x = 0;
  // On the docking station mowing and drives start only after the reference check (G24): a position at least
  // dock_max_position_accuracy (m) and, with the heading of the station set, base_link within dock_reference_limit (m)
  // of the recorded station.
  double dock_max_position_accuracy = 0.03;
  // The pose from the dock marker may be worse by this per m from the docked place (mowbite_safety, same value).
  double dock_accuracy_per_m = 0.09;
  double dock_reference_limit = 0.10;
  // s a mower stands for a fault without anyone at it until it goes home by itself once (UnattendedPart, G100), 0
  // never; the last time it still begins.
  double unattended_wait = 900.0;
  double unattended_last = 3600.0;
  // s the mower only stood and nobody was at it until the platform may rest (StandbyPart).
  double standby_wait = 600.0;
  // After the reference check the mower leaves the station before mowing or a drive starts, straight against the way
  // in: forwards with the contacts behind base_link, else backwards (PlanLeave).
  UndockConfig undock;
  // After JOB_COMPLETE, mowing.abort and on docking.start the mower drives onto the station contacts first; a try that
  // fails also drives out like undocking.
  DockConfig dock;
  // Docking by the dock marker in the station frame, where the platform has one: docking.test, and with its guide
  // docking.start and going home.
  MarkerConfig marker;
  // DOCKED only with the charge confirmed on the contacts, CHARGING_LOST in IDLE on the station (G19).
  ChargeConfig charge;
  CalibrationConfig calibration;
  // The hold for obstacles (obstacle_mode stop).
  ObstacleConfig obstacle;
  StuckConfig stuck;
  // Seed of the job, session and event ids; the node draws it, the journal keeps it.
  uint64_t id_seed = 0;
};

// The accuracy docking and the recording of the docking station need (m).
inline double DockAccuracyLimit(const LogicConfig& config) {
  return std::min(config.dock_max_position_accuracy, config.max_position_accuracy);
}

// The position is as good as the docking station and its reference need: within limit, and never from RTK float.
inline bool DockAccurate(const PoseSnapshot& pose, double limit) {
  return !pose.rtk_float && pose.position_accuracy <= limit;
}

// Why the battery voltages of the config do not fit (critical < empty < full), empty when they do.
std::string BatteryVoltagesProblem(const LogicConfig& config);
// Why a time, speed or clearance of the config is out of its range, empty when all fit. The clearances of driving
// around objects keep at least G46: 0.30 m and 2 sigma on the way around, 0.10 m beside a lane, 0.3 m/s.
std::string ConfigRangeProblem(const LogicConfig& config);

// calibration/status: the problems of the program against a drive from here (room, sensors, map) and the lane it
// would take (lane_length 0 without one), with the strip it needs.
struct CalibrationStatus {
  std::vector<Reason> problems;
  double heading = 0;
  double lane_length = 0;
  double strip_length = 0;
  double strip_width = 0;
  // A drive on the lane: its rounds and the time it should take (s).
  int rounds = 0;
  double expected_s = 0;
  bool running = false;
};

// The goal for calibration/run: the lane of the status the start was checked with.
struct CalibrationGoal {
  double heading = 0;
  double lane_length = 0;
};

// How the program ended a drive: DONE with the status and summary of the result, else why it stopped.
struct CalibrationOutcome {
  std::string reason;
  std::string message;
  std::string status;
  std::string summary;
};

// How an undocking ended, for the node: undocked or not, whether a drive waits for it, and why the drive or mowing
// after it did not start (empty if it did).
struct UndockOutcome {
  bool undocked = false;
  bool for_drive = false;
  Reason why;
};

// An action of the catalog (mowbite_api::ActionId) as a client may offer it now.
struct Action {
  std::string id;
  std::string name;
  bool enabled = false;
  // Only mowing.start while off: the reason of MOWING_REFUSED a start would get now.
  std::string reason = "";
};

// The mower waits to go on or to go home by itself, in unix s: what for, since when, the earliest time it drives off
// (none while that is open) and the latest.
struct WaitingData {
  std::string what;
  // With charge, rain and heat the run it waits to go on with.
  std::string run_id;
  int64_t since = 0;
  std::optional<int64_t> from;
  int64_t until = 0;
};

// The mower stands and drives by itself or for a command from away in seconds_left.
struct AnnouncedData {
  // remote, schedule, continue or home.
  std::string by;
  // What it does then: the command from away, else mowing.start or docking.start.
  std::string command;
  int seconds_left = 0;
};

struct RobotStateData {
  std::string state;
  std::string sub_state;
  // IDLE, and the mower moves soon by itself: a start is announced or checks the position on the station.
  bool starting = false;
  float battery_percentage = 0;
  bool emergency = false;
  bool is_charging = false;
  bool rain_detected = false;
  // The blade may turn: commanded on, its motor reports any rpm, or no telemetry tells otherwise.
  bool blade_running = true;
  // The driver reports: hw/status is recent.
  bool hardware = false;
  // 1 at perfect accuracy, 0 at max_position_accuracy or worse, without a recent pose or without a heading.
  // OpenMower sends -1 for a bad position with a valid heading; a negative percentage is not shown here.
  float gps_percentage = 0;
  double pose_x = 0;
  double pose_y = 0;
  double pose_heading = 0;
  // 999 without a recent pose: an accuracy of 0 would read as a perfect RTK fix in the app.
  float pos_accuracy = 999;
  float heading_accuracy = 999;
  bool heading_valid = false;
  // Bits as in EMERGENCY events, 0 without emergency.
  int emergency_reason = 0;
  // While mowing: the area (counting the mow areas of the map), the path of its plan and the pose in it; else -1.
  int current_area = -1;
  int current_path = -1;
  int current_path_index = -1;
  // While mowing: the pieces of the area left out, in the order of the plan; retry_index: once the plan is done, the
  // pose the mower got to along the first one with retry, which is mowed again now; else -1.
  std::vector<LeftOutPiece> left_out;
  int retry_index = -1;
  // While mowing: the place of the area in the areas of the job and their number; else -1.
  int task_index = -1;
  int task_count = -1;
  // The job of the trip: undocking for it, mowing, the way home after it; else empty.
  std::string job_id;
  // In PAUSED: the code of the reason that holds the mower (PauseReason) and its kind with OBSTACLE; else empty.
  std::string pause_reason;
  std::string pause_kind;
  std::optional<WaitingData> waiting;
  std::optional<AnnouncedData> announced;
  // STOP or a lift was in this emergency: emergency.reset from away does not release it.
  bool emergency_home_only = false;
  // ObstaclePart::RearWatch.
  std::string rear_watch = "none";
  // StandbyPart::Name.
  std::string standby = "awake";
  // The command from home that waits until it is awake.
  std::string waking_for;
};

// What a sensor value means, numbered as in mowbite_msgs/SensorSpec.
enum class SensorMeaning : uint8_t { kUnknown = 0, kVoltage, kCurrent, kTemperature, kRevolutions, kDistance };

struct SensorDefinition {
  std::string id;
  std::string name;
  std::string unit;
  bool text = false;
  SensorMeaning meaning = SensorMeaning::kUnknown;
  // NaN where there is no limit.
  double min = std::numeric_limits<double>::quiet_NaN();
  double max = std::numeric_limits<double>::quiet_NaN();
  double critical_low = std::numeric_limits<double>::quiet_NaN();
  double critical_high = std::numeric_limits<double>::quiet_NaN();
};

struct SensorReading {
  std::string id;
  double value = 0;
  std::string text;
};

enum class ActionResult { kRejected, kDone, kReleaseEmergency };

// How a command of the catalog (mowbite_api::Commands) went, the same whether its action or its RPC sent it.
struct CommandOutcome {
  // The params do not fit (-32602), with the field at fault; nothing happened.
  std::string invalid;
  std::string invalid_field;
  bool accepted = false;
  // emergency.reset: the node asks the safety node, whose answer decides.
  bool release = false;
  // The answer: state and sub_state right after it and the fields of the command.
  json result = json::object();
  // Why not, and the data of the -32600: event names the group of its texts, event_id the event it also went out as.
  Reason why;
  json data = json::object();
};

// How the latest release of the emergency ended: released, or refused with the reason and the id of its event; seq
// counts the outcomes since the start.
struct ReleaseOutcome {
  uint64_t seq = 0;
  bool released = false;
  Reason why;
  std::string event_id;
};

struct ReasonChange {
  int from = 0;
  int to = 0;
};

// What the core asks of the node, one type per command, in the order it came up (TakeEffects).
// A drive or a leg of the job has to stop at once (emergency, no pose, no safety measurement, pause, skip, abort): the
// node cancels it, and a drive ends with why, the first reason given.
struct DriveCancel {
  Reason why;
};
// The logic left a state that drives: one zero command to the wheels at once instead of waiting for the cmd_vel
// watchdog of the driver.
struct StopRequest {};
// The goal of calibration/run is canceled.
struct CalibrationCancel {};
// hw/charge off before the mower leaves the contacts (the answer goes to OnChargeOff), or on again.
struct ChargeOff {};
struct ChargeOn {};
// localization/set_heading with the heading of the station for the reference check, whose answer goes to OnDockCheck.
struct ReferenceCheck {
  double heading = 0;
};
// localization/start_at_contacts before a way out by the wheels, whose answer goes to OnDockPoseStarted.
struct StartDockPose {};
// The enabled flags of the actions changed.
struct ActionsChanged {};
// A line for the log.
struct Notice {
  std::string line;
};
// checkpoint.json with this text, after each change worth keeping.
struct Checkpoint {
  std::string text;
};
// The phases of a run of the schedule, numbered as in mowbite_msgs/RunStatus.
enum class RunPhase : uint8_t { kNone = 0, kAnnouncing, kChecking, kUndocking, kMowing, kEnded };
// logic/run: the run of the schedule is in a new phase; with kEnded how it ended (end_code, detail).
struct RunChanged {
  std::string run_id;
  RunPhase phase = RunPhase::kNone;
  std::string end_code;
  std::string detail;
};
// The alignment found the heading, or the announcement of a command from away is over: the node runs the command of the
// user it stood for again, as if it came now from home.
struct AlignDone {
  std::string command;
  json params;
};
// The index of a type is its number in the journal: new ones only at the end.
using Effect = std::variant<DriveCancel, StopRequest, CalibrationCancel, ChargeOff, ChargeOn, ReferenceCheck,
                            UndockPath, UndockOutcome, CalibrationGoal, MapEdit, Event, ReasonChange, ActionsChanged,
                            Notice, Checkpoint, RunChanged, ObstacleNote, AlignDone, StartDockPose>;

// When the node carries an effect out in its step: what halts first, then (after os-session.json) what acts, among
// it what starts a motion, and last what is written or published.
enum class EffectPhase { kHalt, kAct, kRecord };
EffectPhase PhaseOf(const Effect& effect);
// The name of the type of an effect, for logs and the export of a journal.
const char* EffectName(const Effect& effect);

// Bits of the reason in an EMERGENCY event, as the app reads them (EmergencyReason of OpenMower) and as
// hw/status carries them.
constexpr int kEmergencyLatch = 1 << 0;
constexpr int kEmergencyTimeoutInputs = 1 << 1;
constexpr int kEmergencyStop = 1 << 2;
constexpr int kEmergencyLift = 1 << 3;
// More than one lift sensor: a board can report it without kEmergencyLift.
constexpr int kEmergencyLiftMultiple = 1 << 4;
constexpr int kEmergencyCollision = 1 << 5;
constexpr int kEmergencyHighLevel = 1 << 7;
// Both sides of the bumper: a board can report it without kEmergencyCollision.
constexpr int kEmergencyCollisionMultiple = 1 << 9;
constexpr int kEmergencyLiftAny = kEmergencyLift | kEmergencyLiftMultiple;
constexpr int kEmergencyBumperAny = kEmergencyCollision | kEmergencyCollisionMultiple;
constexpr int kEmergencyFirmwareIncompatible = 1 << 12;
constexpr int kEmergencyImuTimeout = 1 << 16;
constexpr int kEmergencyMowerNotStopped = 1 << 17;
// The restart hold of the logic (mowbite_hold/restart.h), also without a driver.
constexpr int kEmergencyUnexpectedRestart = 1 << 21;

// What the start found about the end before it, for the event UNEXPECTED_RESTART.
struct RestartReport {
  // KERNEL_CRASH, OS_CRASH or POWER_LOSS.
  std::string cause;
  std::string detail;
  // unix s, 0 when not known.
  int64_t crashed_at = 0;
  std::string state_before;
  std::string job_id_before;
  // The mower waits for a release, also by a hold from before.
  bool hold = false;
  // {node, seconds, limit} when the watch of the container ended it for a stalled node, else null.
  json stalled;
};

// "LATCH, LIFT": the names of the bits from the catalog in bit order, one UNKNOWN for all bits without a name.
inline std::string EmergencyReasonNames(int reason) {
  return mowbite_api::EmergencyNames(reason);
}

// The driver refused the blade for lift alone, which the board has not latched.
inline bool LiftedOnly(int reason) {
  return reason != 0 && (reason & ~kEmergencyLiftAny) == 0;
}

// Why mowing pauses or a drive ends for an emergency, worded alike whether hw/status or a refused blade told it.
inline Reason EmergencyWhy(int reason) {
  return Reason("EMERGENCY", "Emergency: " + EmergencyReasonNames(reason));
}

// Called with every event the core adds, before it is queued; for the tests against the catalog, none by default.
using EventObserver = void (*)(const std::string& type, const json& details);
void SetEventObserver(EventObserver observer);

// What the watch of the way home takes from a report of the hardware.
HomeSample HomeSampleOf(const HardwareSnapshot& hw, double now_s);

// How a drive of the follower for a job ended. kNoWay: the planner found no way for an approach from where the mower
// stands (NO_WAY or START_OUTSIDE of PlanTransit); for any other leg it counts as kFailed.
enum class LegEnd { kDone, kCanceled, kGps, kEmergency, kFailed, kNoWay };

// What the node does next for the job.
struct JobStep {
  // By number in the journal: new kinds at the end.
  enum class Kind {
    kNone,
    kPlan,
    kApproach,
    kFollow,
    kSkippedPath,
    kCut,
    kDetour,
    kBack,
    kEscape,
    kStuckWays,
    kAheadWay,
    kFollowOn
  };
  Kind kind = Kind::kNone;
  // kPlan: the area to plan. kCut: the area of the job. kApproach, kDetour: the same with the blade on,
  // the only one they drive in, else none.
  std::string area_id;
  // kApproach: where to drive to, over the drivable areas. kDetour: the same around the circles, within the area while
  // the blade is on. kStuckWays: where the follower is asked for the ways to get unstuck from (OnStuckWays).
  JobPose goal;
  // kCut: the paths of the plan from the current one on, cut from start_index of the first, by the circles.
  std::vector<JobPath> paths;
  std::vector<AvoidCircle> circles;
  // kFollow: the path and the pose to start at. kSkippedPath: the same for a piece of the path a skip left, or of the
  // path of the job up to the pose it goes on at (WaysOn); the path ends with the piece and is a transit all along.
  // kBack: straight backwards out of where a path got stuck, from where the mower stands along its heading
  // (StuckConfig). kEscape: straight ahead or back along the heading, or on an arc ahead, to where the follower found
  // room for a turn it refused at the start of a way, the blade off.
  JobPath path;
  size_t start_index = 0;
  // kAheadWay: the question for the way from there to goal within the area of area_id, out of the circles, while the
  // follower drives on; its answer carries id (OnAheadWay). kCut: the ways begin there, not at the mower, which drives.
  std::optional<JobPose> from;
  int id = 0;
  // kFollowOn: path from start_index on takes the place of the path followed now, without a stop. With a way: up to
  // pose leave, along it, then on from pose join; the node tells where the follower is (OnAroundStage).
  size_t leave = 0;
  size_t join = 0;
  std::vector<JobPose> way;
};

// The planner's answer to kAheadWay: ok with the poses of the way, else the code of why there is none.
struct AheadWayAnswer {
  int id = 0;
  bool ok = false;
  std::string code;
  std::vector<JobPose> way;
};
// Where the follower is on a path with a way around objects in it: on the way, or on the path again behind them.
enum class AroundStage { kOnWay, kBehind };

// s after the answer of the safety node within which the end of the emergency counts as released by the command.
constexpr double kReleaseSourceS = 2.0;

// A job asks the planner again this often in a row when it gave no answer; then mowing ends and the mower goes home.
constexpr int kPlannerRetries = 3;
// The position lost within kLostPlace m of where it was lost first counts as lost there again, until the mower gets
// farther than that from it with a good one. The second time there while mowing a path leaves out the poses ahead up
// to the first one farther than kLeftOutReach m (straight) from the mower, to be mowed once the plan of the area is
// done; while those are mowed it leaves the piece unmowed. The third time there, or a piece beyond kLeftOutMax open in
// the area, waits for the user (POSITION_UNSTABLE).
constexpr double kLostPlace = 1.0;
constexpr int kLostLeavesOut = 2;
constexpr int kLostPauses = 3;
constexpr double kLeftOutReach = 2.0;
constexpr int kLeftOutMax = 10;

// A cut of the plan (cut_plan) that found no way in the planner's time is asked for once more.
constexpr int kCutRetries = 1;

// m within which a path of the job that gets stuck again counts as stuck at the same place (StuckConfig::tries).
constexpr double kStuckPlace = 1.0;
// Backing out: m the poses of its leg lie apart at most, and m short of its end at which it counts as done.
constexpr double kBackSpacing = 0.1;
constexpr double kBackDone = 0.05;
// s the watch sensors have to see before a path backwards of the plan begins.
constexpr double kBackLook = 2.0;
// Mowing that stood this long (s) tells before it drives on, and waits then (s).
constexpr double kLongStand = 60.0;
constexpr double kDriveOnNotice = 3.0;
// It stands until a leg moved it this far (m) or turned it this much (rad): the planner may still think.
constexpr double kStandMoved = 0.1;
constexpr double kStandTurned = 0.2;
// s the mower stands before the leg backwards is laid: wheels that slipped left the pose ahead of the GPS, and the
// localization sets it back within that time (a run of GPS fixes against the estimate).
constexpr double kBackSettle = 2.0;
// s the blade may take to stand before the follower goes back to the place of a turn; then the job pauses.
constexpr double kTurnBackWait = 30.0;
// m/s getting unstuck goes at most.
constexpr double kStuckMaxSpeed = 0.2;

// m of the path a skip left that the mower drives on at a time, the blade off, while the planner finds no way from
// there to the next path; after each piece the job asks for that way again.
constexpr double kSkippedPathPiece = 2.0;

// Whether the planner gave no answer: PLANNER_TIMEOUT or PLANNER_MISSING.
bool PlannerSilent(const Reason& why);
// Whether the planner found no way with what it was to keep out of: NO_WAY, START_OUTSIDE or GOAL_OUTSIDE, as the code
// or as the cause of a failed transit.
bool WayBarred(const Reason& why);
// Whether the planner found no way for the goal of it, code or cause as in WayBarred: NO_WAY, GOAL_OUTSIDE or
// SEARCH_LIMIT. Another place may be reached.
bool GoalBarred(const Reason& why);
// Whether the code of the planner for a way means there is none: NO_WAY or START_OUTSIDE; within one area with the
// blade on also GOAL_OUTSIDE and SEARCH_LIMIT, for over all the areas with it off there may be one.
bool NoWayThere(const std::string& code, bool in_area);
// A code of PlanCoverage for an area the planner cannot plan as it is, or of a plan the mower may not drive
// (BackwardsProblem): the job skips the area (BODY_OUT, NO_PLAN, START_UNREACHABLE, BACKWARDS_REFUSED); any other
// failure pauses.
bool PlannerSkipsArea(const std::string& code);

// A start of a plan of the schedule (mowbite_msgs/StartRun).
struct ScheduleRun {
  std::string run_id;
  // The list of the plan in order, the job it names; empty: every mowing area.
  std::vector<std::string> area_ids;
  // Paused or not on the map: this run leaves them out, the job keeps them.
  std::vector<std::string> pass_over;
  bool restart = false;
  bool has_angle = false;
  double angle_offset_deg = 0;
  bool dark_allowed = false;
  // Home at the next sunset.
  bool until_sunset = true;
  // Home this long (s) after the start; 0: no end.
  int64_t end_in_s = 0;
};

// What a mowing.start asks for: the areas in order (none for all) and whether to begin anew; a start of the schedule
// also the areas it leaves out.
struct StartRequest {
  std::vector<std::string> tasks;
  bool restart = false;
  std::vector<std::string> pass_over;
  // Taken by a job that begins with this start, kept by one it goes on with.
  std::optional<double> angle_offset_deg;
};

// s a start of the schedule is announced (S7) before the logic checks again and leaves the station.
constexpr double kAnnounceS = 10.0;

// s before the next start of the schedule within which no update hold is granted.
constexpr int64_t kHoldBeforeStartS = 1800;
// Whether the next start of the schedule (unix s, 0 for none) keeps a hold from being granted at now (unix s): within
// kHoldBeforeStartS of it, or once it is due. Never while held already: the start waits for that hold anyway, and an
// update that needs longer must not lose it.
bool StartBlocksHold(int64_t next_start, int64_t now, bool held);

// The app repeats teleop every 100 ms while the joystick is held and sends one zero when it is let go.
constexpr double kTeleopQuietS = 1.0;

// The state of the logic; PAUSED is MOWING with a pause. kAligning: IDLE, straight ahead until the heading comes.
enum class State {
  kIdle,
  kAreaRecording,
  kDriving,
  kMowing,
  kUndocking,
  kDocking,
  kCalibrating,
  kSetup,
  kAligning,
  kManualMowing
};
// Why mowing pauses; manual, emergency and fault wait for continue, GPS and an obstacle go on by themselves.
constexpr int kPauseManual = 1 << 0;
constexpr int kPauseEmergency = 1 << 1;
constexpr int kPauseGps = 1 << 2;
constexpr int kPauseFault = 1 << 3;
constexpr int kPauseObstacle = 1 << 4;
constexpr int kPauseWaitsForUser = kPauseManual | kPauseEmergency | kPauseFault;
// Pauses that never go home: the user or a person or animal may stand at the mower (G11, G45).
constexpr int kPauseKeepsPlace = kPauseWaitsForUser | kPauseObstacle;
// Buttons and presses of hw/button (ButtonEvent); a command from a button carries the client kButtonClient.
enum class Button { kStop = 1, kHome = 2, kStart = 3, kPower = 4 };
enum class Press { kHeld = 1, kLong = 2, kCanceled = 3, kShort = 4 };
inline constexpr const char* kButtonClient = "button";
enum class Leg { kNone, kPlanning, kApproach, kFollow, kSkippedPath, kCutting, kDetour, kBack, kEscape };

// A stretch of a path of the plan the mower mows while it keeps out of the circles: poses first to last of path.
struct JobPiece {
  int path = 0;
  size_t first = 0;
  size_t last = 0;
};

// The follower's answer to kStuckWays (WaysOut with stuck_m): ok with the ways in its order, else why not.
struct StuckWaysAnswer {
  bool ok = false;
  std::string message;
  std::vector<EscapeWay> ways;
};

// The answer of the planner's cut_plan: the pieces to mow, in order; ok false with code where it gave none.
struct CutAnswer {
  bool ok = false;
  std::string code;
  std::string message;
  std::vector<JobPiece> pieces;
};
// What the reference check on the station is for.
enum class DockCheck { kNone, kMowing, kDrive, kLeave };

// undocking.start, asked for by the host before it switches the mower off: who holds it in front of the station and
// for how long, and how far it is. going: from the answer until it stands there (left) or it ended otherwise (why).
struct LeaveData {
  std::string owner;
  int64_t hold_s = 0;
  bool going = false;
  bool left = false;
  Reason why;
};

// What the node has not taken yet, oldest first; flags (StopRequest, ChargeOff, ...) at most once.
class EffectQueue {
 public:
  void push_back(Effect effect) {
    items_.push_back(std::move(effect));
  }
  std::vector<Effect>::iterator begin() {
    return items_.begin();
  }
  std::vector<Effect>::iterator end() {
    return items_.end();
  }
  std::vector<Effect>::const_iterator begin() const {
    return items_.begin();
  }
  std::vector<Effect>::const_iterator end() const {
    return items_.end();
  }
  // All of them, oldest first; the queue is empty after it.
  std::vector<Effect> Take() {
    std::vector<Effect> out;
    out.swap(items_);
    return out;
  }
  // The effects of one type: whether one waits; a flag added once or every one removed; the waiting one replaced;
  // every one removed.
  template <typename T>
  bool Pending() const;
  template <typename T>
  void SetDue(bool due);
  template <typename T>
  void Replace(T value);
  template <typename T>
  void Drop();

 private:
  std::vector<Effect> items_;
};

template <typename T>
bool EffectQueue::Pending() const {
  return std::any_of(items_.begin(), items_.end(),
                     [](const Effect& effect) { return std::holds_alternative<T>(effect); });
}

template <typename T>
void EffectQueue::SetDue(bool due) {
  if (!due) {
    Drop<T>();
  } else if (!Pending<T>()) {
    items_.push_back(T{});
  }
}

template <typename T>
void EffectQueue::Replace(T value) {
  Drop<T>();
  items_.push_back(std::move(value));
}

template <typename T>
void EffectQueue::Drop() {
  items_.erase(std::remove_if(items_.begin(), items_.end(),
                              [](const Effect& effect) { return std::holds_alternative<T>(effect); }),
               items_.end());
}

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_LOGIC_TYPES_H
