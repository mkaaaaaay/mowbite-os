#ifndef MOWBITE_LOGIC_LOGIC_CORE_H
#define MOWBITE_LOGIC_LOGIC_CORE_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_logic/alarm_part.h"
#include "mowbite_logic/align_part.h"
#include "mowbite_logic/area_recorder.h"
#include "mowbite_logic/blade_load.h"
#include "mowbite_logic/calibration_part.h"
#include "mowbite_logic/continue_part.h"
#include "mowbite_logic/core_access.h"
#include "mowbite_logic/docking.h"
#include "mowbite_logic/docking_part.h"
#include "mowbite_logic/going_home_part.h"
#include "mowbite_logic/home_watch.h"
#include "mowbite_logic/logic_types.h"
#include "mowbite_logic/manual_part.h"
#include "mowbite_logic/marker_dock.h"
#include "mowbite_logic/mowing_job.h"
#include "mowbite_logic/mowing_part.h"
#include "mowbite_logic/obstacle_part.h"
#include "mowbite_logic/reasons.h"
#include "mowbite_logic/recording_part.h"
#include "mowbite_logic/release_part.h"
#include "mowbite_logic/remote_part.h"
#include "mowbite_logic/standby_part.h"
#include "mowbite_logic/schedule_part.h"
#include "mowbite_logic/setup_part.h"
#include "mowbite_logic/unattended_part.h"
#include "mowbite_logic/undocking.h"
#include "mowbite_logic/undocking_part.h"

namespace mowbite_logic {

// Mower states and actions: IDLE, AREA_RECORDING (remote control and recording of areas), MANUAL_MOWING (remote
// control with the blade), driving to a pose, UNDOCKING, MOWING and PAUSED, DOCKING, emergency and sensors.
class LogicCore {
 public:
  explicit LogicCore(const LogicConfig& config);

  void OnHardwareStatus(const HardwareSnapshot& hw);
  // hw/status stopped coming.
  void OnHardwareTimeout();
  void OnPose(const PoseSnapshot& pose);
  // localization/pose stopped coming; events keep the last position.
  void OnPoseTimeout();
  // An RTK fixed position of the GNSS antenna (gps/absolute_pose). The course probe of undocking measures the way the
  // mower moves with these: the fused pose starts from the very heading of the station the probe checks.
  void OnGnssFix(double x, double y);
  // A position without RTK fixed (RoughFix), about once a second.
  void OnRoughFix(double x, double y, double accuracy);
  // The localization moved its estimate onto GPS again by distance_m, the event is at the new position.
  void OnPositionJump(double to_x, double to_y, double distance_m, bool after_outliers);
  // hw/wheel_odom, which the node passes only in AREA_RECORDING: vx (m/s, negative backwards) since the one before
  // gives the way the recorder tells reversing by. More than RecorderConfig::kWheelGap after it, a value that is no
  // number, or none for that long (OnTick), is a break of the driven track.
  void OnWheelOdom(double vx, double now_s);
  bool AreaRecording() const;
  // The command the action stands for, as its RPC without client; kUnknown for an action that is not the logic's.
  ActionResult OnAction(const std::string& action_id);
  // A command by its RPC name with its params (client among them). node_problem: what only the node knows against a
  // start (planner, follower, the last drive still stopping), taken after the logic's own reasons. The events of this
  // step carry client.
  CommandOutcome Command(const std::string& name, const json& params, const Reason& node_problem = Reason());
  // The answer to an accepted command: state and sub_state as robot_state has them now, then fields.
  json CommandAnswer(const json& fields = json::object()) const;
  // The data of a refusal: event (the group of the reason), the reason with its rating and fields, state, sub_state
  // and event_id when the refusal went out as that event too.
  json RefusalData(const std::string& group, const Reason& why, const std::string& event_id = "") const;
  // Recording starts and saves only while the map fits the datum in use, or is still empty and takes it.
  void OnMapStatus(MapDatum datum, const std::string& reason);
  // The answer of mowbite_map to a MapEdit a recording asked for.
  void OnMapEditResult(bool ok, const std::string& id, const std::string& code, const std::string& message);
  // Remote control reaches the wheels only while recording an area, like in OpenMower, and in MANUAL_MOWING. After an
  // emergency or a state change it waits for a zero command or a pause of kTeleopQuietS, so a held joystick does not
  // move the mower. now_s is a monotonic clock.
  std::optional<std::pair<double, double>> OnTeleop(double vx, double vz, double now_s);

  // hw/capabilities: whether the platform has a safety measurement (without one only remote control, no driving) and
  // whether its driver can stop charging (charge_stop; without it undocking leaves out that step).
  void OnCapabilities(bool safety_measured, bool charge_stop = true);
  // hw/capabilities: whether the driver lets the blade turn (blade_allowed). Without it, and until the driver said
  // so, mowing with mow_with_blade does not start (BLADE_NOT_RELEASED).
  void OnBladeAllowed(bool allowed);
  // Whether a way of the planner may begin with a drive-on (PlanTransit drive_on), which leaves a place the
  // body does not fit in without the usual room: not in an emergency, not while an object holds the mower, and not
  // while the lock stands. Every emergency locks, whatever its reason, also the restart hold and one the first report
  // of the driver brings; missing telemetry only once the driver had sent some, so a start alone locks nothing. The
  // lock ends kDriveOnFreeM m in a straight line from where base_link stood when the emergency ended, measured with
  // good positions only (the first one after it where there was none). A jump of the position moves that place to
  // the next good position.
  bool DriveOnAllowed() const;
  // drive_on of PlanTransit for the way home: the lane the mower stands on from the first pose ahead of it
  // (LaneAhead), empty unless DriveOnAllowed, the position is good and the plan of the lane is the one of the map as
  // it is. The lock stands anew where the circles of the bumper went for want of a way around them: nothing else keeps
  // a drive-on off what was hit.
  std::vector<JobPose> DriveOnPoses() const;
  const DriveOnLock& DriveOnLockNow() const {
    return drive_on_lock_;
  }
  // The lock the node kept in data_dir over a restart: it stands again, with its place (with_place) unless that is no
  // number or an emergency lasts.
  void RestoreDriveOnLock(bool with_place, double x, double y);
  // The tries of docking the node kept in data_dir (ParseDockingHistory), and the ring for it to write.
  void RestoreDockingHistory(const json& tries);
  const DockingHistory& DockingHistoryNow() const;
  // What docking learned at the station (data_dir/docking_learned.json), docking.learned and docking.learned_reset.
  void RestoreDockLearner(const json& saved);
  const DockLearner& DockLearnerNow() const;
  json DockingLearned() const;
  void ResetDockLearner();
  // A call of the app that changes something (any but reading): docking again after a lost contact waits for the
  // next stay on the station.
  void OnAppAction();
  // A stop on mowbite/stop found the mower at rest and latched nothing: like OnAppAction, and the mower no longer waits
  // to go on with the open job by itself.
  void OnRestStop();
  // sound/docking_tone: the tone of DOCKING plays now (a speaker the owner confirmed or one of the platform, a sound
  // for it, a volume, no quiet time); true counts for kDockingToneFor s of the hardware status.
  void OnDockingTone(bool plays);
  bool DockingTone() const;
  // The alarm (AlarmPart): the node keeps it in data_dir/alarm.json, restores it at the start and clears it on
  // alarm.clear of client (true when there was one).
  void RestoreAlarm(const json& saved);
  bool ClearAlarm(const std::string& client = "");
  // alarm.raise of a client at now_s (monotonic), with the signals it wants; false when it was taken already.
  bool RaiseAlarm(bool siren, bool light, bool photos, double now_s, const std::string& client = "");
  // The code of the alarm at the buttons, which the node holds: an event ALARM_SETTINGS (AlarmPart::TellCode).
  void TellAlarmCode(const std::string& what, double seconds, const std::string& client = "");
  // Whether the mower stands at rest: idle without anything on its way, or mowing paused.
  bool Rests() const;
  // alarm.pause for seconds, of a client at now_s (monotonic).
  void PauseAlarm(double seconds, double now_s, const std::string& client = "");
  // The saved settings of the alarm, at the start.
  void RestoreAlarmSettings(const json& settings);
  // alarm.settings.set of a client, with every field.
  void SetAlarmSettings(const json& settings, const std::string& client = "");
  // Whether the alarm is within the hours of its settings.
  void SetAlarmHours(bool within);
  const AlarmPart& Alarm() const {
    return alarm_;
  }
  // Why a drive cannot start now (BUSY, EMERGENCY, NO_SAFETY_MEASUREMENT, position), empty if it can.
  Reason DriveProblem() const;
  // Starts a drive to (x, y): empty if it may start, else why not (event DRIVE_REFUSED). Shown as IDLE with the sub
  // state DRIVING; the node plans the way and hands it to the follower.
  Reason StartDrive(double x, double y);
  // A drive refused by the node (map, planner or follower missing): event DRIVE_REFUSED.
  void RefuseDrive(const Reason& why);
  // The drive is over: arrived, and the reason (DONE, ALREADY_THERE or why not).
  void OnDriveEnded(bool arrived, const Reason& reason);
  bool Driving() const;
  // The commands of the follower reach the wheels only while driving, or mowing on a leg and not paused, and without
  // emergency; teleop only while recording. So safety/drive has one source at a time.
  bool FollowerActive() const;

  // The calibration drive (mowbite_calibration): IDLE with the sub state CALIBRATING. It starts only on
  // calibration.start, never by itself; the program drives on calibration/cmd_vel, which reaches the wheels only while
  // calibrating and without emergency (SOURCE_CALIBRATION), and never with the blade. It ends with one zero at an
  // emergency, without a pose or a safety measurement, on a low battery, on calibration.abort (the mower stays where
  // it is) and after CalibrationConfig::timeout without a sign of the program; jumps of the position do not end it.
  void OnCalibrationStatus(const CalibrationStatus& status, double now_s);
  // Every reason against a start now, the logic's first, then the program's (calibration.check); empty: it may start.
  std::vector<Reason> CalibrationProblems(double now_s) const;
  // The program's status while it counts, none without one.
  std::optional<CalibrationStatus> CalibrationStatusNow(double now_s) const;
  // calibration.start: empty when CALIBRATING began, else the first reason against it (also CALIBRATION_REFUSED).
  Reason StartCalibration(double now_s);
  // A start refused for a reason of the node: CALIBRATION_REFUSED. Kept for the tests and journals before
  // CalibrationStart; the node calls CalibrationStart.
  void RefuseCalibration(const Reason& why);
  // calibration.start with the client of the caller: refused for the first of problems (those of the core and the
  // node), else as StartCalibration. Accepted with the result {state: CALIBRATING}, else why and the data of a refused
  // command (event CALIBRATION_REFUSED, its reason and fields, state, sub_state, event_id).
  CommandOutcome CalibrationStart(const std::vector<Reason>& problems, const std::string& client, double now_s);
  // A sign of the program: the goal taken, or feedback, which also tells the phase (event CALIBRATION when it changes).
  void OnCalibrationSign(double now_s);
  void OnCalibrationFeedback(const std::string& phase, int index, double now_s);
  // The program ended the drive: CALIBRATED or CALIBRATION_FAILED, then IDLE.
  void OnCalibrationEnded(const CalibrationOutcome& outcome);
  // calibration.abort: true when a drive was running; it stops here without the program and the mower stays there.
  bool AbortCalibration(const Reason& why);
  // The watchdog of the program and the battery while it drives; true when the drive ended now.
  bool TickCalibration(double now_s);
  bool Calibrating() const;
  bool CalibrationActive() const;

  // A step of the setup program that moves the wheels (setup/motion of mowbite_setup): IDLE with the sub state SETUP.
  // It begins only from IDLE without a sub state, off the charging contacts, without emergency and without a hold; the
  // program drives on setup/cmd_vel, which reaches safety/drive only in SETUP and without emergency (SOURCE_SETUP). An
  // emergency does not end it (the step stops the wheels on purpose); it ends with one zero when setup/motion ends or
  // stays away kSetupSignTimeout s, on the charging contacts and with a hold. Empty when SETUP holds now, else why not.
  Reason OnSetupMotion(bool active, const std::string& step, double now_s);
  // The watchdog of setup/motion; true when SETUP ended now.
  bool TickSetup(double now_s);
  bool InSetup() const;
  bool SetupActive() const;

  // ALIGNING (AlignPart): mowing.start, docking.start and calibration.start without a heading drive straight ahead
  // first, on SOURCE_ALIGN while AlignDriving; the node runs the command again on AlignDone. Every 100 ms; true when it
  // ended now.
  bool TickAlign(double now_s);
  // The drive has begun: it waits for the sight ahead first.
  bool AlignDriving() const;
  // The refusal of a command of the user as its own path tells it (MOWING_REFUSED, DRIVE_REFUSED and the like).
  void RefuseCommand(const std::string& command, const Reason& why);
  // The blade the step of setup/motion asks for (SetupMotion BLADE_*): it turns in SETUP without a safety measurement,
  // otherwise under the conditions of BladeWanted; a refusal holds it off until the step asks for another blade.
  void OnSetupBlade(const std::string& step, int blade);
  // As OnSetupBlade, with input_hold_s (SetupMotion blade_input_hold_s): see SetupBladeHeld.
  void OnSetupBladeWithHold(const std::string& step, int blade, double input_hold_s);
  // The blade in SETUP on one lease that is not renewed (BLADE_ONCE).
  bool SetupBladeOnce() const;

  // The mow areas of the map and why mowing may not plan from it (empty if it may).
  void OnMowMap(std::vector<JobArea> areas, const Reason& problem);
  // The docking station of the map, none without one.
  void OnMapDock(const std::optional<DockPose>& dock);
  // Where base_link may end leaving the station and where docking begins: the active mow and navigation areas, outside
  // of the obstacles; problem: why the map gives none (MAP_*), empty if it does.
  void OnDrivableAreas(std::vector<Ring> drivable, std::vector<Ring> obstacles, const Reason& problem = Reason());
  // The inactive areas no way goes over (MowingPlanner::InactiveAreas), told before OnDrivableAreas, whose obstacles
  // leave them out.
  void OnInactiveAreas(std::vector<Ring> inactive);
  // The areas of BladeAreas (MowingPlanner::AreasOfBlade) and where the centre of the blade is, ahead of base_link and
  // to its left (blade_ahead and blade_offset of the dimensions), with SetTurningRadius.
  void OnBladeAreas(std::vector<Ring> mow, std::vector<Ring> nav, std::vector<Ring> unmowed);
  void SetBlade(double ahead, double offset);
  // The mower stands deeper than kInactiveDepth in one of them: first a way out of it, the blade off.
  bool OnInactive() const;
  // undock_distance of params.set.
  void SetUndockDistance(double distance);
  // The driver reports a debounced contact with the docking station.
  bool DockContact() const;
  // On the docking station mowing (mowing.start) and drives start only after the reference check (G24): the node sets
  // the heading of the ReferenceCheck with localization/set_heading and hands the answer to OnDockCheck. A drive to
  // (x, y) asks for its check here, after DriveProblem found nothing.
  void CheckDockBeforeDrive(double x, double y);
  bool DockCheckPending() const;
  // The answer of localization/set_heading: base_link with the heading of the station and its accuracy; ok false
  // without a recent fix or without an answer (message says which). Empty when the check passed and undocking
  // starts, else why mowing or the drive does not start, which also goes out as MOWING_REFUSED or DRIVE_REFUSED.
  Reason OnDockCheck(bool ok, double x, double y, float accuracy, const std::string& message);
  // The node cannot go on with the check that came back (planner or follower gone meanwhile): the start or the drive
  // is refused with why, as OnDockCheck refuses it.
  Reason RefuseDockCheck(const Reason& why);
  // A reference check for mowing is on its way.
  bool MowingDockCheck() const;
  // Monotonic s for the age of the poses of the dock marker, between the ticks.
  void AgeDockPose(double now_s);
  // The age of the obstacles/status between the ticks: called once it goes stale (ObstacleGoesStale).
  void AgeObstacles(double now_s);
  bool ObstacleGoesStale(double now_s) const {
    return obstacle_part_.GoesStale(now_s) || local_obstacles_.GoesStale(now_s);
  }
  // UNDOCKING: first charging off where the driver can stop it (ChargeOff, whose answer goes to OnChargeOff), then
  // the UndockPath to the follower, whose end goes to OnUndockEnded. After UNDOCKED mowing or the drive starts like
  // away from the station. Charging is allowed again (ChargeOn) when undocking ends otherwise, as the mower may still
  // stand on the contacts. The UndockOutcome tells the node how it ended. Docking uses ChargeOff, OnChargeOff and
  // ChargeOn the same way before it drives off the contacts.
  bool Undocking() const;
  bool UndockingForDrive() const;
  // The last undocking.start since the start of the logic. Once left, the core holds the mower for hold_s by itself;
  // the node writes that hold into its file.
  const std::optional<LeaveData>& Leave() const;
  void OnChargeOff(bool ok, const std::string& message);
  void OnUndockEnded(LegEnd end, const Reason& reason);
  // Stops undocking without UNDOCKING_FAILED, like undocking.abort (also logic/stop_drive for a drive).
  void AbortUndocking(const Reason& why);
  // DOCKING: back onto the station of the map after JOB_COMPLETE, mowing.abort or a reason of HomeWatch, or on
  // docking.start, where the platform has charging contacts (CanDock); else IDLE as before. Each but JOB_COMPLETE begins with
  // the event DOCKING and its reason. The node hands the leg of TakeDockingLeg to the follower,
  // once and when nothing else is on its way, and its end to OnDockingLegEnded. On the way onto the station the first
  // raw contact stops the mower (one zero command, G18); the debounced one, also at the end of a leg that failed,
  // starts the check of the charge (ChargeCheck), and only a confirmed charge ends in DOCKED. A leg that ends between
  // the two is judged once the contact is debounced, gone or 5 s old, the mower stands meanwhile. A failed try drives
  // out to the approach point, off the contacts with charging off first where the driver can stop it, then
  // DOCKING_RETRY or after docking_retry_count DOCKING_FAILED; the last try without a charge current
  // (NO_CHARGE_CURRENT) leaves the mower on the contacts, and a stable charge current there later still ends in DOCKED.
  // A bad position waits like mowing, at most gps_timeout, then DOCKING_FAILED NO_POSITION, NO_HEADING or
  // POSITION_ACCURACY. An emergency and docking.abort end it without DOCKING_FAILED. In IDLE on the contacts
  // CHARGING_LOST tells when the contact or the charge current goes away (ChargeConfig); the mower stays.
  // Where the planner gives no answer for the way to the point in front of the station (PlannerSilent as the reason
  // of the approach), the try takes the straight way (DockConfig::direct): free for the body in every heading, with
  // direct_margin and the accuracy of a good position to spare (CheckDirectRoute), it is the event DOCKING_DIRECT and
  // the leg kDirect, then the line as after the approach. Not free, or failed on the way, the try fails as
  // approach_failed with cause and direct_blocked; with the switch off only with cause.
  bool CanDock() const;
  bool Docking() const;
  // Why docking.start cannot start now, empty if it can: BUSY, NO_CHARGE_CONTACTS, ALREADY_THERE on the contacts,
  // EMERGENCY or NO_SAFETY_MEASUREMENT, the position, MAP_*, NO_DOCK, DOCK_UNREACHABLE.
  Reason DockingProblem() const;
  // docking.start: empty when DOCKING began, else why not (also as DRIVE_REFUSED).
  Reason StartDocking();
  std::optional<DockingLeg> TakeDockingLeg();
  void OnDockingLegEnded(LegEnd end, const Reason& reason);
  // docking.test (G43): docking by the dock marker alone, from where the mower stands in front of the station, without
  // map or position; offered only where the platform has a marker (MarkerSource). Refused like docking.start, and with
  // MARKER_UNAVAILABLE without a marker. DOCKING with the reason TEST, then every leg in the station frame
  // (FRAME_DOCK, SOURCE_DOCK): a sight first (MarkerWanted asks hw/dock_marker, localization/dock_pose good within
  // marker_wait, the direction from the marker itself), the start checked (on the line or at the approach point,
  // facing it, the straight way out ending on the line), out to the approach point, the line, the gate with the
  // pose of the marker and the scale of its way against the wheels, kClose up to marker_blind_distance, the blind
  // contact, the charge. The marker lost on the way: the mower stands; a good pose back within marker_wait s lets it
  // go on after gps_wait_time s of it; a try failed by the marker carries cause (MARKER_UNAVAILABLE, MARKER_NOT_SEEN,
  // MARKER_LOST) and detail. Without a good pose of the marker nothing drives: docking ends (DOCKING_FAILED).
  // DOCKED, DOCKING_RETRY and DOCKING_FAILED of a docking carry guide: marker or position.
  // With dock_guide prefer or require (Guided) docking.start and going home use the marker as well: the approach over
  // the areas ends at most marker_range in front of the station, from kMarkerRequestDistance m before that point
  // docking asks for the marker (with StartHint for the start of the estimate), and there each try chooses its
  // way: a sight as above, where the marker may come without a direction of its own. While the map has a good position
  // the station by the marker has to fit the recorded one, at the gate also its heading (MARKER_MISMATCH): else the
  // marker guides nothing more and docking ends where the mower stands, never by the position. Where the source cannot
  // measure, prefer docks this try by the position (DOCKING_WITHOUT_MARKER), require fails it. A try by the marker that
  // failed drives out in the station frame, else in the map with a good position, else docking ends.
  bool MarkerSource() const;
  bool Guided() const;
  bool MarkerWanted() const;
  // base_link in the station frame by the map and the recorded station, for the start of the estimate without the
  // direction of the marker: while docking asks for the marker, not in docking.test (DockStartHint).
  std::optional<DockStartHint> StartHint() const;
  // The follower drives a leg in the station frame now: its commands go out as SOURCE_DOCK.
  bool DockFollowerActive() const;
  // The platform may leave the station by the wheels (undock_wheel_noise).
  bool UndocksByWheels() const {
    return config_.undock.by_wheels;
  }
  // localization/dock_pose goes to OnDockPose: for docking by the marker, or undocking by the wheels.
  bool DockPoseWanted() const;
  // The reference check on its way is the one outside of the station; its answer goes to OnDockCheck as well.
  bool ChecksOutside() const;
  // The answer to StartDockPose.
  void OnDockPoseStarted(bool ok, const std::string& message);
  // hw/dock_marker, which the node passes only while MarkerWanted, and localization/dock_pose while DockPoseWanted.
  void OnDockMarker(const DockMarkerSample& sample);
  void OnDockPose(const DockPoseSample& pose);
  // docking_approach_distance and docking_retry_count of params.set, for the next docking.
  void SetDockingSettings(double approach_distance, int retry_count);
  // docking_learning of params.set.
  void SetDockingLearning(bool learning);
  // m from base_link to the farthest point of the body (Geometry::TurningRadius), once the dimensions are loaded and
  // after every change; until then no straight way counts as free.
  void SetTurningRadius(double radius);
  // robot_width (m), with SetTurningRadius: the body for the circles of the bumper.
  void SetBodyWidth(double width);
  // m the antenna adds to the circle of the alignment (mowbite_msgs::AlignBeyond), with SetTurningRadius.
  void SetAlignBeyond(double beyond);
  // Where the charging contacts are (dock_contact_x of the dimensions), with SetTurningRadius; until then the value of
  // the platform. Another side only without a docking station in the map (StationKeepsSide).
  void SetDockContactX(double x);
  // rain_mode, rain_check_seconds and the temperatures of the blade motor of params.set, for the next run.
  void SetHomeSettings(int rain_mode, double rain_check_seconds, double motor_hot_temperature,
                       double motor_cold_temperature);
  // dock_at_sunset of params.set: a run goes home at the first sunset after its start or after the user resumed it.
  // At once in a run: off drops its deadline, on reckons the first sunset from now.
  void SetSunsetSettings(bool dock_at_sunset);
  // time/clock: whether the wall clock is safe, why not, and wall minus monotonic s when it came.
  void OnClock(bool safe, const std::string& reason, double unix_minus_mono_s);
  // gps/datum, the datum in use (deg): where the sun is reckoned.
  void OnDatum(double latitude, double longitude);
  // The checkpoint read at the start.
  void RestoreJob(const JobProgress& progress);
  // A plan of the schedule starts (S1, S3, S7): empty when its announcement began, else why not. INVALID (no event)
  // for a list the logic does not take; any other refusal is MOWING_REFUSED with source schedule. Checked in this
  // order: busy, hold, on the contacts (NOT_DOCKED), the clock (CLOCK_UNSAFE), the start problems of the areas left,
  // without dark_allowed the sun (NO_POSITION without datum, DARK), then node_problem. kAnnounceS later (OnTick) the
  // checks run again, then the reference check and undocking as for mowing.start. An emergency, a hold, leaving the
  // contacts and any command to the logic cancel the announcement (SCHEDULE_START_CANCELED); the command then runs.
  // logic/run (RunChanged) follows the run until the mower is idle again; nothing of it is kept over a restart (S5).
  Reason StartRun(const ScheduleRun& run, const Reason& node_problem, double now_s);
  // The schedule pauses areas of its run run_id while it mows, empty for all: empty when taken, else why not. The
  // current area among them is skipped (AREA_SKIPPED SCHEDULE); with none left the run ends with SCHEDULE pause and
  // the job stays open, going home as for a reason of HomeWatch, else idle where it is.
  Reason DropTasks(const std::string& run_id, const std::vector<std::string>& area_ids);
  // The angle of the lanes the open job asks of the planner (the one of the plan that began it), none without.
  std::optional<double> PlanAngle() const;
  // auto_continue and rain_delay_minutes of params.set (ContinuePart, G99).
  void SetContinueSettings(bool on, double rain_delay_s);
  void SetScheduleReleased(bool released);
  bool ScheduleReleased() const {
    return continue_.released();
  }
  // The open job goes on by itself now: the node calls ContinueRun with node_problem as for StartRun, which begins
  // the announcement (CONTINUE_START) or tries again later. Then as for a start of the schedule.
  bool ContinueDue(double now_s) const;
  void ContinueRun(const Reason& node_problem, double now_s);
  // A button of the mower was pressed or a command came: someone is there (UnattendedPart, G100); a command from away
  // that is announced does not begin.
  void OnTouched();
  // A command over rpc/remote: as Command, but one that sets a standing mower going is announced for kAnnounceS first
  // (REMOTE_START, announced_s in the result; AlignDone after it), and emergency.reset is refused with HOME_ONLY once
  // STOP or a lift was in the emergency (RemotePart, G101 and G102).
  CommandOutcome RemoteCommand(const std::string& name, const json& params, const Reason& node_problem);
  // The standby of the platform while the mower only stands (StandbyPart): the setting, standby of hw/capabilities,
  // hw/standby, whether someone watches a camera, and that someone uses the app. StandbyAsked goes out on
  // hw/standby_request.
  void SetStandby(bool on);
  void OnStandbyOffered(bool offered);
  void OnStandbyState(bool resting);
  void OnWatched(bool watched);
  void OnSomeone();
  bool StandbyAsked() const;
  // undocking.start with away: the host asks on the spot for someone who is not there.
  static bool FromAway(const std::string& name, const json& params);
  // Whether the emergency at the end before was one to release only at home; told before the first report.
  void RestoreHomeOnly(bool home_only);
  // The mower goes home by itself now: the node calls UnattendedHome with node_problem as for docking.start, which
  // begins the announcement (HOME_START), after it the drive, or tries again later.
  bool UnattendedDue(double now_s) const;
  void UnattendedHome(const Reason& node_problem, double now_s);
  // Why mowing of these areas (none for all) cannot start now, empty if it can; without need_heading as if aligned.
  Reason StartProblem(const std::vector<std::string>& tasks = {}, bool need_heading = true) const;
  // A start refused by the node (planner or follower missing): event MOWING_REFUSED.
  void RefuseStart(const Reason& why);
  // emergency.reset did not release: EMERGENCY_RESET_REFUSED with the reason of the driver, of S2 or of the node;
  // returns the id of the event.
  std::string RefuseReset(const Reason& why);
  const ReleaseOutcome& LastReleaseOutcome() const {
    return release_.release_outcome();
  }
  // The restart hold (G35): while it stands the logic counts as in emergency with UNEXPECTED_RESTART, so nothing that
  // drives or mows starts, whatever the driver reports. The node sets it at the start and clears it on emergency.reset
  // once the file is gone.
  void SetRestartHold(bool held);
  bool RestartHeld() const {
    return restart_hold_;
  }
  // The event UNEXPECTED_RESTART, rated by cause and hold.
  void ReportRestart(const RestartReport& report);
  // The job of mowing, finished or not; empty without one.
  const std::string& JobId() const;
  // The id of the area the job mows now, empty outside of mowing.
  std::string MowingAreaId() const;
  // The safety node released after emergency.reset or STOP (now_s monotonic): the end of the emergency that follows
  // within kReleaseSourceS carries the source, rpc with the client of the command or button. Without that end the
  // tick after kReleaseSourceS refuses it with STILL_ACTIVE and the bits that stay.
  void OnReleaseAnswered(double now_s);
  // STOP was let go after the gesture of the driver (hw/button LONG): true in an emergency, which the node then
  // releases like emergency.reset with source button; false outside of one.
  bool OnStopRelease();
  // The command a button of the mower stands for now, empty for none: HOME short goes home, START held starts or
  // continues, START short pauses mowing, POWER held stops what drives before the power goes; in MANUAL_MOWING
  // START short and POWER held take the blade back. Nothing in SETUP or in an emergency, only START held while
  // charging. The node runs it like one from the app, client kButtonClient.
  std::string ButtonCommand(Button button, Press press) const;
  // robot.geometry.set changed the dimensions: event GEOMETRY_CHANGED with the keys that are other now and the keys of
  // the body below the platform's value; with the latter it is a warning with the reason BELOW_DEFAULT, else info. It
  // stops nothing, so it has no resume. With parts of SetShapeOutside it is a warning as well and names them in
  // outside_shape, with the reason SHAPE_OUTSIDE unless BELOW_DEFAULT counts.
  void GeometryChanged(const std::vector<std::string>& changed, const std::vector<std::string>& below_default,
                       int version);
  // The parts of robot_shape the body leaves out since the last robot.geometry.set, as the JSON list
  // [{"part", "by"}] (by in m); "[]" for none.
  void SetShapeOutside(const std::string& parts);
  // The saved dimensions cannot be read and the platform's hold in their place: event GEOMETRY_CHANGED with the reason
  // GEOMETRY_LOST, and MowProblem refuses with it until they are saved again (empty).
  void SetGeometryLost(const std::string& why);
  bool GeometryLost() const {
    return geometry_lost_;
  }
  // map/set_recorded_body failed after robot.geometry.set changed the body: event RECORDED_BODY_KEPT, the areas
  // recorded here keep the old body. areas: how many carry the id of this installation, below 0 when not known.
  void RecordedBodyKept(int areas, const std::string& code, const std::string& message);
  bool Mowing() const;
  // MANUAL_MOWING (ManualPart): manual_mowing.start enters it from IDLE without a sub state, without emergency and
  // hold, also on the docking station; manual_mowing.stop and every other way out end the blade first. While in it
  // nothing starts that drives by itself, mowing.pause and mowing.abort take the blade back and drive nothing. Every
  // 100 ms: the deadlines of the blade; true when it went off now.
  bool TickManual(double now_s);
  // The platform offers manual_mowing.* (manual_mowing of the logic).
  bool ManualOffered() const {
    return config_.manual_mowing;
  }
  // IDLE without a drive: no recording, no job (also paused). Settings change only then.
  bool Idle() const;
  // The hold of an update (system.hold), until in unix s, 0 for none. While it or the hold the driver reports in
  // hw/status lasts, nothing starts the wheels or the blade: mowing.start, continue, recording.start, drives and
  // docking.start are refused with the reason HOLD.
  void SetHold(int64_t until);
  // The firmware hold (mowbite_hold/firmware.h): refuses the same with FIRMWARE_LOCKED, which waits for the owner.
  void SetFirmwareHold(bool held);
  // until of the logic's own hold, 0 without one.
  int64_t HoldUntil() const {
    return hold_until_;
  }
  bool Held() const;
  // A job began and is not finished: mowing.reset_job would discard it.
  bool JobOpen() const {
    return mowing_.job().Unfinished();
  }
  // FIRMWARE_LOCKED under the firmware hold; HOLD while held, with until when the logic holds; else
  // STORAGE_NOT_WRITABLE while a file of the restart hold cannot be written; else empty. mowing.continue checks only
  // the hold: PAUSED holds on the disk already.
  Reason HoldProblem() const;
  // The note of a way back of the data (data_rollback.json, null without one): with confirm true nothing mows by itself,
  // refused with DATA_ROLLBACK, until the user confirmed the map (null again). Event DATA_ROLLBACK restored with the
  // note at the start, confirmed when it goes.
  void SetDataRollback(const json& note);
  bool DataRollbackOpen() const {
    return data_rollback_.is_object() && data_rollback_.contains("confirm") && data_rollback_["confirm"] == true;
  }
  const json& DataRollback() const {
    return data_rollback_;
  }
  // An update took a setting to its new default, or the user knows of it now (confirmed): event SETTING_CHANGED with
  // what the notice of NewDefaults says.
  void TellSetting(const json& notice, bool confirmed);
  // The file in data_dir of the restart hold (os-session.json, restart-hold.json) that the node cannot write, empty
  // once it can again. While one cannot, every start from IDLE is refused with STORAGE_NOT_WRITABLE; the event STORAGE
  // tells it once each time it begins.
  void SetUnwritableFile(const std::string& file);
  // The record of a start from IDLE did not reach the disk (G35), and the node carried out nothing of the start: the
  // start ends at once with the refusal of its kind and STORAGE_NOT_WRITABLE, and the mower is IDLE again.
  void AbandonStart(const std::string& file);
  // A hold is granted only in IDLE with nothing on its way, not even the reference check on the docking station.
  bool HoldAllowed() const;
  // GPS settings of params.set for the position, the recording, and mowing or docking on after a bad position.
  void SetGpsSettings(double max_position_accuracy, double gps_wait_time, double gps_timeout);
  // Called whenever the node has nothing on its way for the job; the step it returns is on its way until its result
  // comes back. now_s is a monotonic clock.
  JobStep NextJobStep(double now_s);
  // The plan of the area asked for by kPlan, or why there is none: PLANNING_FAILED with the answer of the planner,
  // PLANNER_TIMEOUT or PLANNER_MISSING without one.
  void OnJobPlanned(std::vector<JobPath> paths, const std::string& fingerprint);
  void OnJobPlanFailed(const Reason& why);
  // The follower got to this pose of the path of kFollow.
  void OnJobProgress(size_t index);
  // The approach or path ended; index is the pose of the path it got to (kFollow only), reason why it ended. An
  // approach or a plan the planner gave no answer for (PlannerSilent) is asked for again, up to kPlannerRetries times
  // in a row and never after a plan that timed out. Then the job ends, kept for the next start, and the mower goes
  // home with that reason at the event DOCKING; without a way home, or in a pause that waits for the user, mowing
  // pauses as for a failed approach or plan.
  // After a skip an approach that ended with kNoWay does not pause while the mower stands on the path it left and
  // poses of it are left: the next step is kSkippedPath, a piece of that path with the blade off, and after it the
  // approach is asked for again. For kSkippedPath index is the pose of that path the mower got to.
  // An approach no way was found for goes on where the mower stands on the path, else to other poses of it (WaysOn),
  // the blade off up to the pose the job stands at or the poses between left out (PIECE_LEFT_OUT with NO_WAY), before
  // the job pauses.
  void OnLegEnded(LegEnd end, size_t index, const Reason& reason);
  // The cut of the plan asked for by kCut (obstacle_mode avoid). From a hold of objects alone: with pieces the circles
  // count, the hold ends and the next leg is a detour within the area with the blade on (kDetour), then the pieces
  // are mowed and poses in or behind the circles left out; without, or with an error but one SEARCH_LIMIT asked
  // again, the mower waits like with obstacle_mode stop. After the circles changed it cuts the plan anew; with an
  // error the circles go.
  void OnCutAnswer(const CutAnswer& answer);
  // The ways to get unstuck asked for by kStuckWays: the leg to get free along the one for the try at the place (back
  // as kBack, an arc ahead as kEscape with an approach back to the path after it), or without one the pause of the
  // stuck path with escape_result none.
  void OnStuckWays(const StuckWaysAnswer& answer);
  // obstacle_mode avoid while the follower drives a path of the job (MowingPart::NextAheadStep): the steps kAheadWay,
  // kFollowOn and kCut beside the leg on its way, so that the mower goes around objects without a stop. AheadDue tells
  // whether there is one, without a trace in the journal.
  bool AheadDue(double now_s, bool cut_free) const;
  JobStep NextAheadStep(double now_s, bool cut_free);
  void OnAheadWay(const AheadWayAnswer& answer);
  void OnAroundStage(AroundStage stage);
  // The mower stands until the cut asked for by kCut comes.
  bool WaitsForCut() const;
  // back of the feedback of the follower (ask_back): MowingPart::OnTurnBack.
  void OnTurnBack(bool back);
  // The mower stands in a turn on the spot for a fresh fix longer than follower_timeout: MowingPart::OnTurnWaits.
  void OnTurnWaits(bool waits);
  bool TurnWaits() const {
    return mowing_.TurnWaits();
  }
  // The node waits longer than follower_timeout for the way of an approach or a detour, the mower standing.
  void OnWayLate();
  // Timers of the job: GPS back, going home (HomeWatch), checkpoint period. While mowing and not waiting for the user
  // the first reason that holds sends the mower home with the event DOCKING; without a way home only the battery
  // ends mowing (BATTERY_LOW, IDLE). A pause that waits for the user (manual, emergency, fault) never goes home: there
  // only the battery ends it the same way.
  void OnTick(double now_s);
  // Whether the blade should turn now: in MANUAL_MOWING on a token of blade_on with the gate of ManualPart open;
  // mowing, not paused, a mow segment (or spinning up for one, or between legs and
  // on an approach within the area after one), mow_with_blade, a safety measurement, telemetry and not on the dock; or in SETUP as
  // the setup program asks, without emergency, with telemetry and not on the dock. The node keeps the lease of hw/blade alive only while it is.
  bool BladeWanted() const;
  // In SETUP, for a step with a hold (a measurement with the blade off the mower): within input_hold_s of the start of
  // an emergency of only the inputs of the board (STOP, LIFT, COLLISION, the latch), with telemetry and off the
  // station, the blade order already sent stays, so that the board alone has to stop the blade. It never switches the
  // blade on; once another reason came the emergency holds nothing until it is gone.
  bool SetupBladeHeld(double now_s) const;
  // hw/blade refused while the blade was wanted: mowing pauses, with reason bits of the answer as for that emergency;
  // in SETUP the blade stays off for the step, which sees it.
  void OnBladeRefused(const std::string& message, int emergency_reason = 0);
  // obstacles/status of mowbite_obstacles (ObstaclePart): with obstacle_mode stop MOWING pauses with the reason
  // OBSTACLE and a leg of DOCKING towards the station waits while a thing lies in the stop zone; both go on by
  // themselves once the zone is seen free, and no leg of either starts meanwhile. now_s is a monotonic clock.
  void OnObstacleStatus(const ObstacleSample& sample, double now_s);
  // obstacles/local_status: what lies around the mower while the heading is not known, for the alignment and for the
  // way off a station by the wheels.
  void OnLocalObstacles(const ObstacleSample& sample, double now_s);
  // obstacle_mode, and obstacle_mode_max of hw/capabilities.
  void SetObstacleMode(int setting, int mode_max);
  // logic/drive_gate for paths with gate: go while no obstacle holds the mower and it does not wait at the edge
  // (MowingPart::WaitsAtEdge), slow for a person or animal ahead, sensors ahead without sight
  // (ObstaclePart::BlindSlow), objects in the way that nothing is kept out of yet (MowingPart::AheadSlow) or a blade
  // that labours in dense grass (BladeLoad).
  bool GateGo() const;
  bool GateSlow() const;
  // back and on of logic/drive_gate: MowingPart::TurnBackGo, TurnOnGo.
  bool TurningBack() const {
    return mowing_.TurningBack();
  }
  bool GateBack() const;
  bool GateOn() const;
  // A path given to the follower now has to follow logic/drive_gate: a leg of MOWING (also MowingPart::WaitsAtEdge), or
  // the hold is armed and it is a drive to a point, the way out of UNDOCKING (persons and animals only) or a leg of DOCKING
  // (DockingPart::ObstacleLegNow). A hold in CALIBRATING ends the drive.
  bool GateWanted() const;
  // The first of obstacle_watch_sources of hw/capabilities, empty without one.
  void SetObstacleWatch(const std::string& source);
  const std::string& ObstacleWatch() const {
    return obstacle_part_.watch();
  }
  // hw/rear_watch_request is due: DockingPart::WatchWanted, backing out of where a path got stuck, or outside of a
  // station the mower may have to go back onto by the wheels.
  bool WatchWanted() const;
  // The circles the mower keeps out of (obstacle_mode avoid while mowing, the ones of the bumper on every way in the
  // map): temporary obstacles of the planner and obstacles of the follower's geofence. m/s at most on a detour around
  // them.
  const std::vector<AvoidCircle>& Circles() const {
    return obstacle_part_.circles();
  }
  double AvoidSpeed() const {
    return config_.obstacle.avoid_speed;
  }
  // Getting free of where a path got stuck: m, m/s, and s it may stand while driven (as undocking, G41).
  double BackDistance() const {
    return config_.stuck.back_distance;
  }
  double BackSpeed() const {
    return config_.stuck.back_speed;
  }
  double BackStallTime() const {
    return config_.undock.stall_time;
  }

  RobotStateData RobotState() const;
  // What the mower announces now and how long still; nothing without.
  std::optional<AnnouncedData> Announced() const;
  std::vector<Action> Actions() const;
  std::vector<SensorDefinition> Sensors() const;
  std::vector<SensorReading> Readings() const;

  // Everything the node has to do since the last call, oldest first; a checkpoint with the progress now. The next step
  // of the job (NextJobStep), of docking (TakeDockingLeg) and the overlay stay queries.
  std::vector<Effect> TakeEffects();
  bool Emergency() const;
  // The lines of map_overlay/json, none outside of AREA_RECORDING.
  json MapOverlay() const;
  bool TakeOverlayChanged();
  const AreaRecorder& recorder() const {
    return recording_.recorder();
  }

 private:
  // Whether the command ends the wait to go on with the job: at rest a pause, an abort or going home, on the way home
  // an abort, which leaves the way home as it is.
  bool EndsWait(const std::string& name) const;
  // A refused command: why, and the data of RefusalData with the group of the refusal event since events_before
  // (EventCount before the command), else COMMAND_REFUSED for its reasons, else command_group.
  void Refuse(CommandOutcome* out, const Reason& why, std::ptrdiff_t events_before,
              const std::string& command_group) const;
  std::ptrdiff_t EventCount() const;
  // The only way of the parts into the core.
  friend class CoreFacts;
  friend class CoreAccess;

  void SetState(State state);
  // The command after its params were checked: empty when accepted, else why not; extra fields of the answer go to
  // out->result.
  Reason RunCommand(const mowbite_api::Command& command, const json& params, const Reason& node_problem,
                    CommandOutcome* out);
  Reason RecordingCommand(const mowbite_api::Command& command, const json& params, CommandOutcome* out);
  // WRONG_STATE with state and sub_state of robot_state.
  Reason WrongState() const;
  // mowing.start and docking.start that only lack the heading: ALIGNING instead, or the refusal of why not;
  // mowing.abort and docking.abort end ALIGNING. True when out holds the answer.
  bool AlignInstead(const std::string& name, const json& params, const StartRequest& start,
                    const Reason& node_problem, std::ptrdiff_t events_before, CommandOutcome* out);
  // Against an alignment now: its room, then what holds the mower as for a start of mowing that leads forwards
  // (things out of view are let go).
  Reason AlignProblem();
  // Returns the id of the event.
  std::string AddEvent(const std::string& type, json details);
  // 32 letters and digits from id_seed: the ids of jobs, sessions and events.
  std::string NewId();
  // report: called for a report of the driver or its absence, whose first one only sets the state.
  void UpdateEmergency(bool report = true);
  int EmergencyReason() const;
  static const char* StateName(State state);
  std::string CurrentStateName() const;
  // Each empty if nothing stands in the way: BUSY; EMERGENCY, NO_SAFETY_MEASUREMENT or STANDBY; NO_POSITION,
  // POSITION_ACCURACY or NO_HEADING (on the docking station the stricter accuracy of the reference check and no
  // heading); NO_DOCK or DOCK_UNREACHABLE; what else keeps mowing or a drive from starting, busy or not.
  Reason Busy() const;
  // BUSY while the mower wakes from standby, for what starts a drive and does not wait for it (RemotePart::Announce).
  Reason WakingProblem() const;
  void WatchStandby(double now_s);
  CommandOutcome Ask(const std::string& name, const json& params, const Reason& node_problem, bool away);
  CommandOutcome RunAsked(const std::string& name, const json& params, const Reason& node_problem);
  Reason Unsafe() const;
  Reason AccuracyReason(float accuracy, double limit) const;
  Reason PositionProblem(bool need_heading = true) const;
  // The same without a way out by the wheels.
  Reason PositionLacks(bool need_heading) const;
  Reason DockPositionProblem() const;
  // Docking goes by the dock marker (dock_guide), without RTK fixed.
  bool DocksWithoutFix() const;
  // The last try to dock ended on the station, as the map still has it.
  bool DockedLast() const;
  Reason DockProblem() const;
  // The battery empty or hot, or the blade motor at motor_limit (°C) or more: the blade does not start.
  Reason LimitsProblem(double motor_limit) const;
  // Of these areas, none for all.
  Reason MowProblem(const std::vector<std::string>& tasks, bool need_heading = true) const;
  Reason MoveProblem() const;
  // DOCK_UNREACHABLE when the way out from base_link at (x, y) on the station ends outside of the drivable areas.
  Reason UndockEndProblem(double x, double y, double at_most) const;
  // The way out from (x, y): undock_distance, shortened in steps of kUndockStep where its end would lie outside of the
  // drivable areas, down to kUndockShortest (or undock_distance below it), and at_most m; none where no end fits.
  std::optional<double> UndockDistance(double x, double y, double at_most) const;
  // DOCK_UNREACHABLE when the line onto the station begins outside of the drivable areas.
  Reason ApproachProblem() const;
  double DockAccuracyLimit() const {
    return mowbite_logic::DockAccuracyLimit(config_);
  }
  // The heading of the mower on the docking station.
  double DockedHeading() const;
  // The contacts lie behind base_link: the mower backs onto the station and leaves it forwards.
  bool ContactsBack() const;
  // On the station with the contacts at the back: the way out leads forwards.
  bool LeavesForwards() const;
  // "straight ahead" or "straight back": the way off the station, for the messages.
  const char* LeaveWords() const;
  void BeginDockCheck(DockCheck purpose);
  // Why the numbers of a command are out of their range, empty when they are not; field is the one at fault.
  static std::string RangeProblem(const std::string& name, const json& params, std::string* field);
  void BeginDrive(double x, double y);
  void StopUndocking(const std::optional<Reason>& failure, const Reason& why);
  void EndUndocking(const std::optional<Reason>& failure, const Reason& why);
  // After JOB_COMPLETE, mowing.abort and a reason to go home: DOCKING where the platform docks and the map has a
  // station, else IDLE. why: the reason of the event DOCKING, none after JOB_COMPLETE.
  void GoHome(const Reason& why = Reason());
  // Whether mowing can go home from here: a station the platform docks onto, a way to it, safe, not on it already.
  bool HomeReachable() const;
  HomeConfig HomeRules() const;
  // The rules of HomeWatch with the hardware now, in mowing by itself and by hand.
  void SampleHome(double now_s);
  // Samples the rules of going home while mowing, sets the deadline of the sunset and acts on the reasons that hold.
  void WatchHome(double now_s);
  // What the reasons to stop mowing do (question 47 iii); they are those of HomeWatch in its order, then dark (empty
  // when the sunset is not due). With a way home and no pause that waits for the user: home with the first. Else a
  // reason of the battery ends the run. Else a run without a pause pauses with the first and waits for the user (G11).
  void ActOnHome(const Reason& dark);
  // mowing.continue: rain or heat of HomeWatch that still holds while there is no way home.
  Reason ContinueProblem() const;
  // The user resumed: a new deadline of the sunset, and the reasons without dark act at once.
  void ResumedByUser();
  // The deadline of the sunset of this run in monotonic s, when it is empty and the switch is on.
  void TrySunset(double now_s);
  Reason DarkWhy(double now_s) const;
  // The reason of the event DOCKING for a rule of HomeWatch.
  Reason HomeWhy(HomeReason reason) const;
  // BATTERY_LOW for it, once in a stand the mower may go home from by itself; ends: its run ends with it.
  void TellBatteryLow(HomeReason reason, bool ends);
  // The battery ends the run where it cannot go home: BATTERY_LOW with the limit it fell below, IDLE.
  void BatteryEndsMowing(HomeReason reason);
  void BeginDocking();
  Reason StartDockingTest(const Reason& node_problem, int runs);
  void WatchMarkerNear();
  void OnDockingContact();
  // Only while the way out waits for charging off; OnChargeOff checks it.
  void DockingChargeOff(bool ok, const std::string& message);
  void WatchCharge();
  void CountDockingFailure(Reason why, bool last = false);
  void WaitForDockingGps();
  void TickDocking(double now_s);
  void CancelDockingLeg(const Reason& why);
  void EndDocking(const Reason& why);
  // The start problems of the areas of the request that are not passed over; NO_MOWING_AREA when none is left.
  Reason RequestMowProblem(const StartRequest& request) const;
  // Why a start of the schedule cannot go now (StartRun without node_problem), empty if it can.
  Reason ScheduleProblem(const StartRequest& request, const ScheduleRun& run, double now_s) const;
  // Why the list of a start of the schedule is not taken, empty if it is.
  std::string InvalidRun(const ScheduleRun& run) const;
  // The announcement ran out: checked again, then the reference check, or the refusal ends the run.
  void EndAnnouncement(double now_s);
  // A start refused after its announcement or its reference check: MOWING_REFUSED, or the wait to go on tries later.
  void RefuseMowing(const Reason& why);
  // The run that goes on with the open job after a way home from it.
  ScheduleRun ContinuedRun() const;
  void WatchAnnouncement();
  // OBSTACLE_STATUS_MISSING once per loss of obstacles/status in a job, ok again once it comes; the sensor
  // os_obstacle_sight STATUS_MISSING meanwhile, also outside a job.
  void WatchObstacleStatus(double now_s);
  void CommandCancels();
  void SetRunPhase(RunPhase phase);
  void RunEnds(const std::string& code, const std::string& detail = "");
  void FinishRun();
  // Whether a run goes home at sunset: one of the schedule unless it may mow in the dark without until_sunset, one by
  // hand with dock_at_sunset.
  bool SunsetWanted() const;
  // AREA_SKIPPED SCHEDULE for the areas the job passed over.
  void AreasPassedOver(const std::vector<JobArea>& areas);
  // AREA_SKIPPED with why for one area.
  void AreaSkipped(const JobArea& area, const Reason& why);
  // The first deadline of the run that is due: the sunset, then the end of the plan; empty when none is.
  Reason DeadlineDue(double now_s);
  // manual_mowing.* and what mowing.pause and mowing.abort do in MANUAL_MOWING.
  Reason ManualCommand(const std::string& name, const json& params, CommandOutcome* out);
  // The gate of the blade in MANUAL_MOWING now: ManualPart::BladeGate, then what sends mowing home but for the rain.
  Reason ManualGate() const;
  // After a change of what the gate reads: the blade off when it closed.
  void WatchManual();
  // Continues the open job, or begins the one mowing.start asked for.
  void StartMowing();
  void Pause(int why, const Reason& reason);
  // By the wheels without a heading in the map: obstacles/local_status holds the mower instead of obstacles/status,
  // which then knows no place of anything, as long as it comes.
  bool LocalObstaclesCount() const;
  // A status that holds the mower; note: its tracks go into the list of obstacles.
  void TakeObstacles(const ObstacleSample& sample, double now_s, bool note);
  // The hold of ObstaclePart on MOWING (kPauseObstacle) and DOCKING; notes for obstacles/action.
  void ApplyObstacleHold();
  // An obstacle holds a drive to a point or the way off the station for two minutes: it ends, told with the obstacle.
  // Mowing pauses and docking waits instead.
  void WatchHeldWay(double now_s);
  // Every hw/status: the speed of the blade while it is to run.
  void WatchBladeLoad();
  // Tells when the obstacle part made the mower slow for blind sensors ahead or ended it; before: BlindSlow before.
  void TellBlindSlow(bool before);
  // The tick of the obstacle part, telling of it.
  void TickObstacles(double now_s);
  // The mower drives by itself now: a leg of the job or of docking towards the station.
  bool ObstacleDriving() const;
  // The mower drives by itself over the map: a leg of the job, of docking in the map, or drive_to.
  bool BumpDriving() const;
  // A hit of the bumper within kBumpDroveS of such a drive is noted for its circle (ObstaclePart::OnBump).
  void OnBumped(double now_s);
  // The circle of a hit once the mower stands: OBSTACLE_BUMPED, and the job cuts its plan by it.
  void SettleBump(double now_s);
  // The circles of the bumper go, with a line why: whether there were any.
  bool ForgetBumped(const std::string& why);
  // No way with them: they go, and the drive-on is locked from here as nothing keeps it off what was hit any more.
  void GiveUpBumped();
  // Stops a drive or a leg on its way; a drive ends with the first reason given.
  void CancelDrive(const Reason& reason);
  void Unpause(int why);
  void ApplySkips();
  bool LegDrives() const;
  // Ends the job: finished (JOB_COMPLETE) or not (it goes on from the checkpoint next time); home: docking after it,
  // with why as the reason of the event DOCKING.
  void EndJob(bool finished, bool home, const Reason& why = Reason());
  bool PoseGood() const;
  // PoseGood and not from RTK float: what a drive that waited for the position starts again with.
  bool PoseFixed() const;
  // The lock of the drive-on after every change of the emergency and of the pose.
  void WatchDriveOn();
  // The lock stands from where the mower is now.
  void LockDriveOn();
  void CheckpointNow();
  // STORAGE_NOT_WRITABLE with the file while one cannot be written, else empty.
  Reason StorageProblem() const;
  // The effects of one type in effects_: whether one waits; a flag added once or every one removed; the waiting one
  // replaced; every one removed.
  template <typename T>
  bool Pending() const;
  template <typename T>
  void SetDue(bool due);
  template <typename T>
  void Replace(T value);
  template <typename T>
  void Drop();
  void Notify(std::string line);

  LogicConfig config_;
  std::mt19937_64 ids_;
  HardwareSnapshot hw_;
  State state_ = State::kIdle;
  bool emergency_ = false;
  // Without telemetry the mower counts as stopped until the driver reports.
  int reason_ = kEmergencyTimeoutInputs;
  // OpenMower logs the first reason as a change from none.
  int logged_reason_ = 0;
  // Start (hw time) of an emergency of only inputs of the board, -1 without emergency, -2 once another reason came.
  double input_emergency_since_ = -1;
  std::optional<PoseSnapshot> pose_;
  std::optional<RoughFix> rough_fix_;
  double last_x_ = 0;
  double last_y_ = 0;
  bool hw_seen_ = false;
  // Monotonic s of the last report of the hardware while BumpDriving.
  std::optional<double> bump_drove_at_;
  bool restart_hold_ = false;
  // The file of SetUnwritableFile.
  std::string unwritable_file_;
  bool safety_measured_ = false;
  bool blade_allowed_ = false;
  // The driver sent telemetry once since the start.
  bool telemetry_seen_ = false;
  DriveOnLock drive_on_lock_;
  BladeLoad blade_load_;
  std::optional<double> way_held_since_;
  // pose_ is from before a jump of the position.
  bool pose_before_jump_ = false;
  // Until the driver says otherwise, undocking waits for charging to be off.
  bool charge_stop_ = true;
  // What the node has not taken yet, oldest first; flags (StopRequest, ChargeOff, ...) at most once.
  EffectQueue effects_;
  RecordingPart recording_;

  MowingPart mowing_;
  Reason mow_map_problem_ = MapReason(MapDatum::kUnknown, "The map status is not known yet");
  std::optional<DockPose> dock_;
  std::vector<Ring> drivable_;
  std::vector<Ring> obstacles_;
  std::vector<Ring> inactive_;
  BladeAreas blade_areas_;
  double blade_ahead_ = 0.0;
  double blade_offset_ = 0.0;
  Reason drivable_problem_;
  UndockingPart undocking_;
  DockingPart docking_part_;
  json shape_outside_ = json::array();
  bool geometry_lost_ = false;
  GoingHomePart home_;
  SchedulePart schedule_;
  ContinuePart continue_;
  UnattendedPart unattended_;
  RemotePart remote_;
  StandbyPart standby_;
  // The time of the last tick.
  double tick_s_ = 0;
  ObstaclePart obstacle_part_;
  ObstaclePart local_obstacles_;
  // The clock and the datum the sunset needs.
  bool clock_safe_ = false;
  std::string clock_reason_ = "no_report";
  double clock_offset_ = 0;
  std::optional<std::pair<double, double>> datum_;
  // s of the hardware status at the last RTK fixed position (OnGnssFix), and at the last sound/docking_tone true.
  std::optional<double> rtk_fix_s_;
  std::optional<double> docking_tone_s_;
  bool blades_running_ = false;
  // The reason of StartProblem() at the last actions, empty while a start would go.
  std::string last_start_reason_ = "-";
  SetupPart setup_;
  AlignPart align_;
  ManualPart manual_;
  // While AlignInstead weighs a command as if the heading were known.
  bool assume_heading_ = false;
  bool obstacle_status_missing_ = false;
  bool obstacle_status_told_ = false;
  CalibrationPart calibration_;
  int64_t hold_until_ = 0;
  bool firmware_held_ = false;
  json data_rollback_;
  // The client of the command being run, for its events.
  std::string client_;
  ReleasePart release_;
  AlarmPart alarm_;
};

template <typename T>
bool LogicCore::Pending() const {
  return effects_.Pending<T>();
}

template <typename T>
void LogicCore::SetDue(bool due) {
  effects_.SetDue<T>(due);
}

template <typename T>
void LogicCore::Replace(T value) {
  effects_.Replace(std::move(value));
}

template <typename T>
void LogicCore::Drop() {
  effects_.Drop<T>();
}

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_LOGIC_CORE_H
