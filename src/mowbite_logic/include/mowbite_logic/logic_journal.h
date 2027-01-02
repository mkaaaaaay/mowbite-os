#ifndef MOWBITE_LOGIC_LOGIC_JOURNAL_H
#define MOWBITE_LOGIC_LOGIC_JOURNAL_H

#include <mowbite_api/catalog.h>
#include <mowbite_journal/journaled.h>

#include "mowbite_logic/logic_core.h"

// The journal of the LogicCore (stream "logic"). A new field of a struct below needs its place in its line, the size
// check makes the build say so.

namespace mowbite_logic {

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(EscapeWay, metres, curve)

// ways only where the follower gave some, so journals without them read as before.
template <typename Json>
void to_json(Json& j, const Reason& why) {
  j["code"] = why.code;
  j["message"] = why.message;
  j["fields"] = why.fields;
  if (!why.ways.empty()) j["ways"] = why.ways;
}
template <typename Json>
void from_json(const Json& j, Reason& why) {
  j.at("code").get_to(why.code);
  j.at("message").get_to(why.message);
  j.at("fields").get_to(why.fields);
  why.ways = j.contains("ways") ? j.at("ways").template get<std::vector<EscapeWay>>() : std::vector<EscapeWay>{};
}
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Event, type, details, id)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Point2, x, y)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DockPose, x, y, heading)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(RecorderConfig, min_point_distance, max_position_accuracy,
                                                dock_position_accuracy, min_area, max_overhang, max_points,
                                                min_dock_distance, dock_backwards)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(MapEdit, kind, type, outline, obstacles, outline_driven_reason,
                                                obstacles_driven_reason, x, y, heading)
// shape only from journals since it came; before it 0 on both sides of a comparison.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(JobArea, id, name, mowable, shape)
// contact_end_time only from journals since it came.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(UndockConfig, distance, speed, stall_time, course_limit,
                                                course_distance, corridor, contact_end_time, by_wheels)
// reverse, the steering and the station frame only where set, so that journals of mowers leaving forwards in the map
// stay as they were.
inline void to_json(nlohmann::json& j, const UndockPath& path) {
  j = nlohmann::json{
      {"poses", path.poses}, {"corridor", path.corridor}, {"speed", path.speed}, {"stall_time", path.stall_time}};
  if (path.reverse) j["reverse"] = true;
  if (!path.straight) j["end_tolerance"] = path.end_tolerance;
  if (path.frame == LegFrame::kDock) j["max_cross_track"] = path.max_cross_track;
}
inline void from_json(const nlohmann::json& j, UndockPath& path) {
  j.at("poses").get_to(path.poses);
  j.at("corridor").get_to(path.corridor);
  j.at("speed").get_to(path.speed);
  j.at("stall_time").get_to(path.stall_time);
  path.reverse = j.value("reverse", false);
  path.straight = !j.contains("end_tolerance");
  path.end_tolerance = j.value("end_tolerance", 0.0);
  path.frame = j.contains("max_cross_track") ? LegFrame::kDock : LegFrame::kMap;
  path.max_cross_track = j.value("max_cross_track", 0.0);
}
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(DockLearnLimits, along, across, heading, contact_margin, odometry)
// fix_wait, learn, redock_distance and wheel_current only from journals since they came.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(DockConfig, approach_distance, speed, contact_speed, gate_distance,
                                                gate_lateral, gate_heading, overshoot, contact_timeout, retry_count,
                                                direct, direct_margin, fix_wait, learn, redock_distance, wheel_current)
// frame only where it is the station frame, so that journals of legs in the map stay as they were.
inline void to_json(nlohmann::json& j, const DockingLeg& leg) {
  j = nlohmann::json{{"kind", leg.kind},
                     {"goal", leg.goal},
                     {"poses", leg.poses},
                     {"corridor", leg.corridor},
                     {"straight", leg.straight},
                     {"reverse", leg.reverse},
                     {"speed", leg.speed},
                     {"stall_time", leg.stall_time},
                     {"end_tolerance", leg.end_tolerance},
                     {"max_cross_track", leg.max_cross_track}};
  if (leg.frame != LegFrame::kMap) j["frame"] = leg.frame;
}
inline void from_json(const nlohmann::json& j, DockingLeg& leg) {
  j.at("kind").get_to(leg.kind);
  j.at("goal").get_to(leg.goal);
  j.at("poses").get_to(leg.poses);
  j.at("corridor").get_to(leg.corridor);
  j.at("straight").get_to(leg.straight);
  j.at("reverse").get_to(leg.reverse);
  j.at("speed").get_to(leg.speed);
  j.at("stall_time").get_to(leg.stall_time);
  j.at("end_tolerance").get_to(leg.end_tolerance);
  j.at("max_cross_track").get_to(leg.max_cross_track);
  leg.frame = j.value("frame", LegFrame::kMap);
}
// With defaults: guide and the marker place came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(MarkerConfig, range, blind_distance, wait, cross_track, scale_limit,
                                                guide, marker_x, marker_y)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DockMarkerSample, time, state, valid, yaw_valid, reason)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(DockPoseSample, time, x, y, heading, heading_valid, position_accuracy,
                                                heading_accuracy, speed)
// With defaults: slow_current came later, journals from before read it as off.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ChargeConfig, current, time, timeout, expected_below, lost_time,
                                                slow_current)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(JobPose, x, y, heading, kind)
// With defaults: reverse came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(JobPath, is_outline, poses, reverse)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(LeftOutPiece, path, first, last, retry, x, y, m)
// With defaults: tasks and the pieces left out came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(JobProgress, job_id, area, area_id, path, index, fingerprint, tasks,
                                                task, angle_offset_deg, left_out, retry_index, left_out_pieces,
                                                left_out_m)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(HardwareSnapshot::Motor, ok, rpm, current, temperature)
// With defaults: blade_may_turn came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(HardwareSnapshot, telemetry_ok, emergency, emergency_reason, rain,
                                                dock_contact, dock_contact_raw, hold, battery_ok, blade_may_turn,
                                                battery_voltage, battery_current, battery_percentage,
                                                battery_temperature, blade, left, right, time_s)
// With defaults: journals before position_accuracy_at_heading and rtk_float have none.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(PoseSnapshot, x, y, heading, position_accuracy, orientation_accuracy,
                                                orientation_valid, position_accuracy_at_heading, rtk_float)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CalibrationConfig, max_position_accuracy, min_battery, status_timeout, timeout)
// With defaults: driving around objects and missing_after came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ObstacleConfig, free_wait, near_wait, near_ahead, stale, avoid_wait,
                                                avoid_still, avoid_sigma, avoid_clearance, avoid_pass_clearance,
                                                avoid_keep, avoid_speed, bump_gap, bump_travel, bump_angle,
                                                bump_settle, bump_drift, watch_wait, missing_after)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(StuckConfig, back_distance, back_speed, tries)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ObstacleTrackSample, id, kind, confirmed, in_view, ahead, zone, x, y,
                                                radius, sigma, behind, zone_behind)
// With defaults: the watch sensors and slow came later.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ObstacleSample, sight, tracks, watch_sight, watch_reason,
                                                watch_source, slow, no_pose)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ObstacleNote, track_id, action, keep_out_r, left_out, area_id,
                                                area_name)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(AvoidCircle, track_id, follows, x, y, r, pass_r, since)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(JobPiece, path, first, last)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CutAnswer, ok, code, message, pieces)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(StuckWaysAnswer, ok, message, ways)
// With defaults: marker and obstacle came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(LogicConfig, battery_empty_voltage, battery_full_voltage,
                                                battery_low_window, dock_charge_voltage, max_position_accuracy,
                                                recorder, mow_with_blade, manual_mowing, mower_spinup_rpm,
                                                mower_spinup_timeout, blade_running_rpm, gps_wait_time, gps_timeout,
                                                battery_critical_voltage, battery_critical_time,
                                                battery_hot_temperature, motor_hot_temperature,
                                                motor_cold_temperature, rain_mode, rain_check_seconds,
                                                approach_distance, checkpoint_period, dock_contact_x,
                                                dock_max_position_accuracy, dock_accuracy_per_m, dock_reference_limit,
                                                undock, dock, marker, charge, calibration, obstacle, stuck,
                                                id_seed, unattended_wait, unattended_last, standby_wait)
// With defaults: rounds and expected_s came later.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(CalibrationStatus, problems, heading, lane_length, strip_length,
                                                strip_width, rounds, expected_s, running)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CalibrationGoal, heading, lane_length)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CalibrationOutcome, reason, message, status, summary)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(UndockOutcome, undocked, for_drive, why)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CommandOutcome, invalid, invalid_field, accepted, release, result, why, data)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ReasonChange, from, to)
// from, id, leave, join and way only where set, so that journals of steps without them stay as they were.
inline void to_json(nlohmann::json& j, const JobStep& step) {
  j = nlohmann::json{{"kind", step.kind},       {"area_id", step.area_id}, {"goal", step.goal},
                     {"paths", step.paths},     {"circles", step.circles}, {"path", step.path},
                     {"start_index", step.start_index}};
  if (step.from) j["from"] = *step.from;
  if (step.id != 0) j["id"] = step.id;
  if (step.way.empty()) return;
  j["leave"] = step.leave;
  j["join"] = step.join;
  j["way"] = step.way;
}
// With defaults: paths and circles came later, journals from before stay readable.
inline void from_json(const nlohmann::json& j, JobStep& step) {
  const JobStep none;
  step.kind = j.value("kind", none.kind);
  step.area_id = j.value("area_id", none.area_id);
  step.goal = j.value("goal", none.goal);
  step.paths = j.value("paths", none.paths);
  step.circles = j.value("circles", none.circles);
  step.path = j.value("path", none.path);
  step.start_index = j.value("start_index", none.start_index);
  if (j.contains("from")) step.from = j.at("from").get<JobPose>();
  step.id = j.value("id", none.id);
  step.leave = j.value("leave", none.leave);
  step.join = j.value("join", none.join);
  step.way = j.value("way", none.way);
}
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(AheadWayAnswer, id, ok, code, way)
// With defaults: stalled came later, journals from before stay readable.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(RestartReport, cause, detail, crashed_at, state_before, job_id_before,
                                                hold, stalled)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DriveCancel, why)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ReferenceCheck, heading)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Notice, line)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Checkpoint, text)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(RunChanged, run_id, phase, end_code, detail)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(AlignDone, command, params)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ScheduleRun, run_id, area_ids, pass_over, restart, has_angle, angle_offset_deg,
                                   dark_allowed, until_sunset, end_in_s)

// An effect in the export of a journal: the name of its type and its fields; for json and ordered_json.
template <typename Json>
void to_json(Json& j, const Effect& effect) {
  std::visit(
      [&j](const auto& value) {
        if constexpr (std::is_empty_v<std::decay_t<decltype(value)>>) {
          j = Json::object();
        } else {
          j = value;
        }
      },
      effect);
  j["effect"] = EffectName(effect);
}

static_assert(sizeof(Reason) == 104);
static_assert(sizeof(Event) == 80);
static_assert(sizeof(RecorderConfig) == 64);
static_assert(sizeof(MapEdit) == 168);
static_assert(sizeof(JobArea) == 80);
static_assert(sizeof(UndockConfig) == 64);
static_assert(sizeof(UndockPath) == 88);
static_assert(sizeof(DockConfig) == 144);
static_assert(sizeof(DockLearnLimits) == 40);
static_assert(sizeof(DockingLeg) == 120);
static_assert(sizeof(ChargeConfig) == 48);
static_assert(sizeof(JobPose) == 32);
static_assert(sizeof(JobPath) == 40);
static_assert(sizeof(LeftOutPiece) == 40);
static_assert(sizeof(JobProgress) == 200);
static_assert(sizeof(HardwareSnapshot) == 72);
static_assert(sizeof(PoseSnapshot) == 40);
static_assert(sizeof(CalibrationConfig) == 32);
static_assert(sizeof(LogicConfig) == 800);
static_assert(sizeof(StuckConfig) == 24);
static_assert(sizeof(MarkerConfig) == 64);
static_assert(sizeof(DockMarkerSample) == 48);
static_assert(sizeof(DockPoseSample) == 56);
static_assert(sizeof(CalibrationStatus) == 80);
static_assert(sizeof(CalibrationGoal) == 16);
static_assert(sizeof(CalibrationOutcome) == 128);
static_assert(sizeof(UndockOutcome) == 112);
static_assert(sizeof(CommandOutcome) == 208);
static_assert(sizeof(JobStep) == 256);
static_assert(sizeof(RestartReport) == 160);
static_assert(sizeof(DriveCancel) == 104);
static_assert(sizeof(ReferenceCheck) == 8);
static_assert(sizeof(Notice) == 32);
static_assert(sizeof(Checkpoint) == 32);
static_assert(sizeof(RunChanged) == 104);
static_assert(sizeof(AlignDone) == 48);
static_assert(sizeof(ObstacleConfig) == 144);
static_assert(sizeof(ObstacleTrackSample) == 112);
static_assert(sizeof(ObstacleSample) == 112);
static_assert(sizeof(ObstacleNote) == 120);
static_assert(sizeof(ScheduleRun) == 112);
static_assert(sizeof(AvoidCircle) == 56);
static_assert(sizeof(JobPiece) == 24);
static_assert(sizeof(CutAnswer) == 96);
static_assert(sizeof(StuckWaysAnswer) == 64);
static_assert(sizeof(AheadWayAnswer) == 64);

// What the logic decides: state, sub_state, the reason bits of an emergency, blade wanted, follower driving.
struct LogicView {
  std::string state;
  std::string sub_state;
  int emergency_reason = 0;
  bool blade_wanted = false;
  bool follower_active = false;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(LogicView, state, sub_state, emergency_reason, blade_wanted, follower_active)

}  // namespace mowbite_logic

template <>
struct mowbite_journal::CoreTraits<mowbite_logic::LogicCore> {
  using L = mowbite_logic::LogicCore;
  static constexpr const char* kName = "logic";
  using Config = mowbite_logic::LogicConfig;
  MOWBITE_JOURNAL_METHODS(
      &L::OnHardwareStatus, &L::OnHardwareTimeout, &L::OnPose, &L::OnPoseTimeout, &L::OnGnssFix, &L::OnPositionJump,
      &L::OnAction, &L::Command, &L::OnMapStatus, &L::OnMapEditResult, &L::OnTeleop, &L::OnCapabilities, &L::StartDrive,
      &L::RefuseDrive, &L::OnDriveEnded, &L::OnCalibrationStatus, &L::StartCalibration, &L::RefuseCalibration,
      &L::OnCalibrationSign, &L::OnCalibrationFeedback, &L::OnCalibrationEnded, &L::AbortCalibration,
      &L::TickCalibration, &L::OnMowMap, &L::OnMapDock, &L::OnDrivableAreas, &L::SetUndockDistance,
      &L::CheckDockBeforeDrive, &L::OnDockCheck, &L::OnChargeOff, &L::OnUndockEnded, &L::AbortUndocking,
      &L::StartDocking, &L::TakeDockingLeg, &L::OnDockingLegEnded, &L::SetDockingSettings, &L::SetHomeSettings,
      &L::RestoreJob, &L::RefuseStart, &L::RefuseReset, &L::OnReleaseAnswered, &L::GeometryChanged, &L::SetHold,
      &L::SetGpsSettings, &L::NextJobStep, &L::OnJobPlanned, &L::OnJobPlanFailed, &L::OnJobProgress, &L::OnLegEnded,
      &L::OnTick, &L::OnBladeRefused, &L::TakeOverlayChanged, &L::SetRestartHold, &L::ReportRestart, &L::OnStopRelease,
      &L::TakeEffects, &L::SetUnwritableFile, &L::AbandonStart, &L::SetTurningRadius,
      &L::RecordedBodyKept, &L::OnWheelOdom, &L::SetSunsetSettings, &L::OnClock, &L::OnDatum,
      &L::StartRun, &L::DropTasks, &L::OnDockMarker, &L::OnDockPose,
      &L::SetShapeOutside, &L::OnSetupMotion, &L::TickSetup, &L::OnSetupBlade, &L::OnObstacleStatus,
      &L::SetObstacleMode, &L::OnCutAnswer, &L::RefuseDockCheck, &L::AgeDockPose, &L::AgeObstacles,
      &L::SetDataRollback, &L::CalibrationStart, &L::OnSetupBladeWithHold, &L::TickAlign,
      &L::OnBladeAllowed, &L::SetBodyWidth, &L::RestoreDriveOnLock, &L::SetObstacleWatch, &L::TickManual,
      &L::RestoreDockingHistory, &L::RestoreAlarm, &L::ClearAlarm, &L::RestoreDockLearner, &L::ResetDockLearner,
      &L::OnAppAction, &L::OnDockingTone, &L::SetDockingLearning, &L::OnStuckWays, &L::OnInactiveAreas, &L::OnWayLate,
      &L::OnTurnBack, &L::TellSetting, &L::SetContinueSettings, &L::SetScheduleReleased, &L::ContinueRun, &L::OnTouched,
      &L::UnattendedHome, &L::SetAlignBeyond, &L::OnLocalObstacles, &L::OnRestStop,
      &L::RemoteCommand, &L::RestoreHomeOnly, &L::OnDockPoseStarted, &L::SetDockContactX,
      &L::SetFirmwareHold, &L::NextAheadStep, &L::OnAheadWay, &L::OnAroundStage, &L::OnTurnWaits,
      &L::OnBladeAreas, &L::SetBlade, &L::PauseAlarm,
      &L::RestoreAlarmSettings, &L::SetAlarmSettings, &L::SetAlarmHours, &L::RaiseAlarm,
      &L::TellAlarmCode, &L::OnRoughFix, &L::SetStandby, &L::OnStandbyOffered, &L::OnStandbyState, &L::OnWatched,
      &L::OnSomeone, &L::SetGeometryLost);
  static mowbite_logic::LogicView View(const L& core) {
    const auto state = core.RobotState();
    return {state.state, state.sub_state, state.emergency_reason, core.BladeWanted(), core.FollowerActive()};
  }

  // Fields of details and reasons in unix s.
  static inline const std::vector<std::string> kUnixKeys = {"until", "crashed_at", "backup_of", "since"};
  template <typename O>
  static void AnonymizeReason(const O& o, mowbite_logic::Reason& why) {
    why.message = o.ShiftDates(why.message);
    o.CleanIn(&why.fields, kUnixKeys);
  }

  // A text under a name the fields do not have may be anything, one under a name they have is a word or an id.
  template <typename O>
  static void HideUnknown(const O& o, const std::vector<mowbite_api::Field>& fields, mowbite_logic::json* value) {
    if (value->is_array()) {
      for (auto& item : *value) HideUnknown(o, fields, &item);
    } else if (value->is_object()) {
      for (auto it = value->begin(); it != value->end(); ++it) {
        const auto field = std::find_if(fields.begin(), fields.end(),
                                        [&it](const mowbite_api::Field& field) { return field.name == it.key(); });
        if (field == fields.end()) {
          o.HideTextsBut(&it.value(), {});
        } else if (!field->fields.empty()) {
          HideUnknown(o, field->fields, &it.value());
        } else if (it.key() != "client") {
          o.HideNoIdsIn(&it.value());
        }
      }
    } else {
      o.HideTextsBut(value, {});
    }
  }
  template <typename O>
  static void AnonymizeParams(const O& o, const std::string& name, mowbite_logic::json& params) {
    const mowbite_api::Command* command = mowbite_api::FindCommand(name);
    HideUnknown(o, command ? command->params : std::vector<mowbite_api::Field>(), &params);
    o.CleanIn(&params, kUnixKeys);
  }
  // The refusal of a client names it: the one of the hidden client instead, as the replay gives it.
  static void AnonymizeInvalid(const std::string& name, const mowbite_logic::json& params,
                               mowbite_logic::CommandOutcome& outcome) {
    const mowbite_api::Command* command = mowbite_api::FindCommand(name);
    if (command && outcome.invalid_field == "client") outcome.invalid = CheckParams(*command, params, nullptr);
  }

  // Every call with a place, the wall clock or a text someone typed, for a copy of a journal without its place
  // (mowbite_replay anonymize).
  template <typename A>
  static void Anonymize(A& a) {
    using mowbite_logic::Reason;
    a.template Args<&L::OnDatum>([](const auto& o, double& latitude, double& longitude) {
      latitude = o.latitude;
      longitude = o.longitude;
    });
    a.template Args<&L::OnClock>(
        [](const auto& o, bool&, std::string&, double& unix_minus_mono_s) { unix_minus_mono_s += o.shift_s(); });
    a.template Args<&L::OnMowMap>([](const auto& o, std::vector<mowbite_logic::JobArea>& areas, Reason&) {
      for (auto& area : areas) area.name = o.Hide(area.name);
    });
    a.template Args<&L::ClearAlarm>([](const auto& o, std::string& client) { client = o.HideClient(client); });
    a.template Args<&L::PauseAlarm>(
        [](const auto& o, double&, double&, std::string& client) { client = o.HideClient(client); });
    a.template Args<&L::RaiseAlarm>(
        [](const auto& o, bool&, bool&, bool&, double&, std::string& client) { client = o.HideClient(client); });
    a.template Args<&L::TellAlarmCode>(
        [](const auto& o, std::string&, double&, std::string& client) { client = o.HideClient(client); });
    a.template Args<&L::SetAlarmSettings>(
        [](const auto& o, mowbite_logic::json&, std::string& client) { client = o.HideClient(client); });
    a.template Args<&L::SetHold>([](const auto& o, int64_t& until) {
      if (until > 0) until += o.shift_s();
    });
    a.template Args<&L::SetDataRollback>([](const auto& o, mowbite_logic::json& note) {
      o.CleanIn(&note, {"t", "backup_of"});
    });
    a.template Args<&L::TellSetting>(
        [](const auto& o, mowbite_logic::json& notice, bool&) { o.CleanIn(&notice, {"t"}); });
    a.template Args<&L::RestoreDockingHistory>(
        [](const auto& o, mowbite_logic::json& tries) { o.CleanIn(&tries, {"t"}); });
    a.template Args<&L::RestoreAlarm>(
        [](const auto& o, mowbite_logic::json& saved) { o.CleanIn(&saved, {"since", "paused_until"}); });
    a.template Args<&L::RestoreDockLearner>([](const auto& o, mowbite_logic::json& saved) {
      if (!saved.is_object()) return;
      if (saved.contains("losses") && saved["losses"].is_array()) {
        for (auto& t : saved["losses"]) {
          if (t.is_number_integer()) t = t.template get<int64_t>() + o.shift_s();
        }
      }
      o.CleanIn(&saved, {"contacts_told"});
    });
    a.template Args<&L::ReportRestart>([](const auto& o, mowbite_logic::RestartReport& report) {
      if (report.crashed_at > 0) report.crashed_at += o.shift_s();
    });
    a.template Args<&L::Command>([](const auto& o, std::string& name, mowbite_logic::json& params,
                                    Reason& node_problem) {
      AnonymizeParams(o, name, params);
      AnonymizeReason(o, node_problem);
    });
    a.template Result<&L::Command>([](const auto& o, mowbite_logic::CommandOutcome& outcome, std::string& name,
                                      mowbite_logic::json& params, Reason&) {
      AnonymizeReason(o, outcome.why);
      o.CleanIn(&outcome.data, kUnixKeys);
      AnonymizeInvalid(name, params, outcome);
    });
    a.template Args<&L::RemoteCommand>([](const auto& o, std::string& name, mowbite_logic::json& params,
                                          Reason& node_problem) {
      AnonymizeParams(o, name, params);
      AnonymizeReason(o, node_problem);
    });
    a.template Result<&L::RemoteCommand>([](const auto& o, mowbite_logic::CommandOutcome& outcome, std::string& name,
                                            mowbite_logic::json& params, Reason&) {
      AnonymizeReason(o, outcome.why);
      o.CleanIn(&outcome.data, kUnixKeys);
      AnonymizeInvalid(name, params, outcome);
    });
    a.template Args<&L::StartRun>([](const auto& o, mowbite_logic::ScheduleRun& run, Reason& node_problem, double&) {
      run.run_id = o.ShiftDates(run.run_id);
      o.HideNoIds(&run.area_ids);
      o.HideNoIds(&run.pass_over);
      AnonymizeReason(o, node_problem);
    });
    a.template Result<&L::StartRun>(
        [](const auto& o, Reason& why, mowbite_logic::ScheduleRun&, Reason&, double&) { AnonymizeReason(o, why); });
    a.template Args<&L::ContinueRun>(
        [](const auto& o, Reason& node_problem, double&) { AnonymizeReason(o, node_problem); });
    a.template Args<&L::UnattendedHome>(
        [](const auto& o, Reason& node_problem, double&) { AnonymizeReason(o, node_problem); });
    a.template Args<&L::DropTasks>([](const auto& o, std::string& run_id, std::vector<std::string>& area_ids) {
      run_id = o.ShiftDates(run_id);
      o.HideNoIds(&area_ids);
    });
    a.template Result<&L::DropTasks>(
        [](const auto& o, Reason& why, std::string&, std::vector<std::string>&) { AnonymizeReason(o, why); });
    a.template Result<&L::StartDrive>([](const auto& o, Reason& why, double&, double&) { AnonymizeReason(o, why); });
    a.template Result<&L::StartCalibration>([](const auto& o, Reason& why, double&) { AnonymizeReason(o, why); });
    a.template Args<&L::CalibrationStart>([](const auto& o, std::vector<Reason>& problems, std::string& client,
                                             double&) {
      for (auto& why : problems) AnonymizeReason(o, why);
      client = o.HideClient(client);
    });
    a.template Result<&L::CalibrationStart>([](const auto& o, mowbite_logic::CommandOutcome& outcome,
                                               std::vector<Reason>&, std::string&, double&) {
      AnonymizeReason(o, outcome.why);
      o.CleanIn(&outcome.data, kUnixKeys);
    });
    a.template Result<&L::StartDocking>([](const auto& o, Reason& why) { AnonymizeReason(o, why); });
    a.template Result<&L::OnDockCheck>(
        [](const auto& o, Reason& why, bool&, double&, double&, float&, std::string&) { AnonymizeReason(o, why); });
    a.template Result<&L::RefuseDockCheck>([](const auto& o, Reason& why, Reason&) { AnonymizeReason(o, why); });
    a.template Result<&L::TakeEffects>([](const auto& o, std::vector<mowbite_logic::Effect>& effects) {
      for (auto& effect : effects) {
        if (auto* event = std::get_if<mowbite_logic::Event>(&effect)) {
          o.CleanIn(&event->details, kUnixKeys);
        } else if (auto* run = std::get_if<mowbite_logic::RunChanged>(&effect)) {
          run->run_id = o.ShiftDates(run->run_id);
        } else if (auto* notice = std::get_if<mowbite_logic::Notice>(&effect)) {
          notice->line = o.ShiftDates(notice->line);
        } else if (auto* note = std::get_if<mowbite_logic::ObstacleNote>(&effect)) {
          note->area_name = o.Hide(note->area_name);
        } else if (auto* align = std::get_if<mowbite_logic::AlignDone>(&effect)) {
          AnonymizeParams(o, align->command, align->params);
        }
      }
    });
  }
};

#endif  // MOWBITE_LOGIC_LOGIC_JOURNAL_H
