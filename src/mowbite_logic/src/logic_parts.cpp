// The calls of LogicCore that belong to one of its parts, and the refusal of a command they share with Command.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_hold/hold.h"
#include "mowbite_logic/logic_core.h"

namespace mowbite_logic {

bool PlannerSilent(const Reason& why) {
  return why.code == "PLANNER_TIMEOUT" || why.code == "PLANNER_MISSING";
}

namespace {

// The code of the planner: the cause of a failed transit, else the code itself.
std::string PlannerCode(const Reason& why) {
  const auto cause = why.fields.find("cause");
  return cause != why.fields.end() && cause->is_string() ? cause->get<std::string>() : why.code;
}

}  // namespace

bool WayBarred(const Reason& why) {
  const std::string code = PlannerCode(why);
  return code == "NO_WAY" || code == "START_OUTSIDE" || code == "GOAL_OUTSIDE";
}

bool GoalBarred(const Reason& why) {
  const std::string code = PlannerCode(why);
  return code == "NO_WAY" || code == "GOAL_OUTSIDE" || code == "SEARCH_LIMIT";
}

bool NoWayThere(const std::string& code, bool in_area) {
  if (code == "NO_WAY" || code == "START_OUTSIDE") return true;
  return in_area && (code == "GOAL_OUTSIDE" || code == "SEARCH_LIMIT");
}

// A step of the recording: the recorder decides by the action the command stands for.
Reason LogicCore::RecordingCommand(const mowbite_api::Command& command, const json& params, CommandOutcome* out) {
  if (state_ != State::kAreaRecording) return WrongState();
  std::string action;
  for (const auto& entry : command.actions) {
    bool fits = true;
    for (const auto& [key, value] : entry.params.items()) fits = fits && params.value(key, json()) == value;
    if (fits) {
      action = mowbite_api::ActionId(command, entry);
      break;
    }
  }
  Reason why;
  const AreaRecorder::Result result =
      recording_.recorder().OnAction(action, &why, params.value("meters", kUndoDefaultM));
  recording_.PullRecorder(CoreAccess(*this));
  if (result != AreaRecorder::Result::kDone) return why.empty() ? WrongState() : why;
  if (command.name == "recording.undo") out->result["points"] = recording_.recorder().current().size();
  if (command.name == "recording.ring_stop" || command.name == "recording.save") {
    out->result["trimmed_points"] = recording_.recorder().trimmed_points();
  }
  return {};
}

bool PlannerSkipsArea(const std::string& code) {
  return code == "BODY_OUT" || code == "NO_PLAN" || code == "START_UNREACHABLE" || code == "BACKWARDS_REFUSED";
}

void LogicCore::OnCalibrationStatus(const CalibrationStatus& status, double now_s) {
  calibration_.OnCalibrationStatus(status, now_s);
}

std::vector<Reason> LogicCore::CalibrationProblems(double now_s) const {
  return calibration_.CalibrationProblems(CoreFacts(*this), now_s);
}

std::optional<CalibrationStatus> LogicCore::CalibrationStatusNow(double now_s) const {
  return calibration_.CalibrationStatusNow(CoreFacts(*this), now_s);
}

Reason LogicCore::StartCalibration(double now_s) {
  return calibration_.StartCalibration(CoreAccess(*this), now_s);
}

void LogicCore::RefuseCalibration(const Reason& why) {
  calibration_.RefuseCalibration(CoreAccess(*this), why);
}

CommandOutcome LogicCore::CalibrationStart(const std::vector<Reason>& problems, const std::string& client,
                                           double now_s) {
  CommandOutcome out;
  const std::ptrdiff_t events_before = EventCount();
  client_ = client;
  Reason why;
  // Without a heading the room for the lanes is not known either: it is checked again after the alignment. Another
  // reason goes before the heading.
  const auto of_heading = [](const Reason& r) { return r.code == "NO_HEADING" || r.code == "NO_ROOM"; };
  const bool aligns =
      AlignPart::Wanted(CoreFacts(*this)) &&
      std::any_of(problems.begin(), problems.end(), [](const Reason& r) { return r.code == "NO_HEADING"; });
  if (aligns) {
    const auto other = std::find_if_not(problems.begin(), problems.end(), of_heading);
    why = other != problems.end() ? *other : AlignProblem();
    if (why.empty()) {
      align_.Begin(CoreAccess(*this), "calibration.start", {{"client", client}});
      client_.clear();
      out.accepted = true;
      out.result = CommandAnswer({});
      return out;
    }
    calibration_.RefuseCalibration(CoreAccess(*this), why);
  } else if (problems.empty()) {
    why = calibration_.StartCalibration(CoreAccess(*this), now_s);
  } else {
    why = problems.front();
    calibration_.RefuseCalibration(CoreAccess(*this), why);
  }
  client_.clear();
  if (why.empty()) {
    out.accepted = true;
    out.result = {{"state", "CALIBRATING"}};
  } else {
    Refuse(&out, why, events_before, "CALIBRATION_REFUSED");
  }
  return out;
}

// Effects may go away while a command runs, events never: its events are those after the ones before it.
std::ptrdiff_t LogicCore::EventCount() const {
  return std::count_if(effects_.begin(), effects_.end(),
                       [](const Effect& effect) { return std::holds_alternative<Event>(effect); });
}

void LogicCore::Refuse(CommandOutcome* out, const Reason& why, std::ptrdiff_t events_before,
                       const std::string& command_group) const {
  out->why = why;
  // The refusal that went out as an event of its own names the group; else the group whose reason it is.
  std::string group;
  std::string event_id;
  json action;
  std::ptrdiff_t seen = 0;
  for (const Effect& effect : effects_) {
    const Event* found = std::get_if<Event>(&effect);
    if (!found || seen++ < events_before) continue;
    const Event& event = *found;
    const bool refused = event.type.size() > 8 && event.type.compare(event.type.size() - 8, 8, "_REFUSED") == 0;
    if (!refused || event.details.value("reason", "") != why.code) continue;
    group = event.type;
    event_id = event.id;
    if (event.details.contains("action")) action = event.details["action"];
  }
  if (group.empty()) {
    const mowbite_api::EventEntry* answers = mowbite_api::FindReasonGroup("COMMAND_REFUSED");
    for (const auto& reason : answers->reasons) {
      if (reason.code == why.code) group = "COMMAND_REFUSED";
    }
  }
  if (group.empty()) group = command_group;
  out->data = RefusalData(group, why, event_id);
  if (!action.is_null()) out->data["action"] = action;
}

void LogicCore::OnCalibrationSign(double now_s) {
  calibration_.OnCalibrationSign(CoreFacts(*this), now_s);
}

void LogicCore::OnCalibrationFeedback(const std::string& phase, int index, double now_s) {
  calibration_.OnCalibrationFeedback(CoreAccess(*this), phase, index, now_s);
}

void LogicCore::OnCalibrationEnded(const CalibrationOutcome& outcome) {
  calibration_.OnCalibrationEnded(CoreAccess(*this), outcome);
}

bool LogicCore::AbortCalibration(const Reason& why) {
  if (align_.Stop(CoreAccess(*this), why.message)) return true;
  return calibration_.AbortCalibration(CoreAccess(*this), why);
}

bool LogicCore::TickCalibration(double now_s) {
  return calibration_.TickCalibration(CoreAccess(*this), now_s);
}

bool LogicCore::Calibrating() const {
  return state_ == State::kCalibrating;
}

bool LogicCore::CalibrationActive() const {
  return state_ == State::kCalibrating && !emergency_;
}

bool LogicCore::AreaRecording() const {
  return state_ == State::kAreaRecording;
}

void LogicCore::OnMapStatus(MapDatum datum, const std::string& reason) {
  recording_.OnMapStatus(CoreAccess(*this), datum, reason);
}

void LogicCore::OnWheelOdom(double vx, double now_s) {
  recording_.OnWheelOdom(CoreAccess(*this), vx, now_s);
}

void LogicCore::OnMapEditResult(bool ok, const std::string& id, const std::string& code,
                                const std::string& message) {
  recording_.OnMapEditResult(CoreAccess(*this), ok, id, code, message);
}

json LogicCore::MapOverlay() const {
  return recording_.MapOverlay();
}

bool LogicCore::TakeOverlayChanged() {
  return recording_.TakeOverlayChanged();
}

void LogicCore::RecordedBodyKept(int areas, const std::string& code, const std::string& message) {
  recording_.RecordedBodyKept(CoreAccess(*this), areas, code, message);
}

std::optional<std::pair<double, double>> LogicCore::OnTeleop(double vx, double vz, double now_s) {
  if (state_ == State::kManualMowing) manual_.OnTeleop(vx, vz, now_s);
  return recording_.OnTeleop(CoreFacts(*this), vx, vz, now_s);
}

std::string LogicCore::RefuseReset(const Reason& why) {
  return release_.RefuseReset(CoreAccess(*this), why);
}

void LogicCore::OnReleaseAnswered(double now_s) {
  release_.OnReleaseAnswered(now_s);
}

bool LogicCore::OnStopRelease() {
  return release_.OnStopRelease(CoreFacts(*this));
}

std::string LogicCore::ButtonCommand(Button button, Press press) const {
  if (state_ == State::kSetup || emergency_) return "";
  // Charging only START held counts: the mower starts from the station. A short press ends the wait to go on there.
  const bool start = button == Button::kStart && press == Press::kHeld;
  const bool waits = button == Button::kStart && press == Press::kShort && EndsWait("mowing.pause");
  if (waits) return "mowing.pause";
  if (hw_.battery_ok && hw_.dock_contact && !start) return "";
  const bool mowing = state_ == State::kMowing;
  const int pause = mowing_.pause();
  if (state_ == State::kManualMowing) {
    const bool off = (button == Button::kStart && press == Press::kShort) ||
                     (button == Button::kPower && press == Press::kHeld);
    return off && manual_.Held() ? "mowing.pause" : "";
  }
  if (button == Button::kHome && press == Press::kShort) {
    return mowing ? "mowing.abort" : state_ == State::kIdle ? "docking.start" : "";
  }
  if (start) {
    if (state_ == State::kIdle) return "mowing.start";
    return mowing && (pause & (kPauseWaitsForUser | kPauseObstacle)) ? "mowing.continue" : "";
  }
  if (button == Button::kStart && press == Press::kShort) {
    return mowing && !(pause & kPauseManual) ? "mowing.pause" : "";
  }
  if (button == Button::kPower && press == Press::kHeld) {
    if (mowing) return pause & kPauseManual ? "" : "mowing.pause";
    if (state_ == State::kDocking) return "docking.abort";
    if (state_ == State::kUndocking) return "undocking.abort";
  }
  return "";
}

Reason LogicCore::OnSetupMotion(bool active, const std::string& step, double now_s) {
  return setup_.OnSetupMotion(CoreAccess(*this), active, step, now_s);
}

void LogicCore::OnSetupBlade(const std::string& step, int blade) { OnSetupBladeWithHold(step, blade, 0); }

void LogicCore::OnSetupBladeWithHold(const std::string& step, int blade, double input_hold_s) {
  setup_.OnSetupBlade(CoreFacts(*this), step, blade, input_hold_s);
}

bool LogicCore::SetupBladeHeld(double now_s) const {
  const double hold = setup_.setup_blade_hold_s();
  return state_ == State::kSetup && setup_.setup_blade() != 0 && hold > 0 && input_emergency_since_ >= 0 &&
         now_s - input_emergency_since_ <= hold && hw_.telemetry_ok && !hw_.dock_contact;
}

bool LogicCore::SetupBladeOnce() const {
  return setup_.SetupBladeOnce(CoreFacts(*this));
}

bool LogicCore::TickSetup(double now_s) {
  return setup_.TickSetup(CoreAccess(*this), now_s);
}

bool LogicCore::InSetup() const {
  return state_ == State::kSetup;
}

bool LogicCore::SetupActive() const {
  return state_ == State::kSetup && !emergency_;
}

Reason LogicCore::StartRun(const ScheduleRun& run, const Reason& node_problem, double now_s) {
  continue_.MakeRoom(CoreAccess(*this));
  const Reason why = schedule_.StartRun(CoreAccess(*this), run, node_problem, now_s);
  // The plan takes the job over, a refused one leaves the wait as it is.
  if (why.empty()) continue_.Stop(CoreAccess(*this), "schedule", true);
  return why;
}

void LogicCore::WatchAnnouncement() {
  remote_.Watch(CoreAccess(*this));
  if (emergency_ || Held()) {
    undocking_.StopLeaveCheck(CoreAccess(*this), emergency_ ? Unsafe() : Reason("HOLD", "The mower is held"));
  }
  const auto& run = schedule_.run();
  if (run && run->continued) continue_.WatchAnnouncement(CoreAccess(*this));
  else schedule_.WatchAnnouncement(CoreAccess(*this));
}

void LogicCore::OnBladeRefused(const std::string& message, int emergency_reason) {
  if (!BladeWanted()) return;
  if (state_ == State::kSetup) {
    setup_.BladeRefused(CoreAccess(*this), message);
    return;
  }
  if (state_ == State::kManualMowing) {
    manual_.BladeOff(CoreAccess(*this), Reason("REFUSED", "Blade off: the driver refused it: " + message));
    return;
  }
  // Lift sensors switched, but too briefly for the board to latch: there is nothing to release.
  if (LiftedOnly(emergency_reason)) {
    Pause(kPauseEmergency, Reason("LIFTED_BRIEFLY", "Lifted briefly while mowing: the blade is off, waits for continue"));
    return;
  }
  // The driver blocked before hw/status showed it: the pause of that emergency, its flag and event follow hw/status.
  if (emergency_reason != 0) {
    Pause(kPauseEmergency, EmergencyWhy(emergency_reason));
    return;
  }
  Pause(kPauseFault, Reason("BLADE_REFUSED", "The blade was refused: " + message));
}

void LogicCore::CommandCancels() {
  remote_.Cancel(CoreAccess(*this), "rpc");
  const auto& run = schedule_.run();
  if (!run || run->phase != RunPhase::kAnnouncing) return;
  if (run->continued) continue_.Stop(CoreAccess(*this), "rpc");
  else schedule_.CommandCancels(CoreAccess(*this));
}

void LogicCore::SetRunPhase(RunPhase phase) {
  schedule_.SetRunPhase(CoreAccess(*this), phase);
}

void LogicCore::RunEnds(const std::string& code, const std::string& detail) {
  schedule_.RunEnds(code, detail);
}

void LogicCore::FinishRun() {
  schedule_.FinishRun(CoreAccess(*this));
}

Reason LogicCore::HomeWhy(HomeReason reason) const {
  return home_.HomeWhy(CoreFacts(*this), reason);
}

void LogicCore::SetSunsetSettings(bool dock_at_sunset) {
  home_.SetSunsetSettings(CoreFacts(*this), dock_at_sunset);
}

void LogicCore::TrySunset(double now_s) {
  home_.TrySunset(CoreAccess(*this), now_s);
}

void LogicCore::OnGnssFix(double x, double y) {
  rtk_fix_s_ = hw_.time_s;
  undocking_.OnGnssFix(CoreAccess(*this), x, y);
}

void LogicCore::OnRoughFix(double x, double y, double accuracy) {
  rough_fix_ = RoughFix{x, y, accuracy, hw_.time_s};
}

void LogicCore::RestoreDockingHistory(const json& tries) {
  docking_part_.history().Restore(tries);
}

const DockingHistory& LogicCore::DockingHistoryNow() const {
  return docking_part_.history();
}

void LogicCore::RestoreAlarm(const json& saved) {
  alarm_.Restore(saved);
}

bool LogicCore::ClearAlarm(const std::string& client) {
  return alarm_.Clear(CoreAccess(*this), client);
}

bool LogicCore::RaiseAlarm(bool siren, bool light, bool photos, double now_s, const std::string& client) {
  return alarm_.RaiseByUser(CoreAccess(*this), siren, light, photos, now_s, client);
}

void LogicCore::TellAlarmCode(const std::string& what, double seconds, const std::string& client) {
  alarm_.TellCode(CoreAccess(*this), what, seconds, client);
}

bool LogicCore::Rests() const {
  return state_ == State::kIdle ? Busy().empty() : state_ == State::kMowing && mowing_.pause() != 0;
}

void LogicCore::PauseAlarm(double seconds, double now_s, const std::string& client) {
  alarm_.Pause(CoreAccess(*this), seconds, now_s, client);
}

void LogicCore::RestoreAlarmSettings(const json& settings) {
  if (const auto read = AlarmSettings::Read(settings)) alarm_.RestoreSettings(*read);
}

void LogicCore::SetAlarmSettings(const json& settings, const std::string& client) {
  if (const auto read = AlarmSettings::Read(settings)) alarm_.SetSettings(CoreAccess(*this), *read, client);
}

void LogicCore::SetAlarmHours(bool within) {
  alarm_.SetWithinHours(within);
}

void LogicCore::BeginDockCheck(DockCheck purpose) {
  undocking_.BeginDockCheck(CoreAccess(*this), purpose);
}

void LogicCore::CheckDockBeforeDrive(double x, double y) {
  undocking_.CheckDockBeforeDrive(CoreAccess(*this), x, y);
}

bool LogicCore::DockCheckPending() const {
  return undocking_.DockCheckPending();
}

Reason LogicCore::OnDockCheck(bool ok, double x, double y, float accuracy, const std::string& message) {
  return undocking_.OnDockCheck(CoreAccess(*this), ok, x, y, accuracy, message);
}

Reason LogicCore::RefuseDockCheck(const Reason& why) {
  return undocking_.RefuseDockCheck(CoreAccess(*this), why);
}

void LogicCore::AgeDockPose(double now_s) {
  docking_part_.AgeDockPose(now_s);
}

void LogicCore::WatchObstacleStatus(double now_s) {
  obstacle_status_missing_ = obstacle_part_.StatusMissing(now_s);
  const bool job = state_ == State::kMowing || state_ == State::kUndocking || state_ == State::kDocking ||
                   state_ == State::kDriving;
  if (obstacle_status_missing_ && job && !obstacle_status_told_) {
    obstacle_status_told_ = true;
    const double age = obstacle_part_.StatusAge(now_s).value_or(0.0);
    AddEvent("OBSTACLE_STATUS_MISSING", {{"ok", false}, {"age_s", age}, {"severity", "warning"}, {"resume", "auto"}});
    char text[96];
    std::snprintf(text, sizeof(text), "Obstacles: no status for %.1f s, the obstacle sensors count as without sight",
                  age);
    Notify(text);
  } else if (!obstacle_status_missing_ && obstacle_status_told_) {
    obstacle_status_told_ = false;
    AddEvent("OBSTACLE_STATUS_MISSING", {{"ok", true}, {"severity", "info"}, {"resume", "auto"}});
  }
}

void LogicCore::TickObstacles(double now_s) {
  const bool blind = obstacle_part_.BlindSlow();
  obstacle_part_.Tick(now_s);
  local_obstacles_.Tick(now_s);
  TellBlindSlow(blind);
}

void LogicCore::AgeObstacles(double now_s) {
  TickObstacles(now_s);
  SettleBump(now_s);
  ApplyObstacleHold();
  mowing_.TickBackwards(CoreAccess(*this));
}

bool LogicCore::MowingDockCheck() const {
  return undocking_.dock_check() == DockCheck::kMowing;
}

const std::optional<LeaveData>& LogicCore::Leave() const {
  return undocking_.leave();
}

bool LogicCore::UndockingForDrive() const {
  return undocking_.UndockingForDrive(CoreFacts(*this));
}

void LogicCore::StopUndocking(const std::optional<Reason>& failure, const Reason& why) {
  undocking_.StopUndocking(CoreAccess(*this), failure, why);
}

void LogicCore::AbortUndocking(const Reason& why) {
  undocking_.AbortUndocking(CoreAccess(*this), why);
}

void LogicCore::OnUndockEnded(LegEnd end, const Reason& reason) {
  undocking_.OnUndockEnded(CoreAccess(*this), end, reason);
}

void LogicCore::EndUndocking(const std::optional<Reason>& failure, const Reason& why) {
  undocking_.EndUndocking(CoreAccess(*this), failure, why);
}

Reason LogicCore::DockingProblem() const {
  return docking_part_.DockingProblem(CoreFacts(*this));
}

Reason LogicCore::StartDocking() {
  return docking_part_.StartDocking(CoreAccess(*this));
}

std::optional<DockingLeg> LogicCore::TakeDockingLeg() {
  ApplyObstacleHold();
  return docking_part_.TakeDockingLeg(CoreAccess(*this));
}

void LogicCore::OnDockingLegEnded(LegEnd end, const Reason& reason) {
  // The next try plans without them.
  if (end != LegEnd::kDone && WayBarred(reason)) GiveUpBumped();
  docking_part_.OnDockingLegEnded(CoreAccess(*this), end, reason);
}

bool LogicCore::MarkerSource() const {
  return docking_part_.MarkerSource(CoreFacts(*this));
}

bool LogicCore::Guided() const {
  return docking_part_.Guided(CoreFacts(*this));
}

bool LogicCore::MarkerWanted() const {
  return docking_part_.MarkerWanted(CoreFacts(*this));
}

std::optional<DockStartHint> LogicCore::StartHint() const {
  return docking_part_.StartHint(CoreFacts(*this));
}

bool LogicCore::DockFollowerActive() const {
  return docking_part_.DockFollowerActive(CoreFacts(*this)) || undocking_.DockFollowerActive(CoreFacts(*this));
}

bool LogicCore::DockPoseWanted() const {
  return MarkerWanted() || undocking_.ByWheels(CoreFacts(*this));
}

bool LogicCore::ChecksOutside() const {
  return undocking_.ChecksOutside(CoreFacts(*this));
}

void LogicCore::OnDockPoseStarted(bool ok, const std::string& message) {
  undocking_.OnDockPoseStarted(CoreAccess(*this), ok, message);
}

void LogicCore::OnDockMarker(const DockMarkerSample& sample) {
  docking_part_.OnDockMarker(CoreFacts(*this), sample);
}

void LogicCore::OnDockPose(const DockPoseSample& pose) {
  docking_part_.OnDockPose(CoreAccess(*this), pose);
  undocking_.OnDockPose(CoreFacts(*this), pose);
}

void LogicCore::SetTurningRadius(double radius) {
  docking_part_.SetTurningRadius(radius);
  obstacle_part_.SetReach(radius);
  align_.SetBodyRadius(radius);
}

void LogicCore::SetDockContactX(double x) {
  config_.dock_contact_x = x;
  recording_.recorder().SetDockBackwards(ContactsBack());
}

void LogicCore::SetAlignBeyond(double beyond) {
  align_.SetBeyond(beyond);
}

Reason LogicCore::ApproachProblem() const {
  return docking_part_.ApproachProblem(CoreFacts(*this));
}

void LogicCore::BeginDocking() {
  docking_part_.BeginDocking(CoreAccess(*this));
}

Reason LogicCore::StartDockingTest(const Reason& node_problem, int runs) {
  return docking_part_.StartDockingTest(CoreAccess(*this), node_problem, runs);
}

void LogicCore::WatchMarkerNear() {
  docking_part_.WatchMarkerNear(CoreFacts(*this));
}

void LogicCore::OnDockingContact() {
  docking_part_.OnDockingContact(CoreAccess(*this));
}

void LogicCore::DockingChargeOff(bool ok, const std::string& message) {
  docking_part_.DockingChargeOff(CoreAccess(*this), ok, message);
}

void LogicCore::WatchCharge() {
  docking_part_.WatchCharge(CoreAccess(*this));
}

void LogicCore::CountDockingFailure(Reason why, bool last) {
  docking_part_.CountDockingFailure(CoreAccess(*this), std::move(why), last);
}

void LogicCore::WaitForDockingGps() {
  docking_part_.WaitForDockingGps(CoreAccess(*this));
}

void LogicCore::TickDocking(double now_s) {
  docking_part_.TickDocking(CoreAccess(*this), now_s);
}

void LogicCore::CancelDockingLeg(const Reason& why) {
  docking_part_.CancelDockingLeg(CoreAccess(*this), why);
}

void LogicCore::EndDocking(const Reason& why) {
  docking_part_.EndDocking(CoreAccess(*this), why);
}

JobStep LogicCore::NextJobStep(double now_s) {
  // No leg starts while an obstacle holds the mower.
  ApplyObstacleHold();
  return mowing_.NextJobStep(CoreAccess(*this), now_s);
}

void LogicCore::OnJobPlanned(std::vector<JobPath> paths, const std::string& fingerprint) {
  mowing_.OnJobPlanned(CoreAccess(*this), std::move(paths), fingerprint);
}

void LogicCore::OnJobPlanFailed(const Reason& why) {
  mowing_.OnJobPlanFailed(CoreAccess(*this), why);
}

void LogicCore::OnJobProgress(size_t index) {
  mowing_.OnJobProgress(CoreFacts(*this), index);
}

void LogicCore::OnLegEnded(LegEnd end, size_t index, const Reason& reason) {
  mowing_.OnLegEnded(CoreAccess(*this), end, index, reason);
}

void LogicCore::OnCutAnswer(const CutAnswer& answer) {
  mowing_.OnCutAnswer(CoreAccess(*this), answer);
  ApplyObstacleHold();
}

bool LogicCore::AheadDue(double now_s, bool cut_free) const {
  return mowing_.AheadDue(CoreFacts(*this), now_s, cut_free);
}

JobStep LogicCore::NextAheadStep(double now_s, bool cut_free) {
  return mowing_.NextAheadStep(CoreAccess(*this), now_s, cut_free);
}

void LogicCore::OnAheadWay(const AheadWayAnswer& answer) {
  mowing_.OnAheadWay(CoreAccess(*this), answer);
}

bool LogicCore::WaitsForCut() const {
  return mowing_.leg() == Leg::kCutting;
}

void LogicCore::OnAroundStage(AroundStage stage) {
  mowing_.OnAroundStage(CoreAccess(*this), stage);
}

void LogicCore::OnTurnBack(bool back) {
  mowing_.OnTurnBack(CoreFacts(*this), back);
}

void LogicCore::OnTurnWaits(bool waits) {
  mowing_.OnTurnWaits(CoreAccess(*this), waits);
}

void LogicCore::OnWayLate() {
  mowing_.OnWayLate(CoreAccess(*this));
}

void LogicCore::OnStuckWays(const StuckWaysAnswer& answer) {
  mowing_.OnStuckWays(CoreAccess(*this), answer);
}

void LogicCore::ApplySkips() {
  mowing_.ApplySkips(CoreAccess(*this));
}

void LogicCore::Pause(int why, const Reason& reason) {
  mowing_.Pause(CoreAccess(*this), why, reason);
}

void LogicCore::Unpause(int why) {
  mowing_.Unpause(CoreAccess(*this), why);
}

bool LogicCore::LegDrives() const {
  return mowing_.LegDrives();
}

bool LogicCore::LocalObstaclesCount() const {
  return undocking_.ByWheels(CoreFacts(*this)) && !(pose_ && pose_->orientation_valid) && local_obstacles_.Fresh();
}

void LogicCore::OnObstacleStatus(const ObstacleSample& sample, double now_s) {
  if (!LocalObstaclesCount()) TakeObstacles(sample, now_s, ObstacleDriving());
}

void LogicCore::TakeObstacles(const ObstacleSample& sample, double now_s, bool note) {
  const auto leg = state_ == State::kDocking ? docking_part_.ObstacleLegNow() : std::nullopt;
  // Backing out of where a path got stuck, objects behind hold the mower too.
  const bool backing = state_ == State::kMowing && mowing_.Reversing();
  // Undocking, the station is in view: only persons and animals hold it. Outside, the way back is the one to look at.
  const bool back = undocking_.MayReturn();
  const bool leaving = state_ == State::kUndocking && (undocking_.Leaving() || back);
  obstacle_part_.SetMotion((leg && leg->reverse) || backing || (leaving && ContactsBack() == back),
                           (leg && leg->living_only) || leaving);
  obstacle_part_.SetOnWay(mowing_.GoesAround(), mowing_.leg() == Leg::kDetour);
  const bool blind = obstacle_part_.BlindSlow();
  obstacle_part_.OnStatus(sample, now_s, note);
  TellBlindSlow(blind);
  ApplyObstacleHold();
  mowing_.TickBackwards(CoreAccess(*this));
}

void LogicCore::OnLocalObstacles(const ObstacleSample& sample, double now_s) {
  local_obstacles_.OnStatus(sample, now_s, false);
  // Their tracks have ids of their own: nothing of them goes into the list.
  if (LocalObstaclesCount()) TakeObstacles(sample, now_s, false);
}

void LogicCore::TellBlindSlow(bool before) {
  if (obstacle_part_.BlindSlow() == before) return;
  Notify(before ? "Obstacles: the sensors ahead see again, the speed is free"
                : "Obstacles: the sensors ahead did not see for " + std::to_string(static_cast<int>(kBlindSlowAfter)) +
                      " s, slow until they see again");
}

void LogicCore::SetObstacleMode(int setting, int mode_max) {
  const bool blind = obstacle_part_.BlindSlow();
  obstacle_part_.SetMode(setting, mode_max);
  local_obstacles_.SetMode(setting, mode_max);
  TellBlindSlow(blind);
  ApplyObstacleHold();
}

bool LogicCore::GateGo() const {
  return !obstacle_part_.Holding() && !(state_ == State::kMowing && mowing_.WaitsAtEdge());
}

bool LogicCore::GateSlow() const {
  return obstacle_part_.Slow() || blade_load_.Labours() || mowing_.AheadSlow(CoreFacts(*this));
}

void LogicCore::WatchBladeLoad() {
  const bool before = blade_load_.Labours();
  if (state_ == State::kMowing && BladeWanted() && hw_.blade.ok) {
    blade_load_.OnSpeed(hw_.blade.rpm, hw_.time_s);
  } else {
    blade_load_.Off();
  }
  if (blade_load_.Labours() == before || !BladeWanted()) return;
  char text[96];
  std::snprintf(text, sizeof(text), "Mowing: the blade at %d rpm of its usual %.0f, %s", std::abs(hw_.blade.rpm),
                blade_load_.Usual(), before ? "at full speed again" : "slower in dense grass");
  Notify(text);
}

bool LogicCore::GateBack() const {
  return state_ == State::kMowing && mowing_.TurnBackGo(CoreFacts(*this));
}

bool LogicCore::GateOn() const {
  return mowing_.TurnOnGo();
}

bool LogicCore::GateWanted() const {
  if (state_ == State::kMowing) return true;
  return obstacle_part_.Armed() && (state_ == State::kDriving ||
                                    (state_ == State::kUndocking && undocking_.Leaving()) ||
                                    (state_ == State::kDocking && docking_part_.ObstacleLegNow()));
}

void LogicCore::SetObstacleWatch(const std::string& source) {
  obstacle_part_.SetWatch(source);
}

bool LogicCore::WatchWanted() const {
  // Undocking by the wheels, already outside: the way back may come at any time.
  const bool outside = state_ == State::kUndocking && undocking_.MayReturn();
  if ((state_ == State::kMowing && mowing_.Reversing()) || outside) {
    return !obstacle_part_.watch().empty() && obstacle_part_.mode() >= 1;
  }
  return docking_part_.WatchWanted(CoreFacts(*this));
}

void LogicCore::SetBodyWidth(double width) {
  obstacle_part_.SetWidth(width);
}

bool LogicCore::BumpDriving() const {
  if (emergency_) return false;
  if (state_ == State::kDriving) return true;
  if (state_ == State::kDocking) return docking_part_.MapLegActive();
  return state_ == State::kMowing && mowing_.pause() == 0 && !mowing_.stopping() && LegDrives();
}

void LogicCore::OnBumped(double now_s) {
  // The follower or the blade may have told of the emergency before this report: the drive counts for a moment after.
  constexpr double kBumpDroveS = 0.5;
  if (!bump_drove_at_ || now_s - *bump_drove_at_ > kBumpDroveS) return;
  if (!obstacle_part_.OnBump(now_s)) {
    Notify("Obstacles: no circle for the hit of the bumper, the mower has no good position or did not drive forwards");
  }
}

void LogicCore::SettleBump(double now_s) {
  const auto circle = obstacle_part_.TakeBumped(now_s);
  if (!circle) return;
  const auto mm = [](double m) { return std::round(m * 1000.0) / 1000.0; };
  AddEvent("OBSTACLE_BUMPED", {{"keep_out_x", mm(circle->x)},
                               {"keep_out_y", mm(circle->y)},
                               {"keep_out_r", mm(circle->r)},
                               {"severity", "info"},
                               {"resume", "auto"}});
}

bool LogicCore::ForgetBumped(const std::string& why) {
  if (!obstacle_part_.DropBumped()) return false;
  Notify("Obstacles: the circles of the bumper are forgotten, " + why);
  return true;
}

void LogicCore::GiveUpBumped() {
  if (ForgetBumped("no way with them")) LockDriveOn();
}

bool LogicCore::ObstacleDriving() const {
  // A drive to a point stands at the gate while something is in the way and goes on once it is seen free.
  return (state_ == State::kMowing && mowing_.LegDrives()) || state_ == State::kDriving ||
         (state_ == State::kUndocking && undocking_.Leaving()) || CalibrationActive() ||
         (state_ == State::kDocking && docking_part_.ObstacleLegNow() && docking_part_.LegActive());
}

bool LogicCore::DriveOnAllowed() const {
  return !drive_on_lock_.locked && !emergency_ && !obstacle_part_.Holding();
}

std::vector<JobPose> LogicCore::DriveOnPoses() const {
  if (!DriveOnAllowed() || !PoseGood()) return {};
  return mowing_.LaneAhead(pose_->x, pose_->y, pose_->heading);
}

void LogicCore::LockDriveOn() {
  drive_on_lock_.locked = true;
  drive_on_lock_.place.reset();
  WatchDriveOn();
}

void LogicCore::RestoreDriveOnLock(bool with_place, double x, double y) {
  drive_on_lock_.locked = true;
  drive_on_lock_.place.reset();
  if (with_place && std::isfinite(x) && std::isfinite(y)) drive_on_lock_.place = {x, y};
  WatchDriveOn();
}

void LogicCore::WatchDriveOn() {
  // Missing telemetry before the driver sent any is the start, not a stop that hit.
  if (hw_.emergency || restart_hold_ || (telemetry_seen_ && !hw_.telemetry_ok)) {
    drive_on_lock_.locked = true;
    drive_on_lock_.place.reset();
    return;
  }
  if (!drive_on_lock_.locked || pose_before_jump_ || !PoseGood()) return;
  if (!drive_on_lock_.place) {
    drive_on_lock_.place = {pose_->x, pose_->y};
    return;
  }
  const double away = std::hypot(pose_->x - drive_on_lock_.place->first, pose_->y - drive_on_lock_.place->second);
  if (away >= kDriveOnFreeM) drive_on_lock_ = DriveOnLock();
}

void LogicCore::ApplyObstacleHold() {
  for (ObstacleNote& note : obstacle_part_.TakeNotes()) effects_.push_back(std::move(note));
  const bool hold = obstacle_part_.Holding();
  if (state_ == State::kMowing) {
    const bool paused = (mowing_.pause() & kPauseObstacle) != 0;
    if (hold && !paused) Pause(kPauseObstacle, obstacle_part_.Why());
    if (!hold && paused) Unpause(kPauseObstacle);
  } else if (state_ == State::kDocking) {
    docking_part_.ObstacleHold(CoreAccess(*this), hold, obstacle_part_.Why());
  } else if (state_ == State::kCalibrating && hold) {
    // A pause would spoil the measurement: the drive ends, to be started again.
    calibration_.EndCalibration(CoreAccess(*this), obstacle_part_.Why(), true);
  }
}

void LogicCore::WatchHeldWay(double now_s) {
  constexpr double kHeldWay = 120;
  const bool drives = state_ == State::kDriving || (state_ == State::kUndocking && undocking_.Leaving());
  if (!obstacle_part_.Holding() || !drives) {
    way_held_since_.reset();
    return;
  }
  if (!way_held_since_) way_held_since_ = now_s;
  if (now_s - *way_held_since_ < kHeldWay) return;
  way_held_since_.reset();
  const Reason why = obstacle_part_.Why();
  if (state_ == State::kDriving) {
    CancelDrive(why);
  } else {
    StopUndocking(Reason("path_failed", "Undocking stopped: " + why.message), why);
  }
}

bool LogicCore::TickAlign(double now_s) {
  return align_.Tick(CoreAccess(*this), now_s);
}

bool LogicCore::AlignDriving() const {
  return state_ == State::kAligning && align_.Driving() && !emergency_;
}

void LogicCore::RefuseCommand(const std::string& command, const Reason& why) {
  if (command == "mowing.start") {
    RefuseStart(why);
  } else if (command == "calibration.start") {
    calibration_.RefuseCalibration(CoreAccess(*this), why);
  } else {
    RefuseDrive(why);
  }
}

bool LogicCore::EndsWait(const std::string& name) const {
  if (!continue_.waiting()) return false;
  if (state_ == State::kDocking) return name == "mowing.abort";
  return state_ == State::kIdle && (name == "mowing.pause" || name == "mowing.abort" || name == "docking.start");
}

json LogicCore::CommandAnswer(const json& fields) const {
  const RobotStateData state = RobotState();
  json answer = {{"state", state.state}, {"sub_state", state.sub_state}};
  for (const auto& [key, value] : fields.items()) answer[key] = value;
  return answer;
}

Reason LogicCore::WrongState() const {
  const RobotStateData state = RobotState();
  const std::string now = state.state + (state.sub_state.empty() ? "" : " " + state.sub_state);
  return Reason("WRONG_STATE", "Not now: the mower is " + now)
      .With("state", state.state)
      .With("sub_state", state.sub_state);
}

void LogicCore::OnAppAction() {
  standby_.Use();
  docking_part_.OnAppAction();
  unattended_.Touched(CoreAccess(*this), "rpc");
}

void LogicCore::OnRestStop() {
  OnAppAction();
  // mowbite_safety holds a mower that starts as an emergency; the announced start ends here as well.
  CommandCancels();
  undocking_.StopLeaveCheck(CoreAccess(*this), Reason("STOPPED", "STOP was pressed"));
  continue_.Stop(CoreAccess(*this), "rpc");
}

ScheduleRun LogicCore::ContinuedRun() const {
  const auto& active = schedule_.run();
  const JobProgress& job = mowing_.job().progress();
  ScheduleRun run;
  if (active) run = active->request;
  else run.run_id = kContinueRun;
  // The open job goes on, as far as this run was to mow it; it keeps its angle.
  run.restart = false;
  run.end_in_s = 0;
  run.area_ids = job.tasks;
  run.pass_over.clear();
  for (const std::string& id : mowing_.job().TaskIds(job.tasks)) {
    if (mowing_.job().PassedOver(id)) run.pass_over.push_back(id);
  }
  return run;
}

void LogicCore::SetContinueSettings(bool on, double rain_delay_s) {
  continue_.SetSettings(CoreAccess(*this), on, rain_delay_s);
}

void LogicCore::SetScheduleReleased(bool released) {
  continue_.SetReleased(CoreAccess(*this), released);
}

bool LogicCore::ContinueDue(double now_s) const {
  return continue_.Due(CoreFacts(*this), now_s);
}

void LogicCore::ContinueRun(const Reason& node_problem, double now_s) {
  continue_.Start(CoreAccess(*this), node_problem, now_s);
}

bool LogicCore::FromAway(const std::string& name, const json& params) {
  return name == "undocking.start" && params.contains("away") && params["away"] == true;
}

std::string LogicCore::RangeProblem(const std::string& name, const json& params, std::string* field) {
  struct Range {
    const char* command;
    const char* param;
    int64_t least;
    int64_t most;
  };
  static constexpr Range kRanges[] = {{"docking.test", "runs", 1, 10},
                                      {"undocking.start", "hold_s", 60, mowbite_hold::kMaxHoldSeconds}};
  for (const Range& range : kRanges) {
    if (name != range.command || !params.contains(range.param)) continue;
    const int64_t value = params[range.param].is_number_integer() ? params[range.param].get<int64_t>() : -1;
    if (value >= range.least && value <= range.most) continue;
    *field = range.param;
    return std::string(range.param) + " must be a whole number from " + std::to_string(range.least) + " to " +
           std::to_string(range.most);
  }
  if (name != "undocking.start") return "";
  const std::string owner = params.value("owner", "");
  if (!owner.empty() && owner.size() <= mowbite_hold::kMaxHoldOwner) return "";
  *field = "owner";
  return "owner must be a name of 1 to " + std::to_string(mowbite_hold::kMaxHoldOwner) + " bytes";
}

CommandOutcome LogicCore::Command(const std::string& name, const json& params, const Reason& node_problem) {
  return Ask(name, params, node_problem, false);
}

CommandOutcome LogicCore::Ask(const std::string& name, const json& params, const Reason& node_problem, bool away) {
  remote_.Begin(name, params, away);
  CommandOutcome out = RunAsked(name, params, node_problem);
  remote_.End();
  return out;
}

CommandOutcome LogicCore::RemoteCommand(const std::string& name, const json& params, const Reason& node_problem) {
  return Ask(name, params, node_problem, true);
}

void LogicCore::RestoreHomeOnly(bool home_only) {
  remote_.RestoreHomeOnly(home_only);
}

void LogicCore::OnTouched() {
  standby_.Use();
  remote_.Cancel(CoreAccess(*this), "rpc");
  unattended_.Touched(CoreAccess(*this), "rpc");
}

bool LogicCore::UnattendedDue(double now_s) const {
  return unattended_.Due(now_s);
}

void LogicCore::UnattendedHome(const Reason& node_problem, double now_s) {
  unattended_.Go(CoreAccess(*this), node_problem, now_s);
}

Reason LogicCore::AlignProblem() {
  Reason why = align_.RoomProblem(CoreFacts(*this));
  const bool act = !remote_.Runs();
  if (why.empty()) why = obstacle_part_.LetGoForStart(true, act);
  return why.empty() ? local_obstacles_.LetGoForStart(true, act) : why;
}

bool LogicCore::AlignInstead(const std::string& name, const json& params, const StartRequest& start,
                             const Reason& node_problem, std::ptrdiff_t events_before, CommandOutcome* out) {
  if (state_ == State::kAligning && (name == "mowing.abort" || name == "docking.abort")) {
    align_.Stop(CoreAccess(*this), "by the app");
    client_.clear();
    out->accepted = true;
    out->result = CommandAnswer({});
    return true;
  }
  if ((name != "mowing.start" && name != "docking.start") || !AlignPart::Wanted(CoreFacts(*this))) return false;
  assume_heading_ = true;
  Reason why = name == "mowing.start" ? StartProblem(start.tasks) : DockingProblem();
  assume_heading_ = false;
  if (why.empty()) why = node_problem;
  // Another reason against it goes before the heading.
  if (why.empty()) why = AlignProblem();
  if (why.empty()) {
    if (!remote_.Announce(CoreAccess(*this), out)) align_.Begin(CoreAccess(*this), name, params);
    client_.clear();
    out->accepted = true;
    out->result = CommandAnswer(out->result);
    return true;
  }
  RefuseCommand(name, why);
  client_.clear();
  Refuse(out, why, events_before, mowbite_api::FindCommand(name)->refused);
  return true;
}

Reason LogicCore::ManualGate() const {
  Reason why = ManualPart::BladeGate(CoreFacts(*this), safety_measured_, blade_allowed_);
  if (!why.empty()) return why;
  for (const HomeReason reason : home_.watch().Due()) {
    if (reason == HomeReason::kRain) continue;
    why = HomeWhy(reason);
    why.message = "Blade off: " + why.message;
    break;
  }
  return why;
}

void LogicCore::WatchManual() {
  if (state_ == State::kManualMowing) manual_.Watch(CoreAccess(*this), ManualGate());
}

void LogicCore::OnBladeAllowed(bool allowed) {
  blade_allowed_ = allowed;
  WatchManual();
}

bool LogicCore::TickManual(double now_s) {
  if (state_ != State::kManualMowing) return false;
  SampleHome(now_s);
  return manual_.Tick(CoreAccess(*this), ManualGate(), now_s);
}

Reason LogicCore::ManualCommand(const std::string& name, const json& params, CommandOutcome* out) {
  const bool manual = state_ == State::kManualMowing;
  if (name == "manual_mowing.start") {
    if (!config_.manual_mowing) return Reason("NOT_OFFERED", "This mower has no manual mowing");
    if (manual) return Reason("ALREADY_THERE", "In manual mowing already");
    Reason why = Busy();
    if (why.empty()) why = WakingProblem();
    if (why.empty() && emergency_) why = Reason("EMERGENCY", "Emergency: reset it first");
    if (why.empty()) why = HoldProblem();
    if (!why.empty()) return why;
    SetState(State::kManualMowing);
    home_.watch().Reset();
    return {};
  }
  if (name == "manual_mowing.blade_off") {
    manual_.BladeOff(CoreAccess(*this), Reason("REQUESTED", "Blade off: asked for"));
    out->result["blade_wanted"] = BladeWanted();
    return {};
  }
  if (!manual) return Reason("NOT_MANUAL", "Not in manual mowing");
  if (name == "manual_mowing.stop") {
    manual_.BladeOff(CoreAccess(*this), Reason("STOP", "Blade off: manual mowing ended"));
    SetState(State::kIdle);
    return {};
  }
  if (name == "manual_mowing.blade_on") {
    Reason gate = ManualGate();
    if (gate.empty()) gate = LimitsProblem(manual_.MotorLimit(CoreFacts(*this)));
    return manual_.BladeOn(CoreAccess(*this), gate, &out->result);
  }
  if (name == "manual_mowing.alive") return manual_.Alive(CoreFacts(*this), params);
  // mowing.pause and mowing.abort (also of HA and the buttons) take the blade back and drive nothing.
  const bool pause = name == "mowing.pause";
  manual_.BladeOff(CoreAccess(*this),
                   pause ? Reason("PAUSE", "Blade off: paused") : Reason("ABORT", "Blade off: mowing ended"));
  return {};
}

}  // namespace mowbite_logic
