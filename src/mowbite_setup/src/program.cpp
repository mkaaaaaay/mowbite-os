#include "mowbite_setup/program.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include "mowbite_api/catalog.h"
#include "mowbite_api/setup.h"
#include "program_util.h"

namespace mowbite_setup {

using namespace util;

namespace {

// A step imu takes the gravity of the first half second as the mower at rest; a part begins once it is back within a
// third of the angle asked for.
constexpr double kRestTime = 0.5;
constexpr double kGravityFilter = 0.2;
// Turn rates below this (rad/s) do not count as turning: the drift of a gyro at rest.
constexpr double kTurnFloor = 0.05;
// The rate of the positions is taken over this time (s).
constexpr double kFixWindow = 5.0;
// How long the step position waits for the answer of map/set_datum (s).
constexpr double kDatumWait = 10.0;
// IDLE off the contacts for this long after docking: the mower did not make it by itself.
constexpr double kDockedWait = 3.0;
// An emergency that is on this long (s) before its input shows was brought by something else.
constexpr double kLatchLead = 0.3;
// The program's own release of an emergency a part brought: a try this often (s), and for this long after the step.
// A driver may take a release only every second.
constexpr double kReleaseEvery = 1.5;
constexpr double kReleaseAfter = 10.0;
// The emergency of a step imu: the mower stands level and still this long (s) before a release, its gravity within
// kStillGravity (m/s²) of the one at the start. The user still has to put it down, so the tries last longer.
constexpr double kLevelTime = 3.0;
constexpr double kLevelAfter = 60.0;
constexpr double kStillGravity = 1.0;
// A step inputs_assign waits this long (s) after the first line changed for others that change with it.
constexpr double kAssignSettle = 0.3;
// A restart asked for that no step waits for counts as lost after this time (s).
constexpr double kRestartLost = 120.0;
// How long STOP pressed on the mower lets the setup take a looser driving value (s).
constexpr double kStopProof = 300.0;
constexpr double kDegrees = 180.0 / M_PI;
constexpr char kLayerNotWritten[] = "The parameter file of the setup program cannot be written";
// Answer of a step of geometry that passed by the values of the platform, not by a word of the user.
constexpr char kAtPlatform[] = "at_platform";
constexpr char kResetNotDone[] = "The parameter file of the setup program cannot be written: setup.reset is not done";

// The dimensions among the parameters: the keys geometry.* of mowbite_logic.
bool IsDimension(const std::string& node, const std::string& key) {
  return node == "mowbite_logic" && key.rfind("geometry.", 0) == 0;
}

bool IsDriving(const std::string& node, const std::string& key) {
  const auto& values = mowbite_api::SetupDrivingValues();
  return std::any_of(values.begin(), values.end(), [&](const auto& value) {
    return value.node == node && (value.key == key || value.below_key == key);
  });
}

// What of params of ChoiceParams the safety measurement depends on: the dimensions and the driving values.
json MeasuredOf(const json& params) {
  json out = json::object();
  for (const auto& node : params.items()) {
    for (const auto& item : node.value().items()) {
      if (IsDimension(node.key(), item.key()) || IsDriving(node.key(), item.key())) {
        out[node.key()][item.key()] = item.value();
      }
    }
  }
  return out;
}

// A value of value_params. A dimension counts also outside its limits: an update may have moved them.
bool IsParam(const std::string& node, const std::string& key, const json& value) {
  return MayWrite(node, key, value) || IsDimension(node, key);
}

// What of the parameter file TickChoiceParams writes.
json ChosenOf(const Layer& layer) {
  json out = json::object();
  const json values = layer.Values();
  for (const auto& node : values.items()) {
    for (const auto& item : node.value().items()) {
      if (IsParam(node.key(), item.key(), item.value()) || IsDriving(node.key(), item.key())) {
        out[node.key()][item.key()] = item.value();
      }
    }
  }
  return out;
}

// What of the parameter file the mower has to be started with before a step counts: what TickChoiceParams writes, the
// table of the inputs, the blade and the firmware. The date of the summary and the learning have their own restarts.
json StartedWith(const Layer& layer) {
  static const std::set<std::string> keys = {
      mowbite_api::kInputsLines,  mowbite_api::kInputsActiveHigh, mowbite_api::kInputsReasons,
      mowbite_api::kInputsDelays, mowbite_api::kInputsRoles,      mowbite_api::kAllowBlade,
      mowbite_api::kMeasuredFirmware};
  json out = ChosenOf(layer);
  const json values = layer.Values();
  for (const auto& node : values.items()) {
    for (const auto& item : node.value().items()) {
      if (keys.count(item.key())) out[node.key()][item.key()] = item.value();
    }
  }
  return out;
}

// Whether after only lacks values of before that let the mower do more: the date, the blade, the firmware.
bool OnlyWithdraws(const Layer& before, const Layer& after) {
  if (ChosenOf(before) != ChosenOf(after)) return false;
  const json was = before.Values(), values = after.Values();
  for (const auto& node : values.items()) {
    for (const auto& item : node.value().items()) {
      if (was.value(node.key(), json::object()).value(item.key(), json()) != item.value()) return false;
    }
  }
  return true;
}

constexpr const char* kStepEvent = "SETUP_STEP";

// The roles that stand for all inputs of their kind: stop, lift, bumper.
const std::vector<std::string>& Groups() {
  static const std::vector<std::string> groups = [] {
    std::vector<std::string> out;
    for (const auto& role : mowbite_api::SetupRoles()) {
      if (role.group == role.id) out.push_back(role.id);
    }
    return out;
  }();
  return groups;
}

// Bits of emergency_reason of hw/status the checks ask for, by their names in the catalog.
uint32_t TiltBit() {
  static const uint32_t bit = EmergencyBit("TILT");
  return bit;
}

uint32_t LearningBit() {
  static const uint32_t bit = EmergencyBit("INPUTS_LEARNING");
  return bit;
}

bool IsAssign(const Step& step) {
  return step.check == "inputs_assign";
}

json Keys(const std::map<std::string, bool>& lines) {
  json names = json::array();
  for (const auto& [name, level] : lines) names.push_back(name);
  return names;
}

bool IsTurn(const std::string& move) {
  return move.rfind("turn", 0) == 0;
}

std::string Joined(const std::set<std::string>& names) {
  std::string text;
  for (const auto& name : names) text += (text.empty() ? "" : ", ") + name;
  return text;
}

bool Done(const std::string& state) {
  return state == "ok" || state == "skipped";
}

// A step of done_when whose condition reopens.
bool Reopens(const Step& step) {
  if (step.check != "done_when") return false;
  const auto& conditions = mowbite_api::SetupConditions();
  const auto found = std::find_if(conditions.begin(), conditions.end(), [&step](const auto& condition) {
    return condition.id == step.Word("condition");
  });
  return found != conditions.end() && found->reopens;
}

}  // namespace

Program::Program(StepList list, std::string platform) : list_(std::move(list)), platform_(std::move(platform)) {
  for (const Step& step : list_.steps) records_[step.id] = Record();
  MarkHardware();
}

bool Program::Load(const std::string& text, double wall, std::string* why) {
  const auto fail = [why](const std::string& message) {
    if (why) *why = message;
    return false;
  };
  const json file = json::parse(text, nullptr, false);
  if (!file.is_object()) return fail("it is no JSON object");
  if (!file.contains("schema") || file["schema"] != 1) return fail("it is of another schema");
  if (!file.contains("platform") || file["platform"] != platform_) return fail("it is of another platform");
  if (!file.contains("steps") || !file["steps"].is_object()) return fail("steps is no object");
  std::map<std::string, Record> records;
  for (const Step& step : list_.steps) {
    Record record;
    if (file["steps"].contains(step.id)) {
      const json& saved = file["steps"][step.id];
      if (!saved.is_object()) return fail(step.id + " is no object");
      std::string state = "open";
      if (saved.contains("state")) {
        if (!saved["state"].is_string()) return fail(step.id + " has no state of a step");
        state = saved["state"].get<std::string>();
      }
      if (state != "open" && state != "running" && !Done(state) && state != "failed") {
        return fail(step.id + " has no state of a step");
      }
      record.state = state;
      if (saved.contains("attempt") && saved["attempt"].is_number_integer()) {
        record.attempt = static_cast<int>(std::clamp<int64_t>(saved["attempt"].get<int64_t>(), 0, 1000000000));
      }
      if (saved.contains("result")) record.result = saved["result"];
      if (saved.contains("values") && saved["values"].is_array()) record.values = saved["values"];
      if (saved.contains("parts") && saved["parts"].is_array()) record.parts = saved["parts"];
      if (saved.contains("answers") && saved["answers"].is_object()) record.answers = saved["answers"];
      if (saved.contains("loosened") && saved["loosened"].is_array()) {
        for (const auto& id : saved["loosened"]) {
          if (id.is_string()) record.loosened.insert(id.get<std::string>());
        }
      }
      if (saved.contains("assign")) record.assign = saved["assign"];
      if (saved.contains("applied")) record.applied = saved["applied"];
      if (saved.contains("rounds") && saved["rounds"].is_array()) record.rounds = saved["rounds"];
      if (saved.contains("measure") && saved["measure"].is_object()) record.measure = saved["measure"];
    }
    records[step.id] = std::move(record);
  }
  records_ = std::move(records);
  MarkPlatform();
  MarkHardware();
  reset_date_ = file.contains("reset_date") && file["reset_date"].is_string() ? file["reset_date"].get<std::string>()
                                                                              : "";
  firmware_noted_ = file.contains("firmware_noted") && file["firmware_noted"].is_string()
                        ? file["firmware_noted"].get<std::string>()
                        : "";
  if (file.contains("lock_failures") && file["lock_failures"].is_number_unsigned()) {
    lock_.failures = static_cast<uint32_t>(std::min<uint64_t>(file["lock_failures"].get<uint64_t>(), UINT32_MAX));
  }
  run_.reset();
  if (file.contains("version") && file["version"].is_number_integer()) {
    version_ = static_cast<int>(std::clamp<int64_t>(file["version"].get<int64_t>(), 0, 1000000000)) + 1;
  }
  for (const Step& step : list_.steps) {
    Record& record = RecordOf(step);
    // The restart a step summary, hardware or firmware asked for: it goes on with what the driver shows now.
    if (record.state == "running" && (IsSummary(step) || IsHardware(step) || step.check == "firmware") &&
        record.applied.is_object() && !run_) {
      run_ = SummaryRun(step, wall);
      continue;
    }
    record.applied = nullptr;
    const json& assign = record.assign;
    const bool learn = assign.is_object() && assign.value("phase", json()) == "learn";
    bool apply = assign.is_object() && assign.value("phase", json()) == "apply" && assign.contains("parts") &&
                 assign["parts"].is_object();
    // The table to hold hw/inputs against: a line and its level for every part.
    for (const Part& part : step.parts) {
      if (!apply) break;
      const json found = assign["parts"].value(part.id, json());
      apply = found.is_object() && found.value("line", json()).is_string() &&
              found.value("active_high", json()).is_boolean();
    }
    if (record.state != "running" || !IsAssign(step) || !(learn || apply) || run_) {
      record.assign = nullptr;
      if (record.state == "running") End(step, "open", "INTERRUPTED", "The OS restarted while it ran", {}, wall);
      continue;
    }
    // The restart the step asked for: it goes on with the driver, a learning one from its first part.
    if (learn) record.assign["parts"] = json::object();
    run_ = AssignRun(step, apply, wall);
  }
  // A run of the measurement does not outlive the OS: its link counts are gone.
  if (CurrentRun()) EndMeasureRun("aborted", "INTERRUPTED", wall);
  return true;
}

Program::Run Program::AssignRun(const Step& step, bool apply, double wall) const {
  Run run;
  run.step = static_cast<size_t>(&step - list_.steps.data());
  run.began = run.stage_began = -1;
  run.wall_began = wall;
  run.part_states.assign(step.parts.size(), apply ? "ok" : "open");
  run.measured.assign(step.parts.size(), std::nullopt);
  run.part = apply ? step.parts.size() : 0;
  run.assign = Assign::kDriver;
  return run;
}

std::string Program::Text() const {
  json steps = json::object();
  for (const Step& step : list_.steps) {
    const Record& record = records_.at(step.id);
    steps[step.id] = {{"state", record.state},   {"attempt", record.attempt}, {"result", record.result},
                      {"values", record.values}, {"parts", record.parts},     {"answers", record.answers}};
    if (!record.loosened.empty()) steps[step.id]["loosened"] = record.loosened;
    if (!record.assign.is_null()) steps[step.id]["assign"] = record.assign;
    if (!record.applied.is_null()) steps[step.id]["applied"] = record.applied;
    if (!record.rounds.empty()) steps[step.id]["rounds"] = record.rounds;
    if (!record.measure.is_null()) steps[step.id]["measure"] = record.measure;
  }
  json file = {{"schema", 1},
               {"platform", platform_},
               {"catalog", list_.catalog},
               {"version", version_},
               {"steps", std::move(steps)}};
  if (!reset_date_.empty()) file["reset_date"] = reset_date_;
  if (!firmware_noted_.empty()) file["firmware_noted"] = firmware_noted_;
  // The lock file goes while it is open; its count of failures stays here.
  file["lock_failures"] = lock_.failures;
  // Texts of a board (firmware) may hold bytes that are no UTF-8.
  return file.dump(2, ' ', false, json::error_handler_t::replace) + "\n";
}

bool Program::Fresh(double last, double now, double limit) {
  return last >= 0 && now - last <= limit;
}

bool Program::IsRun(const Step& step) const {
  return run_ && &StepOf(*run_) == &step;
}

bool Program::SolutionOk(const Step& step) const {
  return quality_solution_ == 4 || (quality_solution_ == 3 && step.Word("solution") == "float");
}

bool Program::Signal(const std::string& role) const {
  if (role == "stop") return hardware_.stop;
  if (role == "lift") return hardware_.lift;
  if (role == "bumper_left") return hardware_.bumper_left;
  if (role == "bumper_right") return hardware_.bumper_right;
  return hardware_.bumper || hardware_.bumper_left || hardware_.bumper_right;
}

std::vector<const Line*> Program::LinesOf(const std::string& role) const {
  std::vector<const Line*> lines;
  for (const Line& line : lines_) {
    if (line.assigned && (line.role == role || GroupOf(line.role) == role)) lines.push_back(&line);
  }
  return lines;
}

bool Program::LinesActive(const std::string& role) const {
  for (const Line* line : LinesOf(role)) {
    if (line->active) return true;
  }
  return false;
}

// The lines of its role that are active count for the running part from the moment it waits for its press.
void Program::NoteLines() {
  if (!run_ || StepOf(*run_).check != "input" || run_->phase == Phase::kRest) return;
  for (const Line* line : LinesOf(StepOf(*run_).parts[run_->part].role)) {
    if (line->active) run_->part_lines.insert(line->name);
  }
}

// Every hw/status counts here, not only the last one before a tick: a bit other than the emergency of the part, for
// one message, and the program releases nothing itself. So does a driver that does not count its latches.
void Program::WatchOwnLatch() {
  if (!own_) return;
  const uint32_t reason = hardware_.emergency_reason;
  const bool other = (reason & ~(own_->bit | LatchBit() | (run_ ? ReturnBits() : 0))) != 0;
  const bool released = own_->confirmed && (reason & (own_->bit | LatchBit())) == 0;
  const bool uncounted = own_->confirmed && hardware_.latch_count == 0;
  const bool stopped = own_->level && (hardware_.stop || world_.state != "IDLE");
  if (other || released || uncounted || stopped) own_.reset();
}

// A step imu asks to lift and tilt the mower: the emergency LIFT or TILT that brings is the step's own.
void Program::NoteTilted(const Hardware& before, double before_at, double now) {
  if (!run_ || own_ || StepOf(*run_).check != "imu" || run_->rest_count == 0) return;
  if (now - run_->rest_began <= kRestTime) return;
  const bool clear = Fresh(before_at, now, kFresh) && before.telemetry_ok && before.emergency_reason == 0;
  const uint32_t bits = TiltBit() | InputBits("lift");
  if (!clear || (hardware_.emergency_reason & bits) == 0) return;
  const auto lines = LinesOf("lift");
  OwnLatch own;
  own.bit = bits;
  own.held = std::any_of(lines.begin(), lines.end(), [](const Line* line) { return line->held; });
  own.confirmed = true;
  own.edge = now;
  own.level = true;
  for (int i = 0; i < 3; ++i) own.rest[i] = run_->rest[i] / run_->rest_count;
  own.level_limit = StepOf(*run_).Number("tilt") / 3;
  own_ = own;
}

// Every sample counts: one that is turned, tilted or shaken, or a gap, and the time starts again.
void Program::NoteLevel(const ImuSample& sample, double now) {
  if (!own_ || !own_->level) return;
  OwnLatch& own = *own_;
  const double* rest = own.rest;
  const double dot = sample.ax * rest[0] + sample.ay * rest[1] + sample.az * rest[2];
  const double size = std::sqrt(sample.ax * sample.ax + sample.ay * sample.ay + sample.az * sample.az);
  const double rest_size = std::sqrt(rest[0] * rest[0] + rest[1] * rest[1] + rest[2] * rest[2]);
  const bool level = size > 0 && rest_size > 0 && std::abs(size - rest_size) <= kStillGravity &&
                     std::acos(std::clamp(dot / (size * rest_size), -1.0, 1.0)) * kDegrees < own.level_limit;
  if (!level || std::abs(sample.gz) > kTurnFloor) {
    own.level_since = -1;
  } else if (own.level_since < 0 || !Fresh(imu_at_, now, kFresh)) {
    own.level_since = now;
  }
}

void Program::OnHardware(const Hardware& hardware, double now) {
  NoteDriverBack(hardware, now);
  NoteStop(hardware, now);
  // latch: when the input of the part fell, between two ticks.
  const bool latch = run_ && !run_->opening && StepOf(*run_).check == "latch";
  const bool before = latch && Signal(StepOf(*run_).parts[run_->part].role);
  const Hardware last = hardware_;
  const double last_at = hardware_at_;
  hardware_ = hardware;
  proof_.OnStop({hardware.telemetry_ok, hardware.stop, (hardware.emergency_reason & InputBits("stop")) != 0,
                 hardware.source},
                now);
  measure_left_ &= hardware.emergency_reason;
  if (run_ && run_->opening &&
      ((hardware.stop && !last.stop) || (hardware.lift && !last.lift) || (hardware.bumper && !last.bumper) ||
       (hardware.bumper_left && !last.bumper_left) || (hardware.bumper_right && !last.bumper_right))) {
    run_->open_pressed = true;
  }
  if (before && !Signal(StepOf(*run_).parts[run_->part].role)) run_->released = now;
  hardware_at_ = now;
  NoteTrigger(now);
  const bool blade = run_ && IsBlade(StepOf(*run_));
  if (!blade || BladeTurns(StepOf(*run_)) || !hardware.blade_ok) {
    blade_still_since_ = -1;
  } else if (blade_still_since_ < 0) {
    blade_still_since_ = now;
  }
  NoteTilted(last, last_at, now);
  WatchOwnLatch();
  if (!run_ || StepOf(*run_).check != "board") return;
  ++run_->status_count;
  for (const auto& group : Groups()) {
    if (Signal(group)) run_->inputs_seen.insert(group);
  }
  for (const auto& motor : hardware.motors_down) run_->motors_down.insert(motor);
}

void Program::NoteStop(const Hardware& hardware, double now) {
  if (!Fresh(hardware_at_, now, kFresh) || hardware.source != hardware_.source) stop_free_ = false;
  // While the emergency of STOP shows, stop can be false because the driver has not heard the inputs.
  const bool shows = (hardware.emergency_reason & InputBits("stop")) != 0;
  if (!hardware.telemetry_ok) {
    stop_free_ = false;
  } else if (!hardware.stop) {
    stop_free_ = stop_free_ || !shows;
  } else if (stop_free_) {
    stop_free_ = false;
    stop_pressed_at_ = now;
  }
}

void Program::OnInputs(const std::vector<Line>& lines, bool learning, double stamp) {
  // latch: when the input of the part fell, by the clock of the driver.
  const bool latch = run_ && !run_->opening && StepOf(*run_).check == "latch";
  const std::string role = latch ? StepOf(*run_).parts[run_->part].role : "";
  const bool before = latch && LinesActive(role);
  lines_ = lines;
  inputs_stamp_ = stamp;
  if (before && !LinesActive(role) && stamp > 0) run_->fall_stamp = stamp;
  learning_ = learning;
  inputs_known_ = true;
  NoteLines();
  NoteLevels();
}

void Program::SetLayer(Layer layer, std::set<std::string> shadowed, const std::optional<Layer>& started) {
  started_with_ = StartedWith(started ? *started : layer);
  layer_disk_ = layer;
  layer_ = std::move(layer);
  shadowed_ = std::move(shadowed);
  layer_set_ = true;
}

void Program::SetDriving(std::map<std::string, DrivingValue> driving) {
  driving_ = std::move(driving);
}

// Every hw/inputs counts for a step inputs_assign that watches: a line that left its level at rest, with the level
// it went to. A line a part took already is out of it.
void Program::NoteLevels() {
  if (!run_ || !IsAssign(StepOf(*run_))) return;
  Run& run = *run_;
  if (run.assign != Assign::kQuiet && run.assign != Assign::kPart) return;
  const json& taken = RecordOf(StepOf(run)).assign["parts"];
  for (const Line& line : lines_) {
    const auto rest = run.levels.find(line.name);
    if (rest == run.levels.end() || rest->second == line.active || run.changed.count(line.name)) continue;
    const bool is_taken = std::any_of(taken.begin(), taken.end(),
                                      [&line](const json& part) { return part["line"] == line.name; });
    if (!is_taken) run.changed[line.name] = line.active;
  }
}

bool Program::AtRest() const {
  for (const Line& line : lines_) {
    const auto rest = run_->levels.find(line.name);
    if (rest != run_->levels.end() && rest->second != line.active) return false;
  }
  return true;
}

void Program::OnCapabilities(const Capabilities& capabilities) {
  capabilities_ = capabilities;
  capabilities_known_ = true;
  proof_.OnFirmware({capabilities.firmware.begin(), capabilities.firmware.end()});
  proof_.OnSource(capabilities.firmware_source);
}

void Program::OnImu(const ImuSample& sample, double now) {
  // A sample that is no number is no reading.
  if (!std::isfinite(sample.ax) || !std::isfinite(sample.ay) || !std::isfinite(sample.az) ||
      !std::isfinite(sample.gz)) {
    return;
  }
  NoteLevel(sample, now);
  imu_at_ = now;
  if (!run_) return;
  Run& run = *run_;
  const Step& step = StepOf(run);
  if (step.check == "board") {
    run.gravity_sum += std::sqrt(sample.ax * sample.ax + sample.ay * sample.ay + sample.az * sample.az);
    ++run.gravity_count;
    return;
  }
  if (IsGround(step)) {
    const double dt = run.last_imu < 0 ? 0.0 : std::clamp(now - run.last_imu, 0.0, 0.1);
    run.last_imu = now;
    run.yaw_imu += sample.gz * dt;
    return;
  }
  if (step.check != "imu") return;
  const double a[3] = {sample.ax, sample.ay, sample.az};
  const double dt = run.last_imu < 0 ? 0.0 : std::clamp(now - run.last_imu, 0.0, 0.1);
  run.last_imu = now;
  // From the first sample, not from the start: a start that took long to save would leave the rest without one.
  if (run.rest_began < 0) run.rest_began = now;
  if (now - run.rest_began <= kRestTime) {
    for (int i = 0; i < 3; ++i) run.rest[i] += a[i];
    ++run.rest_count;
  }
  if (!run.gravity_known) {
    std::copy(a, a + 3, run.gravity);
    run.gravity_known = true;
  } else {
    const double share = dt / (kGravityFilter + dt);
    for (int i = 0; i < 3; ++i) run.gravity[i] += share * (a[i] - run.gravity[i]);
  }
  if (run.phase == Phase::kArmed && std::abs(sample.gz) > kTurnFloor) run.yaw += sample.gz * dt;
}

void Program::OnFix(int solution, double accuracy, double x, double y, double now) {
  // A place that is no number is no fix.
  if (!std::isfinite(x) || !std::isfinite(y)) return;
  solution_ = solution;
  accuracy_ = accuracy;
  fix_x_ = x;
  fix_y_ = y;
  fixes_.push_back(now);
  while (!fixes_.empty() && now - fixes_.front() > kFixWindow) fixes_.pop_front();
}

void Program::OnQuality(int solution, double accuracy, double lat, double lon, double height, double now) {
  quality_solution_ = solution;
  quality_accuracy_ = accuracy;
  qualities_.push_back(now);
  proof_.OnPosition(now);
  while (!qualities_.empty() && now - qualities_.front() > kFixWindow) qualities_.pop_front();
  if (!run_ || StepOf(*run_).check != "position" || run_->datum_asked >= 0) return;
  Run& run = *run_;
  const Step& step = StepOf(run);
  const bool numbers = std::isfinite(lat) && std::isfinite(lon) && std::isfinite(height);
  if (!SolutionOk(step) || !(accuracy <= step.Number("accuracy")) || !numbers) {
    run.lat_sum = run.lon_sum = run.height_sum = 0;
    run.good_count = 0;
    return;
  }
  run.lat_sum += lat;
  run.lon_sum += lon;
  run.height_sum += height;
  ++run.good_count;
}

std::optional<DatumRequest> Program::TakeDatum() {
  std::optional<DatumRequest> due;
  due.swap(datum_due_);
  return due;
}

void Program::DatumAnswered(bool success, const std::string& message, double now, double wall) {
  if (!run_ || StepOf(*run_).check != "position" || run_->datum_asked < 0) return;
  if (!success) {
    Fail("DATUM", "The map did not take the datum: " + message, {}, now, wall);
    return;
  }
  Pass(StepOf(*run_), now, wall);
}

void Program::OnWorld(const World& world) {
  if (world.state != world_.state) {
    if (world.state == "UNDOCKING") {
      undocked_ = true;
      mowed_ = false;
      docking_ = false;
    } else if (world.state == "MOWING") {
      mowed_ = true;
    } else if (world.state == "DOCKING") {
      docking_ = true;
    } else if (world.state == "AREA_RECORDING") {
      undocked_ = mowed_ = docking_ = false;
    }
    docking_idle_since_ = -1;
  }
  if (run_ && IsDrive(StepOf(*run_)) && world.state != "SETUP") {
    run_->setup_since = -1;
    if (run_->drive != Drive::kEnter) run_->left_setup = world.state;
  }
  world_ = world;
  WatchOwnLatch();
}

void Program::SetWritable(bool writable) {
  writable_ = writable;
}

// The mower came back onto the contacts by itself: a docking test when it left them by itself before, a trial run when
// it mowed in between.
void Program::TrackWorld(double now) {
  if (!docking_ || world_.state != "IDLE") return;
  if (hardware_.dock_contact) {
    if (undocked_) reached_.insert("dock_test");
    if (mowed_) reached_.insert("mow");
  } else {
    if (docking_idle_since_ < 0) docking_idle_since_ = now;
    if (now - docking_idle_since_ < kDockedWait) return;
  }
  undocked_ = mowed_ = docking_ = false;
  docking_idle_since_ = -1;
}

double Program::QualityRate(double now) const {
  int count = 0;
  for (const double at : qualities_) {
    if (now - at <= kFixWindow) ++count;
  }
  return count / kFixWindow;
}

bool Program::NeedsMet(const Step& step) const {
  return std::all_of(step.needs.begin(), step.needs.end(),
                     [this](const std::string& need) { return records_.at(need).state == "ok"; });
}

std::string Program::Shown(const Step& step) const {
  const std::string& state = records_.at(step.id).state;
  return state == "open" && !NeedsMet(step) ? "locked" : state;
}

bool Program::StageDone(const std::string& stage) const {
  for (const Step& step : list_.steps) {
    if (step.stage == stage && Shows(step) && !Done(records_.at(step.id).state)) return false;
  }
  return true;
}

bool Program::Complete() const {
  return std::all_of(list_.steps.begin(), list_.steps.end(),
                     [this](const Step& step) { return !Shows(step) || Done(records_.at(step.id).state); });
}

std::string Program::FirmwareText() const {
  std::string text;
  for (const auto& [board, version] : capabilities_.firmware) {
    text += (text.empty() ? "" : ", ") + board + " " + version;
  }
  return text;
}

bool Program::FirmwareTold() const {
  return capabilities_known_ && std::none_of(capabilities_.firmware.begin(), capabilities_.firmware.end(),
                                             [](const auto& entry) { return entry.second.empty(); });
}

void Program::Changed() {
  ++version_;
  changed_ = true;
}

bool Program::TakeChanged() {
  const bool changed = changed_;
  changed_ = false;
  return changed;
}

std::vector<Event> Program::TakeEvents() {
  std::vector<Event> events;
  events.swap(events_);
  return events;
}

std::optional<ReleaseRequest> Program::TakeRelease() {
  std::optional<ReleaseRequest> release;
  release.swap(release_);
  return release;
}

// The running step ended. An emergency its part brought and showed is released for a while yet.
void Program::EndRun(double now) {
  if (own_ && !own_->confirmed) own_.reset();
  if (own_ && own_->until < 0) own_->until = now + (own_->level ? kLevelAfter : kReleaseAfter);
  // A step inputs_assign that ends without its table: the next start does not learn, and should the driver learn
  // now, TickLearning restarts it.
  const Step& step = StepOf(*run_);
  if (IsDrive(step)) EndMotion(step);
  if (step.firmware && step.check != "firmware") measure_end_ = step.id;
  if (step.firmware) measure_left_ = hardware_.emergency_reason & InputBits();
  Record& record = RecordOf(step);
  if (!record.assign.is_null()) {
    record.assign = nullptr;
    leave_learning_ = true;
    restart_wanted_ = false;
    ForgetLearning(step);
  }
  if (!record.applied.is_null()) {
    if (IsSummary(step)) ForgetSummary(step);
    if (step.check == "firmware") ForgetFirmware(step);
    if (IsHardware(step)) {
      record.applied = nullptr;
      restart_wanted_ = false;
    }
  }
  record.rounds = run_->rounds;
  run_.reset();
}

void Program::EndMotion(const Step& step) {
  motion_end_ = step.id;
  silence_due_.reset();
  end_due_ = false;
}

void Program::ForgetLearning(const Step& step) {
  const std::string& node = step.Word("node");
  if (layer_.Get(node, mowbite_api::kInputsLearn).is_null()) return;
  layer_.Erase(node, mowbite_api::kInputsLearn);
  layer_dirty_ = true;
}

bool Program::ValuesWait() const {
  return layer_set_ && StartedWith(WithChoices()) != started_with_;
}

std::optional<Refusal> Program::WaitRefused() const {
  if (!ValuesWait()) return std::nullopt;
  if (layer_failed_ >= 0) return Refuse("STORAGE_NOT_WRITABLE", kLayerNotWritten);
  return Refuse("BUSY", "The OS restarts", {{"state", "RESTART"}});
}

std::optional<std::string> Program::TakeLayer(bool saved) {
  if (!layer_dirty_) return std::nullopt;
  // Over a lock and a record that are on the disk: should the power go in between, the next start knows only from them
  // that the steps count again.
  const bool waits = lock_due_ || changed_ || !saved || !writable_;
  if (waits && !OnlyWithdraws(layer_disk_, layer_)) return std::nullopt;
  layer_dirty_ = false;
  layer_pending_ = true;
  return layer_.Text();
}

void Program::LayerWritten(bool written, double now, double wall) {
  layer_pending_ = false;
  const std::string allow_step = std::exchange(allow_step_, "");
  if (written) {
    layer_disk_ = layer_;
    layer_failed_ = -1;
    settings_due_ = false;
    if (!allow_step.empty()) events_.push_back({"SETUP", {{"what", "blade_allowed"}, {"step", allow_step}}});
    return;
  }
  // What was not written is not kept for a later write either.
  layer_ = layer_disk_;
  layer_failed_ = now;
  restart_wanted_ = false;
  if (const Step* step = allow_step.empty() ? nullptr : list_.Find(allow_step)) {
    End(*step, "open", "NOT_APPLIED", kLayerNotWritten, json::object(), wall);
  }
  const Step* running = run_ ? &StepOf(*run_) : nullptr;
  if (running && (IsAssign(*running) || IsSummary(*running) || IsHardware(*running) || running->check == "firmware")) {
    Fail("NOT_APPLIED", kLayerNotWritten, json::object(), now, wall);
  }
}

// Only a mower that stands and that no update holds, and never to get rid of an emergency: none may be on but the
// one of learning itself.
uint32_t Program::ReasonsAgainstRestart() const {
  const uint32_t reason = hardware_.emergency_reason;
  const bool learning = (reason & LearningBit()) != 0;
  uint32_t allowed = learning ? LearningBit() | LatchBit() : 0;
  // Firmware the driver does not let drive stays latched over any restart.
  if ((reason & FirmwareBit()) != 0) allowed |= FirmwareBit() | LatchBit();
  return reason & ~allowed;
}

bool Program::RestartAllowed(double now) const {
  // Without drivers there is no hw/status and nothing can move: the restart of the step hardware needs IDLE and the
  // restart hold released, as mowbite-host asks for.
  if (HoldRefused()) return false;
  if (HardwareRestart() && !drivers_on_) return world_.state == "IDLE" && !world_.restart_held;
  return Fresh(hardware_at_, now, kFresh) && world_.state == "IDLE" && ReasonsAgainstRestart() == 0;
}

void Program::WantRestart() {
  layer_dirty_ = true;
  restart_wanted_ = true;
  restart_sent_ = -1;
}

bool Program::TakeRestart(double now) {
  if (!restart_wanted_ || choice_ || layer_dirty_ || layer_pending_ || changed_ || !writable_ || lock_due_ ||
      !lock_writable_ || (run_ && IsDrive(StepOf(*run_))) || !RestartAllowed(now)) {
    return false;
  }
  restart_wanted_ = false;
  restart_sent_ = now;
  return true;
}

// The driver learns its inputs and no step is at it (stopped, failed, reset, or its record is lost): the program takes
// the learning back and restarts, once. A learning the file kept by hand asks for is not its own.
void Program::TickLearning(double now) {
  if (!learning_ || !layer_set_ || restart_wanted_ || restart_sent_ >= 0) return;
  if (layer_failed_ >= 0 && now - layer_failed_ < kLayerRetry) return;
  if (run_ && IsAssign(StepOf(*run_))) return;
  const auto step = std::find_if(list_.steps.begin(), list_.steps.end(), IsAssign);
  if (step == list_.steps.end()) return;
  const std::string& node = step->Word("node");
  if (!leave_learning_ && layer_.Get(node, mowbite_api::kInputsLearn).is_null()) return;
  leave_learning_ = false;
  layer_.Erase(node, mowbite_api::kInputsLearn);
  WantRestart();
}

// Asks for the release of the emergency of own_ when its time has come; see OwnLatch for the conditions.
void Program::TickRelease(double now) {
  if (!own_) return;
  OwnLatch& own = *own_;
  if (own.until >= 0 && now > own.until) {
    own_.reset();
    return;
  }
  // In SETUP too: a step that moves the wheels releases the emergency its trigger brought.
  const bool standing = world_.state == "IDLE" || world_.state == "SETUP";
  if (!own.confirmed || !Fresh(hardware_at_, now, kFresh) || !standing) return;
  if (own.level) {
    if (world_.state != "IDLE" || !Fresh(imu_at_, now, kFresh)) return;
    if (own.level_since < 0 || now - own.level_since < kLevelTime) return;
  }
  if (!own.held && Signal(own.level ? "lift" : own.role)) return;
  if (now - (own.last_try < 0 ? own.edge : own.last_try) < kReleaseEvery) return;
  own.last_try = now;
  // A latch the step brought itself (silence, driver_end, blade) has no input.
  const std::string what = own.level          ? "the tilt of the step"
                           : own.role.empty() ? "the latch of the step"
                                              : "the input " + own.role;
  release_ = ReleaseRequest{hardware_.latch_count, "setup: " + what + " was checked"};
}

// state: ok, failed, skipped, or open for a step that was stopped or cut off, which the event tells as failed.
void Program::End(const Step& step, const std::string& state, const std::string& reason, const std::string& message,
                  json fields, double wall) {
  const bool stage_done = StageDone(step.stage);
  const bool complete = Complete();
  Record& record = RecordOf(step);
  record.state = state;
  const auto field = [&fields](const char* key) { return fields.contains(key) ? fields[key] : json(); };
  record.result = {{"ok", state == "ok"},
                   {"reason", reason.empty() ? json() : json(reason)},
                   {"message", message.empty() ? json() : json(message)},
                   {"part", field("part")},
                   {"skip", field("skip")},
                   {"note", field("note")},
                   {"t", std::floor(wall)},
                   {"attempt", record.attempt},
                   {"firmware", FirmwareText()}};
  json details = {{"step", step.id}, {"state", state == "open" ? "failed" : state}, {"attempt", record.attempt}};
  if (!reason.empty()) {
    const mowbite_api::Rating rating = mowbite_api::RateReason(kStepEvent, reason);
    details["reason"] = reason;
    details["message"] = message;
    details["severity"] = rating.severity;
    details["resume"] = rating.resume;
  }
  for (const auto& item : fields.items()) {
    if (!item.value().is_null()) details[item.key()] = item.value();
  }
  events_.push_back({kStepEvent, std::move(details)});
  // The measurement of firmware never touches the lock: its runs decide on measured_firmware.
  const bool safety = !step.firmware && mowbite_api::FindSetupCheck(step.check)->safety;
  if (safety && state == "failed" && mowbite_api::SetupClosesLock(step.check, reason)) {
    CloseLock(step, reason, fields, wall);
  }
  if (safety && state == "failed") ReopenSummary();
  if (state == "ok" && !step.firmware) ReleaseLock(step);
  if (step.firmware && step.check != "firmware") NoteMeasured(step, state, reason, message, fields, wall);
  if (!stage_done && StageDone(step.stage)) {
    events_.push_back({"SETUP", {{"what", "stage_done"}, {"stage", step.stage}}});
  }
  if (!complete && Complete()) events_.push_back({"SETUP", {{"what", "complete"}}});
  Changed();
}

void Program::Pass(const Step& step, double now, double wall) {
  Record& record = RecordOf(step);
  if (IsRun(step)) {
    record.values = Values(step, now, true);
    record.parts = json(std::vector<std::string>(step.parts.size(), "ok"));
    if (IsAssign(step)) record.assign = nullptr;
    if (IsSummary(step) || IsHardware(step) || step.check == "firmware") record.applied = nullptr;
    EndRun(now);
  }
  End(step, "ok", "", "", {}, wall);
}

void Program::Fail(const std::string& reason, const std::string& message, json fields, double now, double wall) {
  const Step& step = StepOf(*run_);
  Record& record = RecordOf(step);
  const bool stopped = reason == "STOPPED";
  // Stopped, or the action of the part was not done: the step is open again.
  const bool open = stopped || reason == "NOT_DONE";
  record.values = Values(step, now, true);
  // A step inputs_assign is in a part only while it asks for its line.
  const bool in_part = !IsAssign(step) || run_->assign == Assign::kPart || run_->assign == Assign::kAsk;
  if (!step.parts.empty() && in_part && run_->part < step.parts.size()) {
    run_->part_states[run_->part] = open ? "open" : "failed";
    if (!stopped) fields["part"] = step.parts[run_->part].id;
  }
  if (!step.parts.empty()) record.parts = run_->part_states;
  EndRun(now);
  End(step, open ? "open" : "failed", reason, message, std::move(fields), wall);
}

void Program::LoadLock(const std::optional<std::string>& text, double wall) {
  const uint32_t kept = lock_.failures;
  lock_ = mowbite_hold::LockRecord();
  lock_.failures = kept;
  const auto record = text ? mowbite_hold::ParseSafetyLock(*text) : std::nullopt;
  mowbite_hold::LockCause reset;
  reset.reset = true;
  reset.t = static_cast<int64_t>(std::floor(wall));
  if (text && !record) {
    // Nothing tells which check failed: closed until a summary passes.
    reset.reason = "UNREADABLE";
    lock_.causes.push_back(reset);
    lock_due_ = true;
  }
  if (record) {
    lock_.failures = std::max(kept, record->failures);
    bool reset_due = false;
    bool changed = kept > record->failures;
    for (const auto& cause : record->causes) {
      if (cause.reset) {
        reset_due = true;
        reset.reason = cause.reason;
        reset.t = cause.t;
        continue;
      }
      const Step* step = list_.Find(cause.step);
      const mowbite_api::SetupCheck* check = step ? mowbite_api::FindSetupCheck(step->check) : nullptr;
      if (!check || !check->safety) {
        // No step of the list can take it out: the step list changed under a failed check.
        reset_due = changed = true;
        continue;
      }
      lock_.causes.push_back(cause);
    }
    if (reset_due) {
      if (reset.reason.empty()) reset.reason = "RESET";
      lock_.causes.push_back(reset);
    }
    lock_due_ = changed;
  }
  RestoreCauses();
}

// The cause of a failure whose lock file was not written before the OS stopped, or that a way back took away. The
// count of the record has the failure already; a record without one counts it once.
void Program::RestoreCauses() {
  for (const Step& step : list_.steps) {
    const Record& record = records_.at(step.id);
    if (step.firmware || record.state != "failed" || !record.result.is_object()) continue;
    const json reason = record.result.value("reason", json());
    if (!reason.is_string() || !mowbite_api::SetupClosesLock(step.check, reason.get<std::string>())) continue;
    const bool there = std::any_of(lock_.causes.begin(), lock_.causes.end(),
                                   [&step](const auto& cause) { return !cause.reset && cause.step == step.id; });
    if (there) continue;
    mowbite_hold::LockCause cause;
    cause.step = step.id;
    cause.reason = reason.get<std::string>();
    const json part = record.result.value("part", json());
    if (part.is_string()) cause.part = part.get<std::string>();
    const json t = record.result.value("t", json());
    if (t.is_number()) cause.t = static_cast<int64_t>(t.get<double>());
    const json firmware = record.result.value("firmware", json());
    if (firmware.is_string()) cause.firmware = firmware.get<std::string>();
    lock_.causes.push_back(std::move(cause));
    lock_.failures = std::max<uint32_t>(lock_.failures, 1);
    lock_due_ = true;
  }
}

std::optional<std::string> Program::TakeLock() {
  if (!lock_due_) return std::nullopt;
  lock_due_ = false;
  return lock_.causes.empty() ? std::string() : mowbite_hold::SafetyLockText(lock_);
}

void Program::LockWritten(bool written) {
  lock_writable_ = written;
  if (!written) lock_due_ = true;
}

void Program::CloseLock(const Step& step, const std::string& reason, const json& fields, double wall) {
  auto& causes = lock_.causes;
  causes.erase(std::remove_if(causes.begin(), causes.end(),
                              [&step](const auto& cause) { return !cause.reset && cause.step == step.id; }),
               causes.end());
  mowbite_hold::LockCause cause;
  cause.step = step.id;
  cause.reason = reason;
  if (fields.contains("part") && fields["part"].is_string()) cause.part = fields["part"].get<std::string>();
  if (fields.contains("value") && fields["value"].is_number()) cause.value = fields["value"].get<double>();
  if (fields.contains("limit") && fields["limit"].is_number()) cause.limit = fields["limit"].get<double>();
  cause.t = static_cast<int64_t>(std::floor(wall));
  cause.firmware = FirmwareText();
  causes.push_back(std::move(cause));
  ++lock_.failures;
  lock_due_ = true;
  // The emergency stays for the user to release: an own release could take the latch of mowbite_safety with it.
  own_.reset();
  release_.reset();
  events_.push_back({"SETUP", {{"what", "safety_closed"}, {"step", step.id}, {"cause", reason}}});
}

void Program::ReleaseLock(const Step& step) {
  auto& causes = lock_.causes;
  if (IsSummary(step)) {
    // A passed summary takes every reset away; the causes of safety steps it had none of.
    const auto end = std::remove_if(causes.begin(), causes.end(), [](const auto& cause) { return cause.reset; });
    if (end != causes.end()) lock_due_ = true;
    causes.erase(end, causes.end());
    if (LockOpen()) {
      events_.push_back({"SETUP", {{"what", "safety_opened"}, {"date", capabilities_.safety_measurement_date}}});
    }
    return;
  }
  const auto end = std::remove_if(causes.begin(), causes.end(),
                                  [&step](const auto& cause) { return !cause.reset && cause.step == step.id; });
  if (end == causes.end()) return;
  causes.erase(end, causes.end());
  lock_due_ = true;
  if (LockOpen()) events_.push_back({"SETUP", {{"what", "safety_opened"}}});
}

void Program::CloseWithReset(double wall) {
  if (std::any_of(lock_.causes.begin(), lock_.causes.end(), [](const auto& c) { return c.reset; })) return;
  mowbite_hold::LockCause cause;
  cause.reset = true;
  cause.reason = "RESET";
  cause.t = static_cast<int64_t>(std::floor(wall));
  lock_.causes.push_back(std::move(cause));
  lock_due_ = true;
}

bool Program::ScheduleReady() const {
  const auto dock_test = records_.find("dock_test");
  const bool required = std::all_of(list_.steps.begin(), list_.steps.end(), [this](const Step& step) {
    return !Required(step) || records_.at(step.id).state == "ok";
  });
  return LockOpen() && required && dock_test != records_.end() && dock_test->second.state == "ok";
}

bool Program::LockOpen() const {
  return !capabilities_.safety_measurement_date.empty() && lock_.causes.empty();
}

json Program::SafetyState() const {
  const std::string& date = capabilities_.safety_measurement_date;
  json closed = json::array();
  bool failed = false;
  for (const auto& cause : lock_.causes) {
    failed = failed || !cause.reset;
    if (closed.size() >= static_cast<size_t>(mowbite_api::kSetupMaxClosed)) continue;
    closed.push_back({{"step", cause.reset ? json() : json(cause.step)},
                      {"part", cause.part.empty() ? json() : json(cause.part)},
                      {"reason", cause.reason},
                      {"t", cause.t}});
  }
  json why;
  if (!LockOpen()) {
    why = lock_.causes.empty() ? "NO_SAFETY_MEASUREMENT" : failed ? "CHECK_FAILED" : "RESET";
  }
  const std::string source = SafetySource();
  json firmware;
  const Step* summary = SummaryStep();
  if (source == "program" && summary) {
    const Record& record = records_.at(summary->id);
    const json text = record.result.is_object() ? record.result.value("firmware", json()) : json();
    if (record.state == "ok" && text.is_string() && !text.get<std::string>().empty()) firmware = text;
  }
  return {{"open", LockOpen()},
          {"date", date.empty() ? json() : json(date)},
          {"firmware", std::move(firmware)},
          {"other_firmware", OtherFirmware()},
          {"why", std::move(why)},
          {"source", source.empty() ? json() : json(source)},
          {"closed", std::move(closed)},
          {"firmware_source", FirmwareSource()}};
}

bool Program::CanAsk(const Step& step) {
  return step.check == "input" || step.check == "imu" || step.check == "stop_moving" || step.check == "ground" ||
         step.check == "blade";
}

void Program::AskPressed(const std::string& reason, json fields, double now, double wall) {
  Run& run = *run_;
  run.pressed_at = now;
  run.pressed_wall = wall;
  run.pressed_reason = reason;
  run.pressed_fields = std::move(fields);
  if (IsDrive(StepOf(run))) EnterDrive(Drive::kAsk, now, wall);
  Changed();
}

void Program::TickPressed(double now, double wall) {
  if (now - run_->pressed_at <= mowbite_api::kSetupPressedTime) return;
  Fail("NOT_DONE", "No answer whether the action was done", json::object(), now, wall);
}

std::optional<Refusal> Program::AnswerPressed(const Step& step, const json& params, double now, double wall) {
  const std::string& name = mowbite_api::SetupPressed().id;
  const json none = json::object();
  const json& values = params.contains("values") && params["values"].is_object() ? params["values"] : none;
  const std::string answer =
      values.size() == 1 && values.contains(name) && values[name].is_string() ? values[name].get<std::string>() : "";
  if (!mowbite_api::FindSetupName(mowbite_api::SetupPressedValues(), answer)) {
    return Refuse("INVALID_VALUE", step.id + " takes " + name + " alone, yes or no", {{"name", name}});
  }
  if (answer == "no") {
    Fail("NOT_DONE", "The action was not done", json::object(), now, wall);
    return std::nullopt;
  }
  const std::string reason = run_->pressed_reason;
  json fields = run_->pressed_fields;
  Fail(reason, "The action was done and the step saw nothing of it", std::move(fields), now, wall);
  return std::nullopt;
}

std::optional<Refusal> Program::Common(const json& params, const Step** step) const {
  if (!params.is_object()) return BadParam("params", "The params are no object");
  if (step) {
    if (!params.contains("step") || !params["step"].is_string()) return BadParam("step", "step is missing or no text");
    const std::string id = params["step"].get<std::string>();
    *step = list_.Find(id);
    if (!*step) return Refuse("UNKNOWN_STEP", "No step " + id, {{"step", id}});
  }
  if (!params.contains("version") || !params["version"].is_number_integer()) {
    return BadParam("version", "version is missing or no whole number");
  }
  if (params["version"].get<int64_t>() != version_) {
    return Refuse("VERSION", "The setup is at version " + std::to_string(version_) + " now: read it again",
                  {{"version", version_}});
  }
  if (!writable_) return Refuse("STORAGE_NOT_WRITABLE", "setup.json cannot be written", {{"file", "setup.json"}});
  if (!lock_writable_) {
    return Refuse("STORAGE_NOT_WRITABLE", std::string(mowbite_hold::kSafetyLockFile) + " cannot be written",
                  {{"file", mowbite_hold::kSafetyLockFile}});
  }
  return std::nullopt;
}

std::optional<Refusal> Program::Start(const json& params, double now, double wall, const Caller& by) {
  const Step* found = nullptr;
  if (auto refusal = Common(params, &found)) return refusal;
  const Step& step = *found;
  if (settings_due_ && layer_failed_ >= 0) return Refuse("STORAGE_NOT_WRITABLE", kResetNotDone);
  if (auto refusal = ChoiceWaits()) return refusal;
  for (const auto& item : params.items()) {
    if (item.key() != "step" && item.key() != "version" && item.key() != "confirm") {
      return BadParam(item.key(), item.key() + " is no param of setup.start");
    }
  }
  if (!step.start) return Refuse("WRONG_METHOD", step.id + " is not begun with setup.start");
  if (run_) return Refuse("BUSY", StepOf(*run_).id + " is running", {{"step", StepOf(*run_).id}});
  if (step.firmware) {
    const auto problems = MeasureProblems(step);
    if (!problems.empty()) return problems.front();
  }
  if (!NeedsMet(step)) {
    json needs = json::array();
    for (const auto& need : step.needs) {
      if (records_.at(need).state != "ok") needs.push_back(need);
    }
    return Refuse("LOCKED", step.id + " needs other steps first", {{"needs", needs}});
  }
  if (IsDrive(step)) {
    const auto problems = DriveProblems(step, now);
    if (!problems.empty()) return problems.front();
  }
  if (IsSummary(step)) {
    const auto problems = SummaryProblems(now);
    if (!problems.empty()) return problems.front();
  }
  if (IsHardware(step)) {
    const auto problems = HardwareProblems();
    if (!problems.empty()) return problems.front();
  }
  if (step.kind == "measure" && !world_.state.empty() && world_.state != "IDLE") {
    return Refuse("BUSY", "The mower is in " + world_.state, {{"state", world_.state}});
  }
  if (step.kind == "measure" && learning_) return Refuse("BUSY", "The driver learns its inputs");
  if (step.kind == "measure") {
    if (auto refusal = WaitRefused()) return refusal;
  }
  if (IsAssign(step)) {
    if (auto refusal = AssignRefused(now)) return refusal;
  }
  std::set<std::string> confirmed;
  if (params.contains("confirm")) {
    if (!params["confirm"].is_array()) return BadParam("confirm", "confirm is no list");
    for (const auto& point : params["confirm"]) {
      if (!point.is_string()) return BadParam("confirm", "confirm lists names of points");
      confirmed.insert(point.get<std::string>());
    }
  }
  json missing = json::array();
  for (const Named& point : step.confirm) {
    if (!confirmed.count(point.id)) missing.push_back(point.id);
  }
  if (!missing.empty()) return Refuse("CONFIRM_MISSING", "Points to confirm are missing", {{"missing", missing}});
  if ((step.check == "board" || step.check == "input") && !Fresh(hardware_at_, now, kFresh)) {
    return Refuse("DRIVER_MISSING", "The driver of the platform reports no status");
  }
  // A driver that does not allow the blade yet: this start writes allow_blade and restarts the OS, the next one runs.
  if (IsBlade(step) && AllowBlade(step)) return std::nullopt;
  if (step.firmware && StartMeasure(step, wall)) return std::nullopt;

  Record& record = RecordOf(step);
  ++record.attempt;
  record.values = json::array();
  record.parts = json::array();
  if (step.check == "confirm") {
    Pass(step, now, wall);
    return std::nullopt;
  }
  record.state = "running";
  Run run;
  run.step = static_cast<size_t>(&step - list_.steps.data());
  run.began = now;
  run.wall_began = wall;
  run.link_errors_first = hardware_.link_errors;
  run.part_states.assign(step.parts.size(), "open");
  run.measured.assign(step.parts.size(), std::nullopt);
  run.stage_began = now;
  run.starter = by;
  run_ = std::move(run);
  if (step.check == "firmware") {
    BeginFirmware(step, now, wall);
  } else if (step.firmware) {
    // The driver lets it measure first (TickOpening).
    run_->opening = true;
  } else if (IsAssign(step)) {
    // The driver starts again learning; the step goes on after that restart.
    record.assign = {{"phase", "learn"}, {"parts", json::object()}};
    layer_.Set(step.Word("node"), mowbite_api::kInputsLearn, true);
    leave_learning_ = false;
    WantRestart();
  } else if (IsDrive(step)) {
    BeginDrive(now, wall);
  } else if (IsSummary(step)) {
    BeginSummary(step, wall);
  } else if (IsHardware(step)) {
    BeginHardware(step, wall);
  } else if (!step.parts.empty()) {
    BeginPart(now, wall);
  }
  Changed();
  return std::nullopt;
}

std::optional<Refusal> Program::AssignRefused(double now) const {
  if (layer_set_ && !inputs_known_) {
    return Refuse("DRIVER_MISSING", "The driver of the platform reports no status or no inputs");
  }
  return RestartRefused(now);
}

std::optional<Refusal> Program::RestartRefused(double now) const {
  if (!layer_set_) {
    return Refuse("STORAGE_NOT_WRITABLE", "No data_dir for the settings of the setup program",
                  {{"file", "setup.yaml"}});
  }
  if (!Fresh(hardware_at_, now, kFresh)) {
    return Refuse("DRIVER_MISSING", "The driver of the platform reports no status or no inputs");
  }
  if (auto held = HoldRefused()) return held;
  if (world_.state != "IDLE") return Refuse("BUSY", "The mower is not in IDLE", {{"state", world_.state}});
  if (hardware_.emergency_reason != 0) {
    return Refuse("EMERGENCY", "An emergency stands: " + mowbite_api::EmergencyNames(
                                   static_cast<int>(hardware_.emergency_reason)));
  }
  return std::nullopt;
}

std::optional<Refusal> Program::Answer(const json& params, double now, double wall, const Caller& by) {
  const Step* found = nullptr;
  if (auto refusal = Common(params, &found)) return refusal;
  const Step& step = *found;
  if (IsRun(step) && run_->pressed_at >= 0) return AnswerPressed(step, params, now, wall);
  if (IsRun(step) && AsksGoOn()) return AnswerGoOn(step, params, now, wall, by);
  // A step inputs_assign that runs takes the answer to its question, one that is ok the delays of its lines.
  if (IsAssign(step)) {
    return RecordOf(step).state == "ok" ? AnswerDelays(step, params, now, wall) : AnswerAssign(step, params);
  }
  if (step.check == "wheels") return AnswerWheel(step, params, now, by);
  if (step.check == "driving_values") return AnswerDriving(step, params, now, wall);
  if (step.check != "choice" && step.check != "number") {
    return Refuse("WRONG_METHOD", step.id + " takes no setup.answer");
  }
  if (run_ && !step.value_params.empty()) {
    return Refuse("BUSY", StepOf(*run_).id + " is running", {{"step", StepOf(*run_).id}});
  }
  if (!NeedsMet(step)) return Refuse("LOCKED", step.id + " needs other steps first", {{"needs", step.needs}});
  const std::string& name = step.Word("name");
  if (!params.contains("values") || !params["values"].is_object()) return BadParam("values", "values is no object");
  const json& values = params["values"];
  if (values.size() != 1 || !values.contains(name)) {
    return Refuse("INVALID_VALUE", step.id + " takes the value " + name + " alone", {{"name", name}});
  }
  const json& value = values[name];
  bool valid = false;
  if (step.check == "choice") {
    const auto& allowed = step.lists.at("values");
    valid = value.is_string() && std::find(allowed.begin(), allowed.end(), value.get<std::string>()) != allowed.end();
  } else {
    valid = value.is_number() && value.get<double>() >= step.Number("min") && value.get<double>() <= step.Number("max");
  }
  if (!valid) return Refuse("INVALID_VALUE", name + " is no value " + step.id + " takes", {{"name", name}});
  Record& record = RecordOf(step);
  const json before = ChoiceParams();
  // Loosened for the mower chosen before.
  if (!step.value_params.empty() && record.answers.value(name, json()) != value) DropLoosened();
  ++record.attempt;
  record.answers = {{name, value}};
  Pass(step, 0, wall);
  if (!step.value_params.empty() && MeasuredOf(before) != MeasuredOf(ChoiceParams())) GeometryChanged(wall);
  return std::nullopt;
}

void Program::DropLoosened() {
  for (const Step& step : list_.steps) {
    Record& record = RecordOf(step);
    for (const std::string& id : record.loosened) record.answers.erase(id);
    record.loosened.clear();
  }
}

void Program::DropRefused() {
  if (ValuesWait()) return;
  const json wanted = MeasuredOf(ChoiceParams());
  for (const auto& [id, has] : driving_) {
    const auto& value = *mowbite_api::FindSetupName(mowbite_api::SetupDrivingValues(), id);
    const json want = wanted.value(value.node, json::object()).value(value.key, json());
    if (has.by_hand || !want.is_number() || std::abs(want.get<double>() - has.now) < 1e-6) continue;
    for (const Step& step : list_.steps) {
      if (step.check != "driving_values") continue;
      RecordOf(step).answers.erase(id);
      RecordOf(step).loosened.erase(id);
    }
    Changed();
  }
}

std::pair<double, double> Program::DrivingRange(const std::string& id) const {
  const DrivingValue& has = driving_.at(id);
  if (has.by_hand) return {has.now, has.now};
  const auto& value = *mowbite_api::FindSetupName(mowbite_api::SetupDrivingValues(), id);
  return {std::min(value.min, has.platform), std::max(value.max, has.platform)};
}

std::optional<Refusal> Program::AnswerDriving(const Step& step, const json& params, double now, double wall) {
  if (run_) return Refuse("BUSY", StepOf(*run_).id + " is running", {{"step", StepOf(*run_).id}});
  if (!NeedsMet(step)) return Refuse("LOCKED", step.id + " needs other steps first", {{"needs", step.needs}});
  if (!params.contains("values") || !params["values"].is_object()) return BadParam("values", "values is no object");
  const json& values = params["values"];
  if (values.empty()) return BadParam("values", "values names no value");
  const auto& shown = step.lists.at("values");
  const bool given = RecordOf(step).state == "ok";
  json answers = given ? RecordOf(step).answers : json::object();
  std::set<std::string> loosened = given ? RecordOf(step).loosened : std::set<std::string>();
  std::string looser;
  for (const auto& item : values.items()) {
    const bool takes = driving_.count(item.key()) && item.value().is_number() &&
                       std::find(shown.begin(), shown.end(), item.key()) != shown.end();
    const double number = takes ? item.value().get<double>() : 0;
    if (!takes || number < DrivingRange(item.key()).first || number > DrivingRange(item.key()).second) {
      return Refuse("INVALID_VALUE", item.key() + " is no value " + step.id + " takes", {{"name", item.key()}});
    }
    // The value of the platform is no answer to keep: an update may make it looser. Nor is a looser one set by hand.
    const DrivingValue& has = driving_.at(item.key());
    const bool above = number > has.platform && !has.by_hand;
    if (number < has.platform || above) {
      answers[item.key()] = number;
    } else {
      answers.erase(item.key());
    }
    if (!above) {
      loosened.erase(item.key());
    } else if (loosened.insert(item.key()).second || number > has.now) {
      looser = looser.empty() ? item.key() : looser;
    }
  }
  if (auto refusal = RestartRefused(now)) return refusal;
  if (!looser.empty()) {
    if (stop_pressed_at_ < 0 || now - stop_pressed_at_ > kStopProof) {
      return Refuse("STOP_NEEDED", looser + " above the value of the platform needs STOP pressed on the mower before",
                    {{"name", looser}, {"within_s", static_cast<int>(kStopProof)}});
    }
    stop_pressed_at_ = -1;
  }
  Record& record = RecordOf(step);
  ++record.attempt;
  record.answers = std::move(answers);
  record.loosened = std::move(loosened);
  Pass(step, 0, wall);
  return std::nullopt;
}

std::string Program::ChoiceOf(const Step& choice) const {
  const Record& record = records_.at(choice.id);
  if (choice.check != "choice" || record.state != "ok") return "";
  const json answer = record.answers.value(choice.Word("name"), json());
  return answer.is_string() ? answer.get<std::string>() : "";
}

bool Program::Required(const Step& step) const {
  for (const Step& choice : list_.steps) {
    if (choice.value_required.empty()) continue;
    const auto required = choice.value_required.find(ChoiceOf(choice));
    if (required == choice.value_required.end()) continue;
    if (std::find(required->second.begin(), required->second.end(), step.id) != required->second.end()) return true;
  }
  return false;
}

bool Program::MaySkip(const Step& step) const {
  return step.skippable && !Required(step);
}

void Program::ReopenRequired() {
  for (const Step& step : list_.steps) {
    if (RecordOf(step).state != "skipped" || MaySkip(step)) continue;
    RecordOf(step) = Record();
    Changed();
  }
}

json Program::ChoiceParams() const {
  json params = json::object();
  for (const Step& step : list_.steps) {
    const std::string answer = ChoiceOf(step);
    if (!answer.empty() && step.value_params.contains(answer)) params.merge_patch(step.value_params[answer]);
    const Record& record = records_.at(step.id);
    if (step.check != "driving_values" || record.state != "ok") continue;
    for (const std::string& id : step.lists.at("values")) {
      const auto has = driving_.find(id);
      const json given = record.answers.value(id, json());
      if (has == driving_.end() || has->second.by_hand || !given.is_number()) continue;
      const auto& value = *mowbite_api::FindSetupName(mowbite_api::SetupDrivingValues(), id);
      const double number = given.get<double>();
      const auto [least, most] = DrivingRange(id);
      if (!(number >= least && number <= (record.loosened.count(id) ? most : has->second.platform))) continue;
      params[value.node][value.key] = number;
      if (!value.below_key.empty()) params[value.node][value.below_key] = number - value.below;
    }
  }
  return params;
}

Layer Program::WithChoices() const {
  Layer layer = layer_;
  // The keys of value_params: those of the list, and those in the file an update took out of it (only value_params
  // writes what MayWrite allows).
  json keys = json::object();
  for (const Step& step : list_.steps) {
    for (const auto& value : step.value_params) keys.merge_patch(value);
  }
  for (const auto& value : mowbite_api::SetupDrivingValues()) {
    if (!driving_.count(value.id)) continue;
    keys[value.node][value.key] = true;
    if (!value.below_key.empty()) keys[value.node][value.below_key] = true;
  }
  const json written = layer.Values();
  for (const auto& node : written.items()) {
    for (const auto& param : node.value().items()) {
      if (IsParam(node.key(), param.key(), param.value())) keys[node.key()][param.key()] = true;
    }
  }
  const json wanted = ChoiceParams();
  for (const auto& node : keys.items()) {
    for (const auto& param : node.value().items()) {
      const json want = wanted.value(node.key(), json::object()).value(param.key(), json());
      if (want.is_null()) {
        layer.Erase(node.key(), param.key());
      } else {
        layer.Set(node.key(), param.key(), want);
      }
    }
  }
  return layer;
}

void Program::TickChoiceParams(double now, double wall) {
  if (!layer_set_ || !writable_ || layer_dirty_ || layer_pending_) return;
  if (layer_failed_ >= 0 && now - layer_failed_ < kLayerRetry) return;
  DropRefused();
  const json before = ChosenOf(layer_);
  Layer layer = WithChoices();
  const json after = ChosenOf(layer);
  // The mower runs with other dimensions or driving values after this restart, whatever changed them: an answer, a
  // step skipped or reset, a list of an update.
  if (MeasuredOf(after) != MeasuredOf(before)) GeometryChanged(wall);
  if (after != before) {
    layer_ = std::move(layer);
    WantRestart();
  } else if (ValuesWait() && !restart_wanted_ && restart_sent_ < 0) {
    // The restart was dropped (a step that ended, setup.reset) or never came.
    restart_wanted_ = true;
  }
}

void Program::GeometryChanged(double wall) {
  const size_t causes = lock_.causes.size();
  bool opened = false;
  for (const Step& step : list_.steps) {
    const mowbite_api::SetupCheck* check = mowbite_api::FindSetupCheck(step.check);
    if (RecordOf(step).state != "ok") continue;
    opened = opened || IsSummary(step);
    if (!check || !check->safety || step.firmware) continue;
    RecordOf(step) = Record();
    opened = true;
  }
  ReopenSummary();
  CloseMeasured(wall);
  // On the disk before the new values are (TakeLayer): the next start knows only what the record says. A parameter file
  // that cannot be written comes here with every try, with nothing left to open.
  if (opened || lock_.causes.size() != causes) Changed();
}

// Until hw/capabilities came there may be a date: closed then as well.
void Program::CloseMeasured(double wall) {
  if (!capabilities_known_ || !capabilities_.safety_measurement_date.empty()) CloseWithReset(wall);
}

// accept yes takes the line ask names for its part, no leaves the part waiting for another one.
std::optional<Refusal> Program::AnswerAssign(const Step& step, const json& params) {
  if (!IsRun(step) || run_->assign != Assign::kAsk) return Refuse("WRONG_METHOD", step.id + " asks nothing right now");
  const std::string& name = mowbite_api::SetupAccept().id;
  const json none = json::object();
  const json& values = params.contains("values") && params["values"].is_object() ? params["values"] : none;
  const std::string accept = values.size() == 1 && values.contains(name) && values[name].is_string()
                                 ? values[name].get<std::string>()
                                 : "";
  if (!mowbite_api::FindSetupName(mowbite_api::SetupAcceptValues(), accept)) {
    return Refuse("INVALID_VALUE", step.id + " takes " + name + " alone, yes or no", {{"name", name}});
  }
  Run& run = *run_;
  if (accept == "yes") {
    RecordOf(step).assign["parts"][step.parts[run.part].id] = {{"line", run.proposed},
                                                               {"active_high", run.proposed_high}};
    run.part_states[run.part] = "ok";
    ++run.part;
  }
  run.assign = Assign::kRest;
  run.stage_began = -1;
  Changed();
  return std::nullopt;
}

int Program::DelayOf(const Step& step, const Part& part) const {
  const json& answers = records_.at(step.id).answers;
  const std::string name = mowbite_api::kSetupDelayPrefix + part.id;
  if (!answers.contains(name) || !answers[name].is_number_integer()) return part.delay_ms;
  return static_cast<int>(std::clamp<int64_t>(answers[name].get<int64_t>(), 0, part.delay_ms));
}

// The delays of lines the step found, each a whole number of ms up to the one of its part: never longer than the
// platform gives. The table goes into the parameter file again and the OS restarts with it, as at the end of the
// step; the steps of the inputs are open again after it.
std::optional<Refusal> Program::AnswerDelays(const Step& step, const json& params, double now, double wall) {
  if (run_) return Refuse("BUSY", StepOf(*run_).id + " is running", {{"step", StepOf(*run_).id}});
  if (!params.contains("values") || !params["values"].is_object()) return BadParam("values", "values is no object");
  const json& values = params["values"];
  if (values.empty()) return BadParam("values", "values names no delay");
  bool changes = false;
  for (const auto& item : values.items()) {
    const auto part = std::find_if(step.parts.begin(), step.parts.end(), [&item](const Part& part) {
      return mowbite_api::kSetupDelayPrefix + part.id == item.key();
    });
    const json& value = item.value();
    if (part == step.parts.end() || !value.is_number_integer() || value.get<int64_t>() < 0 ||
        value.get<int64_t>() > part->delay_ms) {
      return Refuse("INVALID_VALUE", item.key() + " is no delay " + step.id + " takes", {{"name", item.key()}});
    }
    changes = changes || value.get<int64_t>() != DelayOf(step, *part);
  }
  if (!changes) return std::nullopt;
  if (auto refusal = AssignRefused(now)) return refusal;
  const std::string& node = step.Word("node");
  const json lines = layer_.Get(node, mowbite_api::kInputsLines);
  const json levels = layer_.Get(node, mowbite_api::kInputsActiveHigh);
  const json roles = layer_.Get(node, mowbite_api::kInputsRoles);
  // The table of these parts, in their order: one of another step list is found anew.
  bool fits = lines.is_array() && levels.is_array() && roles.is_array() && lines.size() == step.parts.size() &&
              levels.size() == lines.size() && roles.size() == lines.size();
  for (size_t i = 0; fits && i < step.parts.size(); ++i) fits = roles[i] == step.parts[i].role;
  if (!fits) return Refuse("WRONG_METHOD", "The parameter file holds no table of " + step.id + ": do the step again");
  Record& record = RecordOf(step);
  for (const auto& item : values.items()) record.answers[item.key()] = item.value();
  record.assign = {{"phase", "apply"}, {"parts", json::object()}};
  for (size_t i = 0; i < step.parts.size(); ++i) {
    record.assign["parts"][step.parts[i].id] = {{"line", lines[i]}, {"active_high", levels[i]}};
  }
  ++record.attempt;
  record.state = "running";
  run_ = AssignRun(step, true, wall);
  FinishAssign(now, wall);
  return std::nullopt;
}

std::optional<Refusal> Program::Skip(const json& params, double wall) {
  const Step* found = nullptr;
  if (auto refusal = Common(params, &found)) return refusal;
  const Step& step = *found;
  if (!MaySkip(step)) return Refuse("NOT_SKIPPABLE", step.id + " cannot be skipped");
  // Values that change under a running step would let it pass with the ones before.
  if (IsRun(step) || (run_ && (step.check == "driving_values" || !step.value_params.empty()))) {
    return Refuse("BUSY", StepOf(*run_).id + " is running", {{"step", StepOf(*run_).id}});
  }
  if (!params.contains("reason") || !params["reason"].is_string()) return BadParam("reason", "reason is no text");
  const std::string reason = params["reason"].get<std::string>();
  const bool known = std::any_of(step.skip_reasons.begin(), step.skip_reasons.end(),
                                 [&reason](const Named& named) { return named.id == reason; });
  if (!known) return Refuse("INVALID_VALUE", reason + " is no reason to skip " + step.id, {{"name", "reason"}});
  std::string note;
  if (params.contains("note")) {
    if (!params["note"].is_string()) return BadParam("note", "note is no text");
    note = params["note"].get<std::string>();
  }
  if (note.size() > static_cast<size_t>(mowbite_api::kSetupMaxSkipText) || (reason == "other" && note.empty())) {
    return Refuse("INVALID_VALUE", "note is missing with other, or too long", {{"name", "note"}});
  }
  json fields = {{"skip", reason}};
  if (!note.empty()) fields["note"] = note;
  End(step, "skipped", "", "", std::move(fields), wall);
  return std::nullopt;
}

std::optional<Refusal> Program::Abort(const json& params, double now, double wall) {
  if (!params.is_null() && !params.is_object()) return BadParam("params", "The params are no object");
  if (!run_) return std::nullopt;
  if (params.is_object() && params.contains("step")) {
    if (!params["step"].is_string()) return BadParam("step", "step is no text");
    const std::string& running = StepOf(*run_).id;
    if (params["step"].get<std::string>() != running) {
      return Refuse("BUSY", running + " is running, not " + params["step"].get<std::string>(), {{"step", running}});
    }
  }
  Fail("STOPPED", "Stopped by setup.abort", json::object(), now, wall);
  return std::nullopt;
}

std::optional<Refusal> Program::Reset(const json& params, double wall) {
  if (auto refusal = Common(params, nullptr)) return refusal;
  if (run_ && IsAssign(StepOf(*run_))) {
    // Should the driver learn already, TickLearning restarts it; a learning that waited for its restart is taken back.
    leave_learning_ = true;
    ForgetLearning(StepOf(*run_));
  }
  if (run_ && IsDrive(StepOf(*run_))) EndMotion(StepOf(*run_));
  restart_wanted_ = false;
  restart_sent_ = -1;
  run_.reset();
  own_.reset();
  measure_left_ = 0;
  release_.reset();
  ResetSettings(wall);
  for (auto& [id, record] : records_) record = Record();
  run_link_ = LinkSum();
  link_ids_.clear();
  MarkPlatform();
  MarkHardware();
  reached_.clear();
  events_.push_back({"SETUP", {{"what", "reset"}}});
  Changed();
  return std::nullopt;
}

void Program::BeginPart(double now, double wall) {
  Run& run = *run_;
  run.part_began = now;
  run.part_wall = wall;
  run.phase = Phase::kRest;
  run.edge = 0;
  run.released = 0;
  run.fall_stamp = -1;
  run.latched_since = -1;
  run.other.clear();
  run.part_lines.clear();
  run.repeated = false;
  run.yaw = 0;
  run.part_states[run.part] = "waiting";
}

void Program::PartDone(double now, double wall) {
  Run& run = *run_;
  const Step& step = StepOf(run);
  run.part_states[run.part] = "ok";
  run.lines.insert(run.part_lines.begin(), run.part_lines.end());
  if (run.part + 1 == step.parts.size()) {
    // With hw/inputs every line of the roles of the step has switched once by now: a dead contact of a pair shows.
    json silent = json::array();
    if (step.check == "input") {
      std::set<std::string> asked;
      for (const Part& part : step.parts) {
        for (const Line* line : LinesOf(part.role)) {
          if (!run.lines.count(line->name) && asked.insert(line->name).second) silent.push_back(line->name);
        }
      }
    }
    if (silent.empty() && NextRound(now, wall)) {
      BeginPart(now, wall);
    } else if (silent.empty()) {
      Pass(step, now, wall);
    } else {
      Fail("LINE_SILENT", "Lines of the step did not switch: " + silent.dump(), {{"lines", silent}}, now, wall);
    }
    return;
  }
  ++run.part;
  BeginPart(now, wall);
}

void Program::Tick(double now, double wall) {
  since_tick_ = ticked_ < 0 ? 0 : now - ticked_;
  ticked_ = now;
  TrackWorld(now);
  JudgeProof();
  // The firmware the run measures changed under it: the run does not count.
  // Only once the driver knows its firmware again: a new driver reports none for a while.
  json* measuring = CurrentRun();
  if (measuring && capabilities_known_ && !capabilities_.firmware_source.empty() &&
      (*measuring)["entry"] != FirmwareEntry()) {
    EndMeasureRun("aborted", "FIRMWARE_CHANGED", wall);
    if (run_ && StepOf(*run_).firmware) {
      Fail("FIRMWARE_CHANGED", "The firmware or the device id changed during the run", json::object(), now, wall);
    }
    Changed();
  }
  TickClears(now);
  if (run_ && run_->opening) {
    TickOpening(now, wall);
  } else if (run_ && MeasureClosed()) {
    Fail("NOT_OPENED", "The driver ended the measurement", json::object(), now, wall);
  } else if (run_ && run_->pressed_at >= 0 && !IsDrive(StepOf(*run_))) {
    TickPressed(now, wall);
  } else if (run_) {
    const std::string& check = StepOf(*run_).check;
    if (check == "board") TickBoard(now, wall);
    if (check == "input") TickInput(now, wall);
    if (check == "imu") TickImu(now, wall);
    if (check == "position") TickPosition(now, wall);
    if (check == "inputs_assign") TickAssign(now, wall);
    if (check == "summary") TickSummary(now, wall);
    if (check == "hardware") TickHardware(now, wall);
    if (check == "link") TickLink(now, wall);
    if (check == "latch") TickLatch(now, wall);
    if (check == "firmware") TickFirmware(now, wall);
    if (run_ && IsDrive(StepOf(*run_))) TickDrive(now, wall);
  }
  if (restart_sent_ >= 0 && !run_ && now - restart_sent_ > kRestartLost) restart_sent_ = -1;
  if (!layer_dirty_ && !layer_pending_ && (layer_failed_ < 0 || now - layer_failed_ >= kLayerRetry)) {
    if (settings_due_) settings_due_ = EraseSettings();
    RevokeFailed();
  }
  TickLearning(now);
  TickChoiceParams(now, wall);
  TickRelease(now);
  ReopenRequired();
  TickWaiting(wall);
  TickFirmwareNote();
}

json Program::BoardValues(const Run& run, const Step& step, double elapsed, bool final) const {
  const auto judged = [final](bool ok) { return final ? json(ok) : json(); };
  const auto board = [](const std::string& id, json value, json min, json max, json ok) {
    return Measured("board", id, std::move(value), std::move(min), std::move(max), std::move(ok));
  };
  json values = json::array();
  const double rate = run.status_count / std::max(elapsed, 0.1);
  values.push_back(board("status_rate", Rounded(rate, 10), step.Number("status_rate"), nullptr,
                         judged(rate >= step.Number("status_rate"))));
  bool firmware =
      capabilities_known_ && !capabilities_.firmware.empty() && !(hardware_.emergency_reason & FirmwareBit());
  for (const auto& entry : capabilities_.firmware) firmware = firmware && !entry.second.empty();
  values.push_back(board("firmware", FirmwareText(), nullptr, nullptr, judged(firmware)));
  const double errors = static_cast<double>(hardware_.link_errors - run.link_errors_first);
  values.push_back(board("link_errors", errors, nullptr, step.Number("link_errors"),
                         judged(errors <= step.Number("link_errors"))));
  values.push_back(board("inputs", Joined(run.inputs_seen), nullptr, nullptr, judged(run.inputs_seen.empty())));
  values.push_back(board("motors", Joined(run.motors_down), nullptr, nullptr, judged(run.motors_down.empty())));
  values.push_back(board("battery", hardware_.battery ? json(Rounded(hardware_.battery_percentage, 1)) : json(),
                         step.Number("battery"), nullptr,
                         judged(hardware_.battery && hardware_.battery_percentage >= step.Number("battery"))));
  if (step.Word("imu") == "yes") {
    const double gravity = run.gravity_count > 0 ? run.gravity_sum / run.gravity_count : 0.0;
    values.push_back(board("gravity", run.gravity_count > 0 ? json(Rounded(gravity, 100)) : json(),
                           mowbite_api::kSetupGravityMin, mowbite_api::kSetupGravityMax,
                           judged(run.gravity_count > 0 && gravity >= mowbite_api::kSetupGravityMin &&
                                  gravity <= mowbite_api::kSetupGravityMax)));
  }
  return values;
}

void Program::TickBoard(double now, double wall) {
  const Run& run = *run_;
  const Step& step = StepOf(run);
  if (now - run.began < step.Number("time")) return;
  if (run.status_count == 0) {
    Fail("NO_DATA", "No hw/status while it watched", {{"source", "hw/status"}}, now, wall);
    return;
  }
  if (!capabilities_known_) {
    Fail("NO_DATA", "No hw/capabilities", {{"source", "hw/capabilities"}}, now, wall);
    return;
  }
  if (step.Word("imu") == "yes" && run.gravity_count == 0) {
    Fail("NO_DATA", "No imu/data while it watched", {{"source", "imu/data"}}, now, wall);
    return;
  }
  for (const auto& value : BoardValues(run, step, step.Number("time"), true)) {
    if (value["ok"] == true) continue;
    const std::string id = value["id"];
    json fields = {{"value_id", id}, {"value", value["value"]}, {"unit", value["unit"]}};
    if (!value["min"].is_null()) fields["limit"] = value["min"];
    if (!value["max"].is_null() && id != "gravity") fields["limit"] = value["max"];
    Fail("LIMIT", id + " is not as it has to be", std::move(fields), now, wall);
    return;
  }
  Pass(step, now, wall);
}

void Program::TickInput(double now, double wall) {
  Run& run = *run_;
  const Step& step = StepOf(run);
  const Part& part = step.parts[run.part];
  if (!Fresh(hardware_at_, now, kNoData)) {
    Fail("NO_DATA", "No hw/status any more", {{"source", "hw/status"}}, now, wall);
    return;
  }
  const uint32_t bit = StepEmergencyBits(step.Word("emergency"));
  const bool signal = Signal(part.role);
  const bool latched = bit != 0 && (hardware_.emergency_reason & bit) != 0;
  if (now - run.part_began > step.Number("time")) {
    if (run.repeated) {
      json silent = json::array();
      for (const Line* line : LinesOf(part.role)) {
        if (!run.lines.count(line->name)) silent.push_back(line->name);
      }
      Fail("LINE_SILENT", "Only lines of the parts before switched, not " + silent.dump(), {{"lines", silent}}, now,
           wall);
    } else if (run.phase != Phase::kArmed) {
      // The input came but did not end its part in time, or it or an emergency from before stood all the time, over
      // which no press shows: nothing to ask, the part stays open.
      Fail("NOT_DONE", "The input " + part.role + " or its emergency did not come back in time", json::object(), now,
           wall);
    } else if (run.other.empty()) {
      AskPressed("NOT_SEEN", json::object(), now, wall);
    } else {
      Fail("WRONG_INPUT", "The input " + run.other + " switched, not " + part.role, {{"seen", run.other}}, now, wall);
    }
    return;
  }
  if (step.firmware && (run.phase == Phase::kSwitched || run.phase == Phase::kWatch)) {
    // Measured firmware: a part brings its own input and emergency only; lifting the front may touch the bumper.
    const std::string group = GroupOf(part.role);
    const auto allowed = [&group](const std::string& other) {
      return other == group || (group == "lift" && other == "bumper");
    };
    uint32_t own = InputBits(group);
    if (group == "lift") own |= InputBits("bumper");
    std::string seen;
    for (const auto& other : Groups()) {
      if (!allowed(other) && (Signal(other) || (hardware_.emergency_reason & InputBits(other) & ~own) != 0)) {
        seen = other;
      }
    }
    if (!seen.empty()) {
      Fail("WRONG_INPUT", "The input " + seen + " switched with " + part.role, {{"seen", seen}}, now, wall);
      return;
    }
  }
  // Held too long to count as short: once more, after the release of the emergency it brought.
  if (part.mode == "short_stops" && signal && (run.phase == Phase::kSwitched || run.phase == Phase::kWatch) &&
      now - run.edge >= step.Number("short_max")) {
    run.measured[run.part].reset();
    run.phase = Phase::kRest;
    return;
  }
  switch (run.phase) {
    case Phase::kRest:
      if (!signal && !latched) {
        run.latched_since = -1;
        run.part_lines.clear();
        run.phase = Phase::kArmed;
      }
      break;
    case Phase::kArmed:
      if (signal) {
        run.edge = now;
        run.phase = Phase::kSwitched;
        NoteLines();
        if (Brings(part) && bit != 0) {
          const auto lines = LinesOf(part.role);
          OwnLatch own;
          own.role = part.role;
          own.bit = bit;
          own.held = std::any_of(lines.begin(), lines.end(), [](const Line* line) { return line->held; });
          own.edge = now;
          own_ = own;
          WatchOwnLatch();
        }
        break;
      }
      for (const auto& group : Groups()) {
        if (GroupOf(part.role) != group && Signal(group)) run.other = group;
      }
      if (part.role == "bumper_left" && hardware_.bumper_right) run.other = "bumper_right";
      if (part.role == "bumper_right" && hardware_.bumper_left) run.other = "bumper_left";
      // Measured firmware: another input fails at once, its latched emergency would hide the right one.
      if (step.firmware && !run.other.empty()) {
        Fail("WRONG_INPUT", "The input " + run.other + " switched, not " + part.role, {{"seen", run.other}}, now,
             wall);
        return;
      }
      // An emergency that is on before the input shows is not of this input: wait for its release first.
      if (!latched) {
        run.latched_since = -1;
      } else if (run.latched_since < 0) {
        run.latched_since = now;
      } else if (now - run.latched_since > kLatchLead) {
        run.phase = Phase::kRest;
      }
      break;
    case Phase::kSwitched:
      if (Brings(part)) {
        if (bit == 0) {
          run.phase = Phase::kWatch;
        } else if (latched) {
          run.measured[run.part] = now - run.edge;
          run.phase = Phase::kWatch;
          if (own_) own_->confirmed = true;
          WatchOwnLatch();
        } else if (now - run.edge > step.Number("within")) {
          Fail("NO_EMERGENCY", "No emergency " + step.Word("emergency") + " after the input " + part.role,
               {{"limit", step.Number("within")}}, now, wall);
        }
      } else if (now - run.edge >= step.Number("short_max")) {
        // Held too long to count as short: once more, after the emergency it may have brought is released.
        run.phase = Phase::kRest;
      } else if (latched) {
        Fail("STOPPED_EARLY", "A short switch of " + part.role + " brought the emergency", {}, now, wall);
      } else if (!signal) {
        run.released = now;
        run.phase = Phase::kWatch;
      }
      break;
    case Phase::kWatch:
      if (Brings(part)) {
        if (signal) break;
        // With hw/inputs a part has to bring a line no part before had, as long as its role has one left.
        const auto lines = LinesOf(part.role);
        const auto fresh = [&run](const std::string& name) { return run.lines.count(name) == 0; };
        const bool left = std::any_of(lines.begin(), lines.end(), [&](const Line* line) { return fresh(line->name); });
        if (!left || std::any_of(run.part_lines.begin(), run.part_lines.end(), fresh)) {
          PartDone(now, wall);
        } else {
          run.repeated = true;
          run.phase = Phase::kRest;
        }
      } else if (latched) {
        Fail("STOPPED_EARLY", "A short switch of " + part.role + " brought the emergency", {}, now, wall);
      } else if (now - run.released >= step.Number("within")) {
        PartDone(now, wall);
      }
      break;
  }
}

// The angle of the move since the mower stood at rest (deg), nothing before both gravities are known.
std::optional<double> Program::ImuValue(const Run& run, const std::string& move) const {
  if (move == "turn_left") return run.yaw * kDegrees;
  if (move == "turn_right") return -run.yaw * kDegrees;
  if (run.rest_count == 0 || !run.gravity_known) return std::nullopt;
  const double rest[3] = {run.rest[0] / run.rest_count, run.rest[1] / run.rest_count, run.rest[2] / run.rest_count};
  const double pitch = (std::atan2(run.gravity[0], run.gravity[2]) - std::atan2(rest[0], rest[2])) * kDegrees;
  const double roll = (std::atan2(run.gravity[1], run.gravity[2]) - std::atan2(rest[1], rest[2])) * kDegrees;
  if (move == "front_up") return pitch;
  if (move == "left_up") return roll;
  if (move == "right_up") return -roll;
  return std::max(std::abs(pitch), std::abs(roll));
}

void Program::TickImu(double now, double wall) {
  Run& run = *run_;
  const Step& step = StepOf(run);
  const Part& part = step.parts[run.part];
  if (!Fresh(imu_at_, now, kNoData) && now - run.began > kNoData) {
    Fail("NO_DATA", "No imu/data", {{"source", "imu/data"}}, now, wall);
    return;
  }
  if (run.rest_began < 0 || now - run.rest_began <= kRestTime) {
    // The time of the part counts from the end of the rest.
    run.part_began = now;
    return;
  }
  const bool tilt_stop = part.move == "tilt_stop";
  if (now - run.part_began > step.Number("time")) {
    if (run.phase == Phase::kRest) {
      // It never stood level, or an emergency TILT from before stood all the time: no move could count.
      Fail("NOT_DONE", "The mower did not stand level without an emergency TILT", json::object(), now, wall);
      return;
    }
    // Without an emergency TILT or a move the user may not have done it: the step asks.
    AskPressed(tilt_stop ? "NO_EMERGENCY" : "NOT_SEEN",
               tilt_stop ? json{{"limit", step.Number("time")}} : json::object(), now, wall);
    return;
  }
  const std::optional<double> value = ImuValue(run, part.move);
  if (!value) return;
  const bool turn = IsTurn(part.move);
  const bool tilted = (hardware_.emergency_reason & TiltBit()) != 0;
  if (run.phase == Phase::kRest) {
    bool ready = turn;
    if (tilt_stop) {
      ready = !tilted;
    } else if (!turn) {
      const std::optional<double> level = ImuValue(run, "tilt_stop");
      ready = level && *level < step.Number("tilt") / 3;
    }
    if (ready) run.phase = Phase::kArmed;
    return;
  }
  if (tilt_stop) {
    if (tilted) {
      run.measured[run.part] = *value;
      PartDone(now, wall);
    }
    return;
  }
  const double asked = step.Number(turn ? "turn" : "tilt");
  if (*value >= asked) {
    run.measured[run.part] = *value;
    PartDone(now, wall);
  } else if (*value <= -asked) {
    run.measured[run.part] = *value;
    Fail("WRONG_SIGN", "The IMU shows the move " + part.move + " the other way round", {}, now, wall);
  }
}

void Program::TickPosition(double now, double wall) {
  Run& run = *run_;
  const Step& step = StepOf(run);
  if (run.datum_asked >= 0) {
    if (now - run.datum_asked > kDatumWait) Fail("DATUM", "The map did not answer map/set_datum", {}, now, wall);
    return;
  }
  const bool data = !qualities_.empty() && Fresh(qualities_.back(), now, kNoData);
  if (!data && now - run.began > kNoData) {
    Fail("NO_DATA", "No gps/quality", {{"source", "gps/quality"}}, now, wall);
    return;
  }
  const bool solution = SolutionOk(step);
  const bool accuracy = quality_accuracy_ <= step.Number("accuracy");
  const double rate = QualityRate(now);
  const bool often = rate >= step.Number("rate");
  if (data && solution && accuracy && often) {
    if (run.good_since < 0) run.good_since = now;
    if (now - run.good_since >= step.Number("time") && run.good_count > 0) {
      // The mean of the positions that held is the datum of an empty map; the map keeps one it already has.
      datum_due_ = DatumRequest{run.lat_sum / run.good_count, run.lon_sum / run.good_count,
                                run.height_sum / run.good_count};
      run.datum_asked = now;
      return;
    }
  } else {
    run.good_since = -1;
  }
  if (now - run.began <= step.Number("timeout")) return;
  if (!solution) {
    Fail("NO_RTK", "No position of the solution " + step.Word("solution") + " in time", {}, now, wall);
  } else if (!accuracy) {
    const json fields = {{"value_id", "accuracy"},
                         {"value", Rounded(quality_accuracy_, 1000)},
                         {"limit", step.Number("accuracy")},
                         {"unit", "m"}};
    Fail("LIMIT", "The position is not accurate enough", fields, now, wall);
  } else {
    const json fields = {{"value_id", "rate"},
                         {"value", Rounded(rate, 10)},
                         {"limit", step.Number("rate")},
                         {"unit", "Hz"}};
    Fail("LIMIT", "Positions do not come often enough", fields, now, wall);
  }
}

void Program::TakeLevels() {
  Run& run = *run_;
  run.levels.clear();
  for (const Line& line : lines_) run.levels[line.name] = line.active;
  run.changed.clear();
}

void Program::FailNoLine(const std::string& message, double now, double wall) {
  const json lines = run_->ambiguous;
  if (lines.empty()) {
    Fail("NO_LINE", message, json::object(), now, wall);
  } else {
    Fail("AMBIGUOUS", "More than one line changed: " + lines.dump(), {{"lines", lines}}, now, wall);
  }
}

void Program::EnterAssign(Assign stage, double now) {
  run_->assign = stage;
  run_->stage_began = now;
}

void Program::BeginAssignPart(double now, double wall) {
  Run& run = *run_;
  EnterAssign(Assign::kPart, now);
  run.part_began = now;
  run.part_wall = wall;
  TakeLevels();
  run.first_change = -1;
  run.part_states[run.part] = "waiting";
}

// The table hw/inputs shows is the one the parts found: every line assigned with its role, level and delay.
bool Program::TableApplied(const Step& step) const {
  const json& parts = records_.at(step.id).assign["parts"];
  for (const Part& part : step.parts) {
    if (!parts.contains(part.id)) return false;
    const json& found = parts[part.id];
    const auto line = std::find_if(lines_.begin(), lines_.end(),
                                   [&found](const Line& line) { return found["line"] == line.name; });
    if (line == lines_.end() || !line->assigned || line->role != part.role || line->delay_ms != DelayOf(step, part) ||
        found["active_high"] != line->active_high) {
      return false;
    }
  }
  return true;
}

// The table of the parts goes into the parameter file, without the learning, and the OS restarts with it.
void Program::FinishAssign(double now, double wall) {
  const Step& step = StepOf(*run_);
  Record& record = RecordOf(step);
  json lines = json::array(), levels = json::array(), reasons = json::array(), delays = json::array();
  json roles = json::array();
  for (const Part& part : step.parts) {
    const json& found = record.assign["parts"][part.id];
    lines.push_back(found["line"]);
    levels.push_back(found["active_high"]);
    // The reason of a line as hw/inputs names it: the emergency of its role in small letters.
    std::string reason = mowbite_api::FindSetupName(mowbite_api::SetupRoles(), part.role)->emergency;
    std::transform(reason.begin(), reason.end(), reason.begin(), [](unsigned char c) { return std::tolower(c); });
    reasons.push_back(reason);
    delays.push_back(DelayOf(step, part));
    roles.push_back(part.role);
  }
  const std::string& node = step.Word("node");
  const bool set = layer_.Set(node, mowbite_api::kInputsLines, lines) &&
                   layer_.Set(node, mowbite_api::kInputsActiveHigh, levels) &&
                   layer_.Set(node, mowbite_api::kInputsReasons, reasons) &&
                   layer_.Set(node, mowbite_api::kInputsDelays, delays) &&
                   layer_.Set(node, mowbite_api::kInputsRoles, roles);
  if (!set) {
    Fail("NOT_APPLIED", "The table of the inputs is none a parameter file holds", json::object(), now, wall);
    return;
  }
  layer_.Erase(node, mowbite_api::kInputsLearn);
  // The table is another one from the next start on: only a check of the inputs with it counts, and a lock that
  // is open with a date stays closed until those checks and the summary passed again.
  for (const Step& other : list_.steps) {
    if (other.check == "input") RecordOf(other) = Record();
  }
  ReopenSummary();
  CloseMeasured(wall);
  record.assign["phase"] = "apply";
  EnterAssign(Assign::kRestart, now);
  WantRestart();
  Changed();
}

void Program::TickAssign(double now, double wall) {
  Run& run = *run_;
  const Step& step = StepOf(run);
  if (run.stage_began < 0) run.stage_began = now;
  if (run.began < 0) run.began = now;
  const bool learn = RecordOf(step).assign["phase"] == "learn";
  const double restart_time = step.Number("restart_time");
  // A driver that fell silent, or one that lost the levels of its lines (hw/inputs without a line), shows nothing.
  const bool watches = run.assign != Assign::kRestart && run.assign != Assign::kDriver;
  if (watches && (!Fresh(hardware_at_, now, kNoData) || lines_.empty())) {
    const char* source = lines_.empty() ? "hw/inputs" : "hw/status";
    Fail("NO_DATA", std::string("No ") + source + " any more", {{"source", source}}, now, wall);
    return;
  }
  switch (run.assign) {
    case Assign::kRestart:
      // Still here that long after the restart was asked for: it did not come.
      if (restart_sent_ >= 0 && now - restart_sent_ > restart_time) {
        restart_sent_ = -1;
        Fail("RESTART_FAILED", "The OS did not restart", {{"limit", restart_time}}, now, wall);
      }
      break;
    case Assign::kDriver:
      if (inputs_known_ && Fresh(hardware_at_, now, kFresh) && learning_ == learn && !lines_.empty()) {
        if (learn) {
          EnterAssign(Assign::kQuiet, now);
          TakeLevels();
          break;
        }
        if (TableApplied(step)) {
          Pass(step, now, wall);
          break;
        }
      }
      if (now - run.stage_began > restart_time) {
        // The driver is not as the file of the program asks: the file kept by hand may overrule it.
        json fields = json::object();
        const std::string prefix = step.Word("node") + ".inputs.";
        const auto key = std::find_if(shadowed_.begin(), shadowed_.end(),
                                      [&prefix](const std::string& name) { return name.rfind(prefix, 0) == 0; });
        if (key != shadowed_.end()) fields["key"] = *key;
        Fail("NOT_APPLIED", learn ? "The driver does not learn its inputs" : "hw/inputs does not show the table",
             std::move(fields), now, wall);
      }
      break;
    case Assign::kQuiet:
      if (now - run.stage_began < step.Number("quiet")) break;
      if (!run.changed.empty()) {
        Fail("FLUTTER", "Lines changed while nothing was touched: " + Keys(run.changed).dump(),
             {{"lines", Keys(run.changed)}}, now, wall);
        break;
      }
      run.part = 0;
      BeginAssignPart(now, wall);
      break;
    case Assign::kPart:
      if (!run.changed.empty()) {
        if (run.first_change < 0) run.first_change = now;
        if (now - run.first_change < kAssignSettle) break;
        if (run.changed.size() == 1) {
          run.proposed = run.changed.begin()->first;
          run.proposed_high = run.changed.begin()->second;
          EnterAssign(Assign::kAsk, now);
          Changed();
        } else {
          // More than one line: once more, when all are back.
          run.ambiguous = Keys(run.changed);
          EnterAssign(Assign::kRest, now);
        }
      } else if (now - run.part_began > step.Number("time")) {
        FailNoLine("No line changed in time", now, wall);
      }
      break;
    case Assign::kAsk:
      break;
    case Assign::kRest:
      if (AtRest()) {
        if (run.part == step.parts.size()) {
          FinishAssign(now, wall);
        } else {
          if (run.part_states[run.part] != "waiting") run.ambiguous = json::array();
          BeginAssignPart(now, wall);
        }
      } else if (now - run.stage_began > step.Number("time")) {
        FailNoLine("The lines did not come back to rest", now, wall);
      }
      break;
  }
}

// The steps the OS ends by what it sees: a condition of done_when, the confirmed keys of geometry. The step platform
// follows the choice alone (MarkPlatform).
void Program::TickWaiting(double wall) {
  if (!writable_) return;
  for (const Step& step : list_.steps) {
    if (step.start || !step.automatic || step.check == "platform") continue;
    Record& record = RecordOf(step);
    if (record.state == "ok") {
      // It passed by the values of the platform, and now the user says it is another mower.
      if (record.answers.contains(kAtPlatform) && ChosenOther() && !Confirmed(step)) {
        record.answers = json::object();
        End(step, "open", "OUTDATED", "The dimensions are those of another mower", json::object(), wall);
        GeometryChanged(wall);
        continue;
      }
      if (Reopens(step) && !Met(step)) {
        End(step, "open", "OUTDATED", "What the step waited for no longer holds", json::object(), wall);
      }
      continue;
    }
    if (!NeedsMet(step) || !Met(step)) continue;
    if (step.check == "geometry") {
      record.answers = Confirmed(step) ? json::object() : json{{kAtPlatform, true}};
    }
    ++record.attempt;
    Pass(step, 0, wall);
  }
}

bool Program::ChosenOther() const {
  return ChoiceParams().value("mowbite_logic", json::object()).value("platform_body", json(true)) == json(false);
}

bool Program::KnownMower() const {
  return !ChosenOther() && std::all_of(list_.steps.begin(), list_.steps.end(), [this](const Step& step) {
    return step.value_params.empty() || !ChoiceOf(step).empty();
  });
}

bool Program::Confirmed(const Step& step) const {
  const auto& keys = step.lists.at("keys");
  return std::all_of(keys.begin(), keys.end(),
                     [this](const std::string& key) { return world_.confirmed.count(key) != 0; });
}

bool Program::Met(const Step& step) const {
  if (step.check == "geometry") {
    if (Confirmed(step)) return true;
    const auto& keys = step.lists.at("keys");
    return step.Word("at_platform") == "done" && KnownMower() && !ValuesWait() &&
           std::all_of(keys.begin(), keys.end(), [this](const std::string& key) {
             return world_.confirmed.count(key) != 0 || world_.at_platform.count(key) != 0;
           });
  }
  const std::string& condition = step.Word("condition");
  if (condition == "updates") return world_.updated;
  if (condition == "wheel_set") return world_.wheel_set;
  if (condition == "ntrip") return world_.ntrip;
  if (condition == "station") return world_.docking_stations > 0 && hardware_.dock_contact && world_.dock_camera;
  if (condition == "area") return world_.areas > 0 && world_.mowing_allowed;
  if (condition == "dock_test" || condition == "mow") return reached_.count(condition) != 0;
  if (condition == "calibration") return world_.calibration;
  return false;
}

json Program::Values(const Step& step, double now, bool final) const {
  if (!IsRun(step)) return records_.at(step.id).values;
  if (IsSummary(step)) return SummaryValues(step);
  if (IsHardware(step)) return json::array();
  if (step.check == "firmware") return FirmwareValues(step);
  const Run& run = *run_;
  if (step.check == "link") return LinkValues(run.link, step, final);
  if (step.check == "latch") return LatchValues(run, step);
  if (step.check == "board") {
    return BoardValues(run, step, final ? step.Number("time") : now - run.began, final);
  }
  if (IsDrive(step)) return DriveValues(run, step, final);
  json values = json::array();
  if (IsAssign(step)) {
    const json& parts = records_.at(step.id).assign["parts"];
    for (const Part& part : step.parts) {
      const bool taken = parts.contains(part.id);
      values.push_back(Value(part.id, taken ? parts[part.id]["line"] : json(), "", nullptr, nullptr,
                             taken ? json(true) : json(), part.texts));
    }
    return values;
  }
  if (step.check == "input" || step.check == "imu") {
    const bool input = step.check == "input";
    for (size_t i = 0; i < step.parts.size(); ++i) {
      const Part& part = step.parts[i];
      if (input && (!Brings(part) || step.Word("emergency") == "NONE")) continue;
      std::optional<double> measured = run.measured[i];
      if (!input && !measured && i == run.part && part.move != "tilt_stop") measured = ImuValue(run, part.move);
      const std::string& state = run.part_states[i];
      const json ok = state == "ok" ? json(true) : state == "failed" ? json(false) : json();
      const char* asked = IsTurn(part.move) ? "turn" : "tilt";
      values.push_back(Value(part.id, measured ? json(Rounded(*measured, input ? 100 : 10)) : json(),
                             input ? "s" : "deg",
                             input || part.move == "tilt_stop" ? json() : json(step.Number(asked)),
                             input ? json(step.Number("within")) : json(), ok, part.texts));
    }
    return values;
  }
  const char* const names[] = {"none", "single", "single", "float", "fixed", "none"};
  const double rate = QualityRate(now);
  values.push_back(Measured("position", "solution", names[std::clamp(quality_solution_, 0, 5)], nullptr, nullptr,
                            SolutionOk(step)));
  values.push_back(Measured("position", "accuracy", Rounded(quality_accuracy_, 1000), nullptr,
                            step.Number("accuracy"), quality_accuracy_ <= step.Number("accuracy")));
  values.push_back(Measured("position", "rate", Rounded(rate, 10), step.Number("rate"), nullptr,
                            rate >= step.Number("rate")));
  return values;
}

json Program::Blocked(const Step& step, double now) const {
  json blocked = json::array();
  const auto add = [&blocked](const char* reason, const std::string& message) {
    blocked.push_back({{"reason", reason}, {"message", message}});
  };
  // A refusal of the step also gives its fields, as SETUP_BLOCKED names them.
  const auto add_problem = [&blocked](const Refusal& problem) {
    json entry = problem.data.is_object() ? problem.data : json::object();
    entry["reason"] = problem.reason;
    entry["message"] = problem.message;
    blocked.push_back(std::move(entry));
  };
  if (!writable_) add("STORAGE_NOT_WRITABLE", "setup.json cannot be written");
  if (!lock_writable_) add("STORAGE_NOT_WRITABLE", std::string(mowbite_hold::kSafetyLockFile) + " cannot be written");
  if (settings_due_ && layer_failed_ >= 0) {
    add("STORAGE_NOT_WRITABLE", kResetNotDone);
  } else if (const auto waits = ChoiceWaits()) {
    add_problem(*waits);
  }
  // A step that asks pressed waits for the answer alone.
  if (IsRun(step) && run_->pressed_at >= 0) return blocked;
  if (IsRun(step) && (IsAssign(step) || IsSummary(step) || IsHardware(step))) {
    if (restart_wanted_ && !RestartAllowed(now)) {
      if (const auto held = HoldRefused()) {
        add_problem(*held);
      } else if (world_.state != "IDLE") {
        add("BUSY", "The mower is not in IDLE");
      } else {
        add("EMERGENCY", "An emergency stands, the OS restarts once it is released");
      }
    }
    if (IsAssign(step) && run_->assign == Assign::kRest && !AtRest()) add("INPUT_ACTIVE", "A line is still switched");
    return blocked;
  }
  if (step.firmware && !IsRun(step)) {
    for (const Refusal& problem : MeasureProblems(step)) add_problem(problem);
  }
  if (IsSummary(step)) {
    for (const Refusal& problem : SummaryProblems(now)) add_problem(problem);
    return blocked;
  }
  if (IsHardware(step)) {
    if (!drivers_on_) {
      for (const Refusal& problem : HardwareProblems()) add_problem(problem);
    }
    return blocked;
  }
  if (IsRun(step) && run_->opening) {
    const std::string names = mowbite_api::EmergencyNames(static_cast<int>(hardware_.emergency_reason));
    add("EMERGENCY", "The driver opens the measurement: " + (names.empty() ? std::string("-") : names));
    return blocked;
  }
  if (IsRun(step) && IsDrive(step)) {
    const std::string& role = step.parts.empty() ? "" : step.parts[run_->part].role;
    const bool releasing = run_->drive == Drive::kRelease && !role.empty() &&
                           (step.check == "stop_moving" || IsGround(step) || IsBlade(step));
    if (releasing && Signal(role)) {
      add("INPUT_ACTIVE", "The input " + step.parts[run_->part].role + " is still switched");
    } else if (run_->drive == Drive::kRelease && hardware_.emergency_reason != 0 &&
               now - std::max(run_->drive_began, run_->released) > kReleaseShown) {
      add("EMERGENCY", "The emergency " + mowbite_api::EmergencyNames(static_cast<int>(hardware_.emergency_reason)) +
                           " is still latched");
    }
    return blocked;
  }
  if (IsDrive(step)) {
    for (const Refusal& problem : DriveProblems(step, now)) add_problem(problem);
    return blocked;
  }
  if (IsRun(step) && step.check == "latch") {
    // A part waits for its input free and the emergency of the part before released (ReleaseMeasured).
    const Run& run = *run_;
    if (run.latch != Latch::kRest || step.parts[run.part].mode == "release") return blocked;
    const std::string& role = step.parts[run.part].role;
    if (Signal(role)) {
      add("INPUT_ACTIVE", "The input " + role + " is still switched");
    } else if (hardware_.emergency_reason != 0) {
      add("EMERGENCY", "The emergency " + mowbite_api::EmergencyNames(static_cast<int>(hardware_.emergency_reason)) +
                           " is still latched");
    }
    return blocked;
  }
  if (IsRun(step)) {
    const Run& run = *run_;
    if (step.parts.empty()) return blocked;
    const Part& part = step.parts[run.part];
    const bool rest = run.phase == Phase::kRest;
    if (step.check == "input") {
      const uint32_t bit = StepEmergencyBits(step.Word("emergency"));
      const bool pressed = run.phase == Phase::kWatch && Brings(part);
      // The program releases the emergency of a press itself: while the input is held only the input shows. At rest
      // the part waits for that release too, a press before it is not seen.
      const bool own = own_ && own_->confirmed;
      if ((rest || (pressed && own)) && Signal(part.role)) {
        add("INPUT_ACTIVE", "The input " + part.role + " is still switched");
      } else if ((rest || (pressed && !own)) && bit != 0 && (hardware_.emergency_reason & bit) != 0) {
        add("EMERGENCY", "The emergency " + step.Word("emergency") + " is still latched");
      }
      return blocked;
    }
    if (!rest) return blocked;
    if (part.move == "tilt_stop" && !(own_ && own_->level)) {
      if ((hardware_.emergency_reason & TiltBit()) != 0) add("EMERGENCY", "The emergency TILT is still latched");
    } else {
      // Also while the rest is taken: a move before its end would count as part of the rest. And while the emergency
      // the step brought waits for the mower to stand: the program releases it then.
      add("INPUT_ACTIVE", "The mower does not stand level yet");
    }
    return blocked;
  }
  if (!step.start || (step.kind != "measure" && !IsAssign(step))) return blocked;
  if (run_) add("BUSY", StepOf(*run_).id + " is running");
  if (!world_.state.empty() && world_.state != "IDLE") add("BUSY", "The mower is in " + world_.state);
  // This step restarts the OS, so it does not go without the logic either.
  if (IsAssign(step) && world_.state.empty()) add("BUSY", "The state of the mower is not known yet");
  if (learning_ && !run_) {
    if (ReasonsAgainstRestart() != 0) {
      add("EMERGENCY", "An emergency stands, the OS restarts once it is released");
    } else {
      add("BUSY", "The driver learns its inputs");
    }
  }
  if (!run_ && step.kind == "measure" && ValuesWait()) {
    if (layer_failed_ >= 0) {
      add("STORAGE_NOT_WRITABLE", kLayerNotWritten);
    } else if (hardware_.emergency_reason != 0) {
      add("EMERGENCY", "An emergency stands, the OS restarts once it is released");
    } else {
      add("BUSY", "The OS restarts");
    }
  }
  if ((step.check == "board" || step.check == "input" || IsAssign(step)) && !Fresh(hardware_at_, now, kFresh)) {
    add("DRIVER_MISSING", "The driver of the platform reports no status");
  }
  if (IsAssign(step) && !learning_ && hardware_.emergency_reason != 0) add("EMERGENCY", "An emergency stands");
  if (step.check == "imu" && !Fresh(imu_at_, now, kFresh)) add("NO_DATA", "No imu/data");
  if (step.check == "position" && (qualities_.empty() || !Fresh(qualities_.back(), now, kNoData))) {
    add("NO_DATA", "No gps/quality");
  }
  return blocked;
}

std::string Program::BlockedNow(double now) const {
  std::string text;
  for (const Step& step : list_.steps) {
    for (const auto& entry : Blocked(step, now)) text += step.id + ":" + entry["reason"].get<std::string>() + ";";
  }
  return text;
}

json Program::ImageOf(const std::map<std::string, std::pair<std::string, int>>& images, const std::string& name,
                      bool accent) {
  const auto found = images.find(name);
  if (name.empty() || found == images.end()) return nullptr;
  json out = {{"name", name}, {"sha256", found->second.first}, {"bytes", found->second.second}};
  if (!accent) out["type"] = "image/svg+xml";
  return out;
}

bool Program::RestartsOS(const Step& step) const {
  if (IsAssign(step) || IsSummary(step) || IsHardware(step)) return true;
  const bool blade_locked = capabilities_known_ && !capabilities_.blade_allowed;
  if (IsBlade(step)) return blade_locked;
  if (!step.firmware) return false;
  const json& measure = MeasureRecord();
  if (step.check == "firmware") {
    return capabilities_.firmware_source == "none" && measure.value("passed", 0) + 1 >= measure.value("needed", 1);
  }
  // The first step of a run allows the blade of the stage first (StartMeasure).
  const json& runs = measure.value("runs", json::array());
  const bool running = !runs.empty() && runs.back().value("result", "") == "running";
  const bool blade = std::any_of(list_.steps.begin(), list_.steps.end(),
                                 [](const Step& other) { return other.firmware && IsBlade(other); });
  return !running && blade && blade_locked;
}

json Program::State(double now, const std::map<std::string, std::pair<std::string, int>>& images) const {
  const auto named = [](const std::vector<Named>& list) {
    json out = json::array();
    for (const Named& item : list) out.push_back({{"id", item.id}, {"texts", item.texts}});
    return out;
  };
  json steps = json::array();
  json stages = json::array();
  json first_stage;
  json current = run_ ? json(StepOf(*run_).id) : json();
  for (const Step& step : list_.steps) {
    if (!Shows(step)) continue;
    const Record& record = records_.at(step.id);
    const bool is_run = IsRun(step);
    const std::string shown = Shown(step);
    if (!Done(record.state)) {
      if (first_stage.is_null()) first_stage = step.stage;
      if (current.is_null() && shown != "locked") current = step.id;
    }
    json inputs = json::array();
    if (step.check == "choice" || step.check == "number") {
      const std::string& name = step.Word("name");
      json input = {{"name", name},
                    {"type", step.check},
                    {"ask", false},
                    {"advanced", false},
                    {"value", record.answers.contains(name) ? record.answers[name] : json()},
                    {"texts", step.texts}};
      if (step.check == "choice") {
        input["values"] = named(step.choices);
      } else {
        input["unit"] = step.Word("unit");
        input["min"] = step.Number("min");
        input["max"] = step.Number("max");
      }
      inputs.push_back(std::move(input));
    }
    if (step.check == "driving_values") {
      for (const std::string& id : step.lists.at("values")) {
        const auto has = driving_.find(id);
        if (has == driving_.end()) continue;
        const auto& value = *mowbite_api::FindSetupName(mowbite_api::SetupDrivingValues(), id);
        const auto [least, most] = DrivingRange(id);
        inputs.push_back({{"name", id},
                          {"type", "number"},
                          {"by_hand", has->second.by_hand},
                          {"ask", false},
                          {"advanced", false},
                          {"value", has->second.now},
                          {"texts", mowbite_api::Texts(value.texts)},
                          {"unit", value.unit},
                          {"min", least},
                          {"max", most},
                          {"platform", has->second.platform}});
      }
    }
    const bool asks = is_run && IsAssign(step) && run_->assign == Assign::kAsk;
    if (IsAssign(step)) {
      const mowbite_api::SetupName& accept = mowbite_api::SetupAccept();
      json values = json::array();
      for (const auto& value : mowbite_api::SetupAcceptValues()) {
        values.push_back({{"id", value.id}, {"texts", mowbite_api::Texts(value.texts)}});
      }
      inputs.push_back({{"name", accept.id},
                        {"type", "choice"},
                        {"ask", asks},
                        {"advanced", false},
                        {"value", nullptr},
                        {"texts", mowbite_api::Texts(accept.texts)},
                        {"values", std::move(values)}});
      // The delay of each line, to be made shorter once the step is ok: the name of its part, help of the catalog.
      for (const Part& part : step.parts) {
        json texts = mowbite_api::Texts(mowbite_api::SetupDelay().texts);
        for (auto& language : texts.items()) language.value()["name"] = part.texts[language.key()]["name"];
        inputs.push_back({{"name", mowbite_api::kSetupDelayPrefix + part.id},
                          {"type", "number"},
                          {"ask", false},
                          {"advanced", true},
                          {"value", DelayOf(step, part)},
                          {"texts", std::move(texts)},
                          {"unit", "ms"},
                          {"min", 0},
                          {"max", part.delay_ms}});
      }
    }
    if (step.check == "wheels") {
      const mowbite_api::SetupName& question = mowbite_api::SetupWheelQuestion();
      json values = json::array();
      for (const auto& value : mowbite_api::SetupWheelValues()) {
        values.push_back({{"id", value.id}, {"texts", mowbite_api::Texts(value.texts)}});
      }
      const bool wheel_asks = is_run && step.parts[run_->part].id == "one_wheel" &&
                              (run_->drive == Drive::kMeasure || run_->drive == Drive::kAnswer) && run_->answer.empty();
      inputs.push_back({{"name", question.id},
                        {"type", "choice"},
                        {"ask", wheel_asks},
                        {"advanced", false},
                        {"value", is_run && !run_->answer.empty() ? json(run_->answer) : json()},
                        {"texts", mowbite_api::Texts(question.texts)},
                        {"values", std::move(values)}});
    }
    if (CanAsk(step)) {
      const mowbite_api::SetupName& question = mowbite_api::SetupPressed();
      json values = json::array();
      for (const auto& value : mowbite_api::SetupPressedValues()) {
        values.push_back({{"id", value.id}, {"texts", mowbite_api::Texts(value.texts)}});
      }
      inputs.push_back({{"name", question.id},
                        {"type", "choice"},
                        {"ask", is_run && run_->pressed_at >= 0},
                        {"advanced", false},
                        {"value", nullptr},
                        {"texts", mowbite_api::Texts(question.texts)},
                        {"values", std::move(values)}});
    }
    if (CanGoOn(step)) {
      const bool last = is_run && step.check == "stop_moving" && run_->part + 1 >= step.parts.size() &&
                        run_->round + 1 >= Rounds(step);
      const mowbite_api::SetupName& question = last ? mowbite_api::SetupGoOnLast() : mowbite_api::SetupGoOn();
      json values = json::array();
      for (const auto& value : mowbite_api::SetupGoOnValues()) {
        values.push_back({{"id", value.id}, {"texts", mowbite_api::Texts(value.texts)}});
      }
      inputs.push_back({{"name", question.id},
                        {"type", "choice"},
                        {"ask", is_run && AsksGoOn()},
                        {"advanced", false},
                        {"value", nullptr},
                        {"texts", mowbite_api::Texts(question.texts)},
                        {"values", std::move(values)}});
    }
    json ask;
    if (asks) {
      ask = {{"part", step.parts[run_->part].id}, {"line", run_->proposed}, {"active_high", run_->proposed_high}};
    }
    json parts = json::array();
    for (size_t i = 0; i < step.parts.size(); ++i) {
      std::string state = "open";
      if (is_run) {
        state = run_->part_states[i];
      } else {
        state = RecordedPart(record.parts, i);
      }
      parts.push_back({{"id", step.parts[i].id}, {"state", state}, {"texts", step.parts[i].texts}});
    }
    json lines = json::array();
    if (step.check == "input" || step.check == "inputs_assign") {
      for (const Line& line : lines_) {
        lines.push_back({{"name", line.name},
                         {"role", line.role},
                         {"reason", line.reason},
                         {"active", line.active},
                         {"assigned", line.assigned},
                         {"held", line.held},
                         {"delay_ms", line.delay_ms}});
      }
    }
    json progress;
    json ends_at;
    if (is_run && IsAssign(step)) {
      if (run_->assign == Assign::kPart || asks) progress = {{"n", run_->part + 1}, {"of", step.parts.size()}};
      if (run_->assign == Assign::kPart) ends_at = std::floor(run_->part_wall + step.Number("time"));
    } else if (is_run && IsDrive(step)) {
      const int rounds = Rounds(step);
      const size_t parts = std::max<size_t>(step.parts.size(), 1);
      if (!step.parts.empty() || rounds > 1) {
        progress = {{"n", run_->round * parts + run_->part + 1}, {"of", rounds * parts}};
      }
      if (step.check == "silence") {
        progress = {{"n", run_->round + 1}, {"of", std::lround(step.Number("rounds"))}};
      }
      // The user acts within this: the trigger of stop_moving, the answer of one_wheel.
      const bool press = step.check == "stop_moving" || (IsGround(step) && GroundPress());
      if (((run_->move_began >= 0 && press) || BladePress()) && run_->drive == Drive::kTrigger) {
        ends_at = std::floor(run_->drive_wall + step.Number("time"));
      } else if (step.check == "wheels" && run_->drive == Drive::kMeasure && step.parts[run_->part].id == "one_wheel") {
        ends_at = std::floor(run_->drive_wall + step.Number("answer_time"));
      } else if (step.check == "wheels" && run_->drive == Drive::kAnswer) {
        ends_at = std::floor(run_->drive_wall + mowbite_api::kSetupPressedTime);
      }
    } else if (is_run && !IsSummary(step) && !IsHardware(step) && step.check != "firmware") {
      if (!step.parts.empty()) {
        progress = {{"n", run_->round * step.parts.size() + run_->part + 1}, {"of", Rounds(step) * step.parts.size()}};
        ends_at = std::floor(run_->part_wall + step.Number("time"));
      } else {
        ends_at = std::floor(run_->wall_began + step.Number(step.check == "position" ? "timeout" : "time"));
      }
    }
    // The question pressed gives up after its own time.
    if (is_run && run_->pressed_at >= 0) ends_at = std::floor(run_->pressed_wall + mowbite_api::kSetupPressedTime);
    if (is_run && AsksGoOn()) ends_at = std::floor(run_->drive_wall + mowbite_api::kSetupPressedTime);
    json picture = ImageOf(images, step.image, false);
    const bool skippable = MaySkip(step);
    if (!picture.is_null()) picture["accent"] = ImageOf(images, step.accent, true);
    steps.push_back({{"id", step.id},
                     {"stage", step.stage},
                     {"check", step.check},
                     {"kind", step.kind},
                     {"state", shown},
                     {"safety", mowbite_api::FindSetupCheck(step.check)->safety && !step.firmware},
                     {"firmware", step.firmware},
                     {"attempt", record.attempt},
                     {"needs", step.needs},
                     {"blocked", Blocked(step, now)},
                     {"motion", MotionOf(step)},
                     {"confirm", named(step.confirm)},
                     {"start", step.start},
                     {"auto", step.automatic},
                     {"skippable", skippable},
                     {"skip_reasons", skippable ? named(step.skip_reasons) : json::array()},
                     {"inputs", std::move(inputs)},
                     {"values", Values(step, now, false)},
                     {"parts", std::move(parts)},
                     {"lines", std::move(lines)},
                     {"ask", std::move(ask)},
                     {"progress", std::move(progress)},
                     {"ends_at", std::move(ends_at)},
                     {"open", step.open.empty() ? json() : json(step.open)},
                     {"image", std::move(picture)},
                     {"symbol", step.symbol.empty() ? json() : json(step.symbol)},
                     {"mark", step.mark},
                     {"texts", step.texts},
                     {"result", record.result},
                     {"restart", RestartsOS(step)},
                     {"operator_errors_left", OperatorErrorsLeft(step)}});
    if (stages.empty() || stages.back()["id"] != step.stage) {
      const mowbite_api::SetupName* stage = mowbite_api::FindSetupName(mowbite_api::SetupStages(), step.stage);
      stages.push_back({{"id", step.stage}, {"state", ""}, {"texts", mowbite_api::Texts(stage->texts)}});
    }
  }
  for (auto& stage : stages) {
    int all = 0, ok = 0, done = 0, failed = 0, running = 0;
    for (const Step& step : list_.steps) {
      if (step.stage != stage["id"] || !Shows(step)) continue;
      const std::string& state = records_.at(step.id).state;
      ++all;
      ok += state == "ok";
      done += Done(state);
      failed += state == "failed";
      running += state == "running";
    }
    stage["state"] = running ? "running" : ok == all ? "ok" : done == all ? "skipped" : failed ? "failed" : "open";
  }
  json firmware = {{"offered", MeasureShown()}, {"force", force_}, {"device", !capabilities_.device_hash.empty()}};
  firmware.update(MeasureCounts());
  firmware["runs"] = MeasureRecord().value("runs", json::array()).size();
  return {{"version", version_},
          {"platform", platform_},
          {"catalog", list_.catalog},
          {"stage", std::move(first_stage)},
          {"current", std::move(current)},
          {"complete", Complete()},
          {"safety", SafetyState()},
          {"firmware", std::move(firmware)},
          {"restart_pending",
           restart_wanted_ || (run_ && IsAssign(StepOf(*run_)) && run_->assign == Assign::kRestart) ||
               (run_ && (IsSummary(StepOf(*run_)) || IsHardware(StepOf(*run_)) || StepOf(*run_).check == "firmware") &&
                !run_->restarted)},
          {"stages", std::move(stages)},
          {"steps", std::move(steps)}};
}

}  // namespace mowbite_setup
