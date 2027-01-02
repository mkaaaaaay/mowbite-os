// The setup program: the state of every step of the list, what setup.* does to it, and the checks that watch the
// hardware without moving anything. Without ROS; the node feeds what it hears and sends what comes out.
#ifndef MOWBITE_SETUP_PROGRAM_H
#define MOWBITE_SETUP_PROGRAM_H

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_hold/lock.h"
#include "mowbite_setup/firmware_proof.h"
#include "mowbite_setup/layer.h"
#include "mowbite_setup/link_sum.h"
#include "mowbite_setup/steps.h"

namespace mowbite_setup {

// hw/status as the checks need it.
struct Hardware {
  uint32_t emergency_reason = 0;
  // Goes up with every reason that latches, 0 from a driver that does not count.
  uint32_t latch_count = 0;
  // The driver hears its board.
  bool telemetry_ok = false;
  bool stop = false;
  bool lift = false;
  bool bumper = false;
  bool bumper_left = false;
  bool bumper_right = false;
  bool dock_contact = false;
  // An update holds the mower.
  bool hold = false;
  // A reading of the battery is there, and its charge (%).
  bool battery = false;
  double battery_percentage = 0;
  // Names of the motor controllers that are not ok.
  std::vector<std::string> motors_down;
  uint64_t link_errors = 0;
  // The blade motor reports, and its speed (rpm).
  bool blade_ok = false;
  double blade_rpm = 0;
  // The stamp of hw/status on the clock of the driver, below 0 for none.
  double stamp = -1;
  // The publisher hw/status came from: every start of a driver is another one.
  std::string source;
};

// One input of hw/inputs.
struct Line {
  std::string name;
  std::string role;
  std::string reason;
  bool active = false;
  bool assigned = false;
  // The board keeps it switched after the sensor is free, until the emergency is released.
  bool held = false;
  bool active_high = true;
  int delay_ms = 0;
};

// The datum of the garden the step position measured (degrees WGS84, m), for map/set_datum.
struct DatumRequest {
  double lat = 0;
  double lon = 0;
  double height = 0;
};

// A release of the emergency the node asks safety/release_emergency for.
struct ReleaseRequest {
  uint32_t latch_count = 0;
  std::string reason;
};

// hw/capabilities as the checks need it.
struct Capabilities {
  // Board and version, as the driver names them.
  std::vector<std::pair<std::string, std::string>> firmware;
  std::string safety_measurement_date;
  // The fastest the driver lets a wheel turn (m/s), 0 unknown.
  double max_linear_speed = 0;
  // What the driver offers the steps that move the wheels: the longest hw/silence (s, 0 for none) and hw/end.
  double silence_max_s = 0;
  bool driver_end = false;
  // hw/blade may switch the blade on, and its longest lease (s).
  bool blade_allowed = false;
  double blade_lease_max_s = 0;
  // How long the board stops the wheels without the host (s), below 0 unmeasured.
  double failsafe_without_host_s = -1;
  // The longest hw/silence with last_setpoint (s), 0 for none.
  double silence_last_setpoint_max_s = 0;
  // firmware_source and device_hash of hw/capabilities.
  std::string firmware_source;
  std::string device_hash;
  // board and board_variant of hw/capabilities.
  std::string board;
  std::string board_variant;
};

// setup/firmware_measure while a step with firmware runs.
struct MeasureSignal {
  std::string step;
  std::vector<std::pair<std::string, std::string>> firmware;
  std::string device_hash;
  uint32_t clear_seq = 0;
  // The running step confirmed blade_removed at its start.
  bool blade_removed = false;
};

// setup/motion while a step that moves the wheels or the blade runs: the bounds mowbite_safety holds its commands to,
// and the blade the logic is to turn (SetupMotion BLADE_*) with its speed (%), height (mm) and lease (s).
struct Motion {
  std::string step;
  bool raised = true;
  double max_linear = 0;
  double max_angular = 0;
  int blade = 0;
  int blade_percent = 0;
  int blade_height_mm = 0;
  double blade_lease_s = 0;
  // SetupMotion blade_input_hold_s: only for a step with firmware that confirmed blade_removed.
  double blade_input_hold_s = 0;
};

// A command on setup/cmd_vel: m/s and rad/s.
struct Command {
  double linear = 0;
  double angular = 0;
};

// imu/data: acceleration (m/s²) and turn rate (rad/s) in base_link.
struct ImuSample {
  double ax = 0;
  double ay = 0;
  double az = 0;
  double gz = 0;
};

// What the other nodes report, for the steps that wait for it.
struct World {
  // current_state of the logic, with IDLE replaced by its sub state while it drives or calibrates
  // (mowbite_hold::SessionState): IDLE is a mower that stands. Empty before the first.
  std::string state;
  // Held after an unexpected restart until emergency.reset: mowbite-host restarts nothing then.
  bool restart_held = false;
  int areas = 0;
  int docking_stations = 0;
  bool mowing_allowed = false;
  // Correction data arrives.
  bool ntrip = false;
  // The host has nothing left to install.
  bool updated = false;
  // The user said which wheels are on the mower (wheel_set of robot.geometry).
  bool wheel_set = false;
  // Keys of robot.geometry the user confirmed.
  std::set<std::string> confirmed;
  // Keys of robot.geometry with the value of the platform.
  std::set<std::string> at_platform;
  // The calibration counts as taken (mowbite_api::CalibrationTaken).
  bool calibration = false;
  // The camera of the dock marker runs (something publishes hw/dock_marker), or the platform has no marker.
  bool dock_camera = true;
};

// A method that was not done: -32602 with field for a param at fault, else -32600 with the reason of SETUP_REFUSED.
struct Refusal {
  std::string reason;
  std::string message;
  json data = json::object();
  std::string field;
};

// Who sent a call, as RpcRequest tells it. A client names itself: this keeps two apps apart and proves nobody's right.
struct Caller {
  std::string client;
  std::string account;
};

struct Event {
  std::string type;
  json details;
};

class Program {
 public:
  Program(StepList list, std::string platform);

  // The record written from Text(). False with why for a file that is no record of this platform; then all is open.
  // A step that ran when the OS stopped is open again and ended with INTERRUPTED.
  bool Load(const std::string& text, double wall, std::string* why);
  // <data_dir>/setup.json: the record of the program, never a setting.
  std::string Text() const;

  // What the node hears; now is a monotonic clock (s), wall unix s.
  void OnHardware(const Hardware& hardware, double now);
  // hw/inputs: the lines of the platform, whether the driver learns them (then active is the level of a line), and its
  // stamp in s of the clock of hw/link_stats (0 without).
  void OnInputs(const std::vector<Line>& lines, bool learning = false, double stamp = 0);
  // The parameter file of the program as it is on disk, and <node>.<parameter> of what the file kept by hand
  // overrules of it. Without this call the program has no place for the file.
  // started: the file as the launch read it, when it is not the same any more.
  void SetLayer(Layer layer, std::set<std::string> shadowed, const std::optional<Layer>& started = std::nullopt);
  // The values of driving_values by their id, from the start (mowbite_bringup layers.driving). A value without one is
  // left alone.
  struct DrivingValue {
    // As the platform has it, and as the mower drives with it now.
    double platform = 0;
    double now = 0;
    // The file kept by hand sets it.
    bool by_hand = false;
  };
  void SetDriving(std::map<std::string, DrivingValue> driving);
  void OnCapabilities(const Capabilities& capabilities);
  // time/clock: whether the wall clock is safe for the date, and why not. Unsafe until the first call.
  void OnClock(bool ok, const std::string& reason);
  void OnImu(const ImuSample& sample, double now);
  // solution as GnssFix has it (3 float, 4 fixed), accuracy in m, the antenna at x, y in the map frame (m).
  void OnFix(int solution, double accuracy, double x, double y, double now);
  // gps/quality, which the step position judges: solution and accuracy as in OnFix, the antenna in degrees WGS84 and
  // m, also before there is a datum.
  void OnQuality(int solution, double accuracy, double lat, double lon, double height, double now);
  // map/set_datum to call now, once: the step position held and asks the map to take the mean of its positions as
  // the datum of an empty map. DatumAnswered: the answer; the step passes when the map took or kept a datum, fails with
  // DATUM when it refused or did not answer within 10 s.
  std::optional<DatumRequest> TakeDatum();
  void DatumAnswered(bool success, const std::string& message, double now, double wall);
  void OnWorld(const World& world);
  // hw/wheel_odom as the speeds of the wheels (m/s, forwards positive).
  // stamp: of hw/wheel_odom (s on the clock of the driver), below 0 for none.
  void OnWheels(double left, double right, double now, double stamp = -1);
  // track of robot.geometry (m), 0 while unknown.
  void SetTrack(double track);
  // firmware.cpp. hw/link_stats; now monotonic s.
  void OnLinkStats(const LinkCounts& counts, double now);
  // The firmware hold: no step moves and nothing restarts the OS. Its proof goes to the file of the text; not written,
  // it is told again.
  void SetFirmwareHold(const mowbite_hold::FirmwareHold& hold);
  // The firmware of a board another driver than the one of hw/capabilities speaks to.
  void OnBoardFirmware(const std::string& board, const std::string& version);
  std::optional<std::string> TakeProof();
  void ProofNotWritten();
  // firmware_measure_force of the program: the measurement is offered for listed firmware too and writes nothing.
  void SetMeasureForce(bool force);
  // setup/firmware_measure to send now (10 Hz), and once the step whose end to send with active false.
  std::optional<MeasureSignal> MeasureNow() const;
  std::optional<std::string> TakeMeasureEnd();
  // The silence asked for (TakeSilence) keeps the last setpoint.
  bool SilenceLastSetpoint() const;
  // setup.firmware.export.
  json Export() const;
  // setup.export {name, report}: no step message and only answers of choices, since others can name a port.
  json Report(double wall) const;
  // The version of the OS for the report.
  void SetSoftware(std::string version) { software_ = std::move(version); }
  // How often the start would start an ended driver again from now on.
  void SetDriverRestarts(int left);
  // Whether setup.json could be written the last time; without, nothing changes the state.
  void SetWritable(bool writable);
  bool writable() const { return writable_; }

  // The lock of autonomous driving and mowing (mowbite_hold/lock.h): <data_dir>/safety_lock.json as the start found
  // it, nothing when it is not there, an empty text when it cannot be read (then a reset closes it). A cause of a
  // step the list does not have as a safety step becomes a reset. A safety step that fails with a reason that closes
  // puts its cause in (failures + 1), passing it takes the cause out; skip and setup.reset leave them. Called after
  // Load: a step the record has failed with a reason that closes and the file has no cause of goes in again, and
  // failures never falls below the count the record kept.
  void LoadLock(const std::optional<std::string>& text, double wall);
  // The file to write now, once, before setup.json and the events (empty: to remove); LockWritten tells how it went.
  std::optional<std::string> TakeLock();
  void LockWritten(bool written);
  bool lock_writable() const { return lock_writable_; }
  // Moves the running step on and ends the steps that wait for what the OS sees.
  void Tick(double now, double wall);

  // setup.*: the params as the call gave them. Nothing when done.
  // by: a step that moves goes on only with setup.keep, the answer to wheel and the yes to go_on of the caller that
  // started it.
  std::optional<Refusal> Start(const json& params, double now, double wall, const Caller& by = {});
  std::optional<Refusal> Answer(const json& params, double now, double wall, const Caller& by = {});
  std::optional<Refusal> Skip(const json& params, double wall);
  std::optional<Refusal> Abort(const json& params, double now, double wall);
  // wall: when a lock the program opened closes with it.
  std::optional<Refusal> Reset(const json& params, double wall = 0);
  // setup.keep: keeps a step that moves the wheels going; result tells whether the step runs.
  std::optional<Refusal> Keep(const json& params, double now, json* result, const Caller& by = {});

  // platform_choice.cpp. The mowers of the image as setup.platforms lists them ([{name, texts, image}], image
  // the name of its drawing), the one the
  // OS runs as (empty in the stage of the choice) and whether the installation fixed it.
  void SetPlatforms(json platforms, std::string chosen, bool fixed);
  // setup.platforms; images: name to {sha256, bytes} of the images that are there, as for State.
  json Platforms(const std::map<std::string, std::pair<std::string, int>>& images) const;
  // setup.platform.set; result {restart}. Another mower than the one chosen takes every result back and closes the
  // lock with a reset; TakePlatform then names it once, for platform.json and the one restart, with the parameter
  // file written.
  std::optional<Refusal> ChoosePlatform(const json& params, double wall, json* result);
  std::optional<std::string> TakePlatform(double now);
  // platform.json could not be written: the choice is named again a little later.
  void PlatformNotWritten(const std::string& name, double now);

  // What a step that moves the wheels asks for now: setup/motion while it runs (nothing else), the command to send
  // (nothing: none), and once at its end the step to send setup/motion with active false for.
  std::optional<Motion> MotionNow() const;
  std::optional<Command> CommandNow() const;
  std::optional<std::string> TakeMotionEnd();
  // hw/silence (seconds) and hw/end to call now, once each, and their answers. A step blade asks hw/silence with the
  // blade on.
  std::optional<double> TakeSilence();
  bool SilenceWithBlade() const;
  bool TakeEnd();
  // silent_from: the start of the silence on the clock of the stamps of hw/wheel_odom, below 0 for none.
  void OnSilenceAnswer(bool success, const std::string& code, double now, double wall, double silent_from = -1);
  void OnEndAnswer(bool success, const std::string& code, double now, double wall);

  // setup.get and setup/json. images: name to {sha256, bytes} of the images that are there.
  json State(double now, const std::map<std::string, std::pair<std::string, int>>& images) const;

  // What blocks the steps now, as one text: it changes without a change of version.
  std::string BlockedNow(double now) const;

  int version() const {
    return version_;
  }
  // The user may turn the schedule on (setup/schedule_ready): the lock is open, the step dock_test is ok and so is
  // every step the mower chosen has to do (Required).
  bool ScheduleReady() const;
  bool running() const {
    return run_.has_value();
  }
  // The running step waits for the answer to go_on.
  bool AsksGoOn() const {
    return run_ && run_->drive == Drive::kGoOn;
  }
  // The record changed since the last call: save Text() and send the state.
  bool TakeChanged();
  std::vector<Event> TakeEvents();
  // A release to ask for now, once.
  std::optional<ReleaseRequest> TakeRelease();
  // The parameter file to write now, once (empty: to remove); LayerWritten tells how it went. New and changed values
  // wait until the lock and the record (saved) are on the disk: the next start knows only from them that the safety
  // steps count again. What only takes a permission back goes out at once.
  std::optional<std::string> TakeLayer(bool saved = true);
  void LayerWritten(bool written, double now, double wall);
  // Whether to restart the OS now, once: a step asked for it, record, lock and parameter file are on disk, no step
  // moves the wheels or the blade, the mower stands in IDLE and no emergency is on but the one of learning.
  bool TakeRestart(double now);
  const std::string& restart_way() const {
    return list_.restart;
  }
  // Whether the drivers of the platform run (MOWBITE_HARDWARE); the step hardware is ok while they do.
  void SetDrivers(bool on);
  // The restart asked for is the one of the step hardware: host.hardware on instead of host.restart_os.
  bool HardwareRestart() const;
  // The step confirmed blade_removed (a start needs all its points): the measurement may keep the blade after an input.
  static bool BladeRemoved(const Step& step);

 private:
  // What a step holds between restarts.
  struct Record {
    // open, running, ok, failed or skipped.
    std::string state = "open";
    int attempt = 0;
    json result;
    json values = json::array();
    // open, waiting, ok or failed by part, as the last attempt left them.
    json parts = json::array();
    json answers = json::object();
    // A step driving_values: the values given above the platform with STOP pressed. The start reads them as well
    // (layers.loosened); without it a value holds up to the one of the platform, also after an update lowers that.
    std::set<std::string> loosened;
    // A step inputs_assign under way: phase learn (the driver learns, part by part) or apply (the table is written),
    // and the line of every part taken so far. It outlives the restarts of the step.
    json assign;
    // A step summary under way: {date, failsafe} it wrote and {before} what the parameter file had for both (null:
    // nothing); a step firmware {entry, before}. It outlives the restart of the step.
    json applied;
    // A step with rounds: the values of each round of the last attempt.
    json rounds = json::array();
    // The step firmware: counts and runs of the measurement (firmware.cpp).
    json measure;
  };
  // Where a part of a step latch is.
  enum class Latch { kRest, kHeld, kClear, kSettle };
  // Where a step inputs_assign is: waiting to be restarted, for the driver after it, the lines untouched, a part, its
  // question, the lines back at rest.
  enum class Assign { kRestart, kDriver, kQuiet, kPart, kAsk, kRest };
  // The part of the running step: what it waits for.
  enum class Phase { kRest, kArmed, kSwitched, kWatch };
  // A step that moves the wheels: the logic takes SETUP, the wheels speed up, the trigger, they stand, nothing starts,
  // the emergency it brought, its release, armed again, a new command turns them, they stand again. wheels: a part
  // drives and is measured, one_wheel waits for the answer. driver_end waits for the driver after the trigger.
  enum class Drive {
    kEnter,
    kRunUp,
    kTrigger,
    kStop,
    kReturn,
    kQuiet,
    kLatch,
    kRelease,
    kArm,
    kRestart,
    kPause,
    kMeasure,
    kAsk,
    // one_wheel without an answer after its turn: the wheel stands, the answer is taken within kSetupPressedTime.
    kAnswer,
    // After the release of an emergency of a press: nothing moves until the answer yes to go_on.
    kGoOn,
  };
  struct Run {
    size_t step = 0;
    double began = 0;
    double wall_began = 0;
    size_t part = 0;
    double part_began = 0;
    double part_wall = 0;
    Phase phase = Phase::kRest;
    // When the input switched and when it was let go again.
    double edge = 0;
    double released = 0;
    // Since when the emergency of the step is on without the input, below 0 while it is off.
    double latched_since = -1;
    // Another input that switched while this part waited.
    std::string other;
    // Lines of the role that were active since the part was armed, and those of the parts before.
    std::set<std::string> part_lines;
    std::set<std::string> lines;
    // The part saw a press, but only of lines an earlier part had already.
    bool repeated = false;
    std::vector<std::string> part_states;
    // What a part measured: the delay of the emergency (s) or the angle reached (deg).
    std::vector<std::optional<double>> measured;
    // board
    int status_count = 0;
    uint64_t link_errors_first = 0;
    std::set<std::string> inputs_seen;
    std::set<std::string> motors_down;
    double gravity_sum = 0;
    int gravity_count = 0;
    // imu: gravity at the start of the step, the filtered one of now, and the turn since the part began (rad).
    int rest_count = 0;
    double rest[3] = {0, 0, 0};
    // The first imu/data of the run, from which the rest is taken; below 0 before it.
    double rest_began = -1;
    double gravity[3] = {0, 0, 0};
    bool gravity_known = false;
    double yaw = 0;
    double last_imu = -1;
    // position: since when all held, the sums of the positions since then, and when map/set_datum went out (below 0:
    // not yet).
    double good_since = -1;
    double lat_sum = 0;
    double lon_sum = 0;
    double height_sum = 0;
    int good_count = 0;
    double datum_asked = -1;
    // inputs_assign: the stage and since when (below 0: from the next tick), the level of every line at rest, the
    // lines that left it with the level they went to and when the first did, what a try of the part showed more than
    // one line of, and the line ask names.
    Assign assign = Assign::kRestart;
    double stage_began = 0;
    std::map<std::string, bool> levels;
    std::map<std::string, bool> changed;
    double first_change = -1;
    json ambiguous = json::array();
    std::string proposed;
    bool proposed_high = true;
    // A step that moves the wheels: where it is and since when, the trigger, standing wheels, the silence or the
    // return of the driver, the last setup.keep, the command, when the wheels began to move, a service asked for.
    Drive drive = Drive::kEnter;
    double drive_began = 0;
    // Since when the logic is in SETUP while the drive is in kEnter, below 0: it is not.
    double setup_since = -1;
    // The state the logic went to out of SETUP after kEnter, empty: none. It takes the same step again at once, so the
    // step ends even if the logic is back in SETUP by the next tick.
    std::string left_setup;
    double drive_wall = 0;
    double trigger = -1;
    // The trigger on the clock of the driver (hw/silence silent_from, the stamp of hw/status), below 0 for none.
    double trigger_stamp = -1;
    // stop_moving: the first hw/status with the input of the part once armed, when it came and its stamp.
    double signal_at = -1;
    double signal_stamp = -1;
    double stood = -1;
    double silence_end = -1;
    double returned = -1;
    // driver_end: the driver hw/end went to, and whether hw/status came from another one since; that one counts once it
    // hears its board.
    std::string source;
    bool renewed = false;
    double keep = 0;
    Caller starter;
    std::optional<Command> command;
    double move_began = -1;
    bool asked = false;
    double asked_at = -1;
    bool armed = false;
    // The emergencies a stop or end of the driver may bring, LATCH aside; 0 before the trigger.
    uint32_t expected = 0;
    // The round of a step silence, the stand times so far, and what a part of wheels measured.
    int round = 0;
    std::vector<double> stands;
    double sum_left = 0;
    double sum_right = 0;
    int samples = 0;
    std::string answer;
    std::optional<double> returned_after;
    // A safety step that saw nothing of the action of a part asks pressed (below 0: it does not): since when, and the
    // reason it fails with on yes.
    double pressed_at = -1;
    double pressed_wall = 0;
    std::string pressed_reason;
    json pressed_fields;
    // ground: the way by odometry since the trigger (m, any direction), the way along since the part began (m,
    // forwards positive), how far straight went, the turn by odometry and by the IMU since the side began (rad), the
    // side of turn (0 left, 1 right), the antenna where straight began; what the parts of ground and blade measured
    // by value id.
    double way = 0;
    double travel = 0;
    double straight_way = 0;
    double yaw_odom = 0;
    double yaw_imu = 0;
    int side = 0;
    double fix_x = 0;
    double fix_y = 0;
    std::map<std::string, double> ground;
    // blade: what the logic is to do with the blade (SetupMotion BLADE_*) and the fastest it turned in the part.
    int blade = 0;
    double peak = 0;
    // summary: the OS restarted since the step wrote; it waits for hw/capabilities then.
    bool restarted = false;
    // A step with firmware waits for the driver to let it measure, and when it last released an emergency of it.
    bool opening = false;
    double open_release = -1;
    // An input switched while it waited: someone wants the mower to stand, nothing is released for them.
    bool open_pressed = false;
    // The values of the rounds before this one.
    json rounds = json::array();
    // latch: where the part is, the clear asked for, the stamp of hw/inputs that showed the input of the part fall
    // since (below 0: none), how many clears of press went out.
    Latch latch = Latch::kRest;
    uint32_t clear = 0;
    double fall_stamp = -1;
    int clears = 0;
    // link: the counts of the step.
    LinkSum link;
  };

  // The emergency a part of mode press brought, which the program releases itself. It exists only while every
  // condition holds: gone, the emergency waits for emergency.reset.
  //  - the input switched and its emergency followed within the limit of the step (confirmed);
  //  - since the input switched hw/status never showed a bit other than this emergency and LATCH;
  //  - the driver counts its latches, and the release carries the count of the last hw/status;
  //  - the mower is in IDLE.
  // With level the emergency came by lifting or tilting the mower in a step imu instead of an input (NoteTilted): the
  // reason was 0 right before, STOP is not pressed, the mower never left IDLE, and a try waits until the mower stands
  // still and as level as at the start of the step for kLevelTime.
  // A try comes at the earliest kReleaseEvery after the input switched and then as often; where the board does not
  // hold the input, only once it is free. The tries end kReleaseAfter (with level kLevelAfter) after the step. Only
  // hw/status tells the outcome.
  struct OwnLatch {
    std::string role;
    uint32_t bit = 0;
    bool held = false;
    bool confirmed = false;
    double edge = 0;
    double last_try = -1;
    // No try after this; below 0 while the step runs.
    double until = -1;
    // level: gravity at the start of the step (m/s²), how far off it still counts as level (deg), and since when the
    // mower stands so (below 0: it does not).
    bool level = false;
    double rest[3] = {0, 0, 0};
    double level_limit = 0;
    double level_since = -1;
  };

  const Step& StepOf(const Run& run) const {
    return list_.steps[run.step];
  }
  Record& RecordOf(const Step& step) {
    return records_[step.id];
  }
  bool NeedsMet(const Step& step) const;
  // What a step the OS ends by itself waits for holds now: the condition of done_when, the keys of geometry.
  bool Met(const Step& step) const;
  std::string Shown(const Step& step) const;
  json Blocked(const Step& step, double now) const;
  json Values(const Step& step, double now, bool final) const;
  std::optional<Refusal> Common(const json& params, const Step** step) const;
  void Changed();
  void End(const Step& step, const std::string& state, const std::string& reason, const std::string& message,
           json fields, double wall);
  void Pass(const Step& step, double now, double wall);
  // The cause of a failed safety step into the lock, and out again when it passes.
  void CloseLock(const Step& step, const std::string& reason, const json& fields, double wall);
  void ReleaseLock(const Step& step);
  // A reset into the lock, unless one is there: only a passed summary takes it away.
  void CloseWithReset(double wall);
  // A safety step the record has failed with a reason that closes, without its cause in the lock: in again.
  void RestoreCauses();
  bool LockOpen() const;
  json SafetyState() const;
  // The part of the running safety step saw nothing within its time: it asks pressed. On yes it fails with reason and
  // fields, on no or without an answer within kSetupPressedTime it ends open with NOT_DONE.
  void AskPressed(const std::string& reason, json fields, double now, double wall);
  void TickPressed(double now, double wall);
  std::optional<Refusal> AnswerPressed(const Step& step, const json& params, double now, double wall);
  // The step released the emergency of a press: it asks go_on with zero commands and the blade off. Yes goes on with
  // what moves next, no or no answer within kSetupPressedTime ends the step open with STOPPED; a wheel or the blade
  // that turns meanwhile fails it, any emergency ends it as everywhere.
  void AskGoOn(double now, double wall);
  void TickGoOn(double now, double wall);
  std::optional<Refusal> AnswerGoOn(const Step& step, const json& params, double now, double wall, const Caller& by);
  // NOT_STARTER unless by started the running step.
  std::optional<Refusal> StarterRefused(const Caller& by) const;
  // Whether the release of the emergency of a press takes too long: kReleaseWithin from its input free, which the user
  // has kSetupPressedTime for.
  bool ReleaseLate(double now);
  // Whether a step of this check can ask go_on.
  static bool CanGoOn(const Step& step);
  // Whether a step of this check can ask pressed.
  // An image as setup.get and setup.platforms show it: {name, sha256, bytes, type}, an accent without type; null
  // for a name that is empty or not in images.
  static json ImageOf(const std::map<std::string, std::pair<std::string, int>>& images, const std::string& name,
                      bool accent);
  static bool CanAsk(const Step& step);
  void Fail(const std::string& reason, const std::string& message, json fields, double now, double wall);
  bool StageDone(const std::string& stage) const;
  bool Complete() const;
  std::string FirmwareText() const;
  // hw/capabilities came and every board in it names its firmware.
  bool FirmwareTold() const;
  static bool Fresh(double last, double now, double limit);
  bool Signal(const std::string& role) const;
  // The assigned lines a part of this role can switch.
  std::vector<const Line*> LinesOf(const std::string& role) const;
  bool LinesActive(const std::string& role) const;
  void NoteLines();
  void WatchOwnLatch();
  void TickRelease(double now);
  void EndRun(double now);
  // setup/motion of the step ends at once, and no hw/silence or hw/end of it goes out any more.
  void EndMotion(const Step& step);
  // Takes inputs.learn of the step out of the parameter file, if the program put it there.
  void ForgetLearning(const Step& step);
  // The reasons of the emergency that hold back a restart of the OS: all but those a restart ends or leaves alone.
  uint32_t ReasonsAgainstRestart() const;
  bool RestartAllowed(double now) const;
  void WantRestart();
  void TickLearning(double now);
  // The answer of a choice that is ok, empty else.
  std::string ChoiceOf(const Step& choice) const;
  // An answered choice names the step in value_required: setup.skip does not take it.
  bool Required(const Step& step) const;
  // setup.skip takes the step.
  bool MaySkip(const Step& step) const;
  // A step skipped before it was required, or with an OS that let it, is open again.
  void ReopenRequired();
  // What the answered choices with value_params and the answered driving_values write, {node: {key: value}}, a later
  // step winning. A driving value above the one of the platform counts only as loosened (Record); one the file kept by
  // hand sets is left out.
  json ChoiceParams() const;
  // The parameter file holds what ChoiceParams gives and nothing else of value_params and driving_values; after a
  // change the OS restarts with it. Also after an update that changed the values of an answer. Dimensions and driving
  // values that change in the file count as GeometryChanged.
  void TickChoiceParams(double now, double wall);
  // The parameter file with what ChoiceParams gives now.
  Layer WithChoices() const;
  // The mower still runs with other values than the parameter file and ChoiceParams give (StartedWith), whether they
  // are in the file yet or not: no step measures or moves until the OS restarted.
  bool ValuesWait() const;
  // Why a step waits for that restart, none without ValuesWait.
  std::optional<Refusal> WaitRefused() const;
  // Why nothing starts while another mower is chosen and the restart as it is still to come.
  std::optional<Refusal> ChoiceWaits() const;
  // The dimensions or the driving values changed, with an answer or in the parameter file: the safety steps and the
  // summary count again, and an open lock closes.
  void GeometryChanged(double wall);
  // The dimensions of the platform are those of this mower, by the choice of the mower where the list has one.
  bool KnownMower() const;
  // The user chose another mower than those of the platform.
  bool ChosenOther() const;
  bool Confirmed(const Step& step) const;
  // What the safety steps were passed with changes: an open lock closes.
  void CloseMeasured(double wall);
  void TickAssign(double now, double wall);
  void EnterAssign(Assign stage, double now);
  void BeginAssignPart(double now, double wall);
  void FinishAssign(double now, double wall);
  void NoteLevels();
  // Takes the levels of the lines as those at rest: a change is counted from here.
  void TakeLevels();
  // Ends a part of inputs_assign no single line came for: AMBIGUOUS after more than one changed, else NO_LINE.
  void FailNoLine(const std::string& message, double now, double wall);
  bool AtRest() const;
  bool TableApplied(const Step& step) const;
  std::optional<Refusal> AnswerAssign(const Step& step, const json& params);
  std::optional<Refusal> AnswerDelays(const Step& step, const json& params, double now, double wall);
  // What keeps a step inputs_assign from writing for the driver and restarting it; nothing when it can.
  std::optional<Refusal> AssignRefused(double now) const;
  // What keeps an answer from being written and the OS from restarting with it; nothing when it can.
  std::optional<Refusal> RestartRefused(double now) const;
  // One or more values of a step driving_values, all or none. One above the platform needs STOP pressed on the mower
  // within kStopProof, unless the mower drives with as much already; a press counts once.
  std::optional<Refusal> AnswerDriving(const Step& step, const json& params, double now, double wall);
  // What a step takes for this one of driving_: from the strictest to the loosest, the platform within.
  std::pair<double, double> DrivingRange(const std::string& id) const;
  // The values given above the platform go back to it.
  void DropLoosened();
  // A value the mower does not drive with although it started with the file as wanted is no answer: the platform holds,
  // and the safety steps open again.
  void DropRefused();
  // The run of a step inputs_assign that waits for the driver after a restart, with every part taken (apply) or none.
  Run AssignRun(const Step& step, bool apply, double wall) const;
  // The delay the line of a part gets (ms): what setup.answer set for it, at most the one of the step list.
  int DelayOf(const Step& step, const Part& part) const;
  bool IsRun(const Step& step) const;
  // motion.cpp: the steps that move the wheels.
  static bool IsDrive(const Step& step);
  // What keeps a step that moves the wheels from starting now; the first of them refuses setup.start.
  std::vector<Refusal> DriveProblems(const Step& step, double now) const;
  void BeginDrive(double now, double wall);
  void TickDrive(double now, double wall);
  void NoteDriverBack(const Hardware& hardware, double now);
  void TickWheels(double now, double wall);
  // ground.cpp: the step on the ground.
  static bool IsGround(const Step& step);
  // The part of the running step ground is one the user ends by an input: stop or bumper.
  bool GroundPress() const;
  // What the part of the running step ground drives with.
  Command GroundCommand() const;
  // What keeps the step ground from starting besides what keeps every step that moves.
  std::vector<Refusal> GroundProblems(double now) const;
  void BeginGroundPart(double now, double wall);
  void TickGround(double now, double wall);
  // ground: the wheels stand after the stop of a part; false once the step failed.
  bool GroundStood(double max_time, double max_way, double now, double wall);
  void GroundTurnDone(double now, double wall);
  void GroundStraightDone(double now, double wall);
  void NextGroundPart(double now, double wall);
  json GroundValues(const Run& run, const Step& step) const;
  // blade.cpp: the step blade.
  static bool IsBlade(const Step& step);
  bool BladePress() const;
  // What keeps the step blade from starting besides what keeps every step that moves.
  std::vector<Refusal> BladeProblems(const Step& step) const;
  // The driver does not allow the blade: true when the start wrote allow_blade and asked for the restart.
  bool AllowBlade(const Step& step);
  void BeginBladePart(double now, double wall);
  void TickBlade(double now, double wall);
  void NextBladePart(double now, double wall);
  bool BladeTurns(const Step& step) const;
  // The lease of the requests of the step: its own, at most the one of the driver (s).
  double BladeLease(const Step& step) const;
  double BladeLimit(const Step& step, const std::string& part) const;
  // final: the part that ran without a stand is not ok.
  json BladeValues(const Run& run, const Step& step, bool final) const;
  // firmware.cpp: the owner measurement of firmware.
  // Its steps are shown: firmware_source none or older, or forced; and offered to start (not older).
  bool MeasureShown() const;
  bool MeasureOffered() const;
  // The program restarts the OS when this step starts or ends now (state steps[].restart).
  bool RestartsOS(const Step& step) const;
  bool Shows(const Step& step) const {
    return !step.firmware || MeasureShown();
  }
  const Step* FirmwareStep() const;
  const Step* LinkStep() const;
  // What keeps a step with firmware from starting; the first refuses setup.start.
  std::vector<Refusal> MeasureProblems(const Step& step) const;
  // setup.start of a step with firmware; true when the start is done (a restart for the blade).
  bool StartMeasure(const Step& step, double wall);
  json& Measure();
  const json& MeasureRecord() const;
  // {passed, needed, failed, written} of the firmware measurement.
  json MeasureCounts() const;
  // firmware_source of hw/capabilities; null until they came.
  json FirmwareSource() const;
  json* CurrentRun();
  // Operator errors the step may still have in the running measurement run; null without one.
  json OperatorErrorsLeft(const Step& step) const;
  std::string BoardVersion(const std::string& board) const;
  bool MeasureClosed() const;
  // The new driver of a step driver_end with firmware: it starts with the measurement closed (FIRMWARE_INCOMPATIBLE)
  // until it hears the signal again, which the release of the step clears; the bits it may show meanwhile.
  uint32_t ReturnBits() const;
  std::string FirmwareEntry() const;
  // A step with firmware ended: its result into the run; a real failure or too many operator errors end the run.
  void NoteMeasured(const Step& step, const std::string& state, const std::string& reason, const std::string& message,
                    const json& fields, double wall);
  void EndMeasureRun(const std::string& result, const std::string& reason, double wall);
  // Takes the entry out of measured_firmware; true when it was there.
  bool Revoke(const json& entry);
  // The withdrawals that are not on the disk yet are kept in the record: a run that failed adds one, enough passed runs
  // take it out. RevokeFailed tries them again, after a restart too.
  void KeepRevoke(const json& entry, bool due);
  void RevokeFailed();
  void TickOpening(double now, double wall);
  void BeginMeasured(double now, double wall);
  void TickClears(double now);
  void AskClear(double now);
  // Releases the emergencies in allowed (ReleaseMeasured) while no input shows.
  void ReleaseMeasured(double now, const std::string& why, uint32_t allowed);
  // The emergencies a step of the measurement may open at its start: the firmware, the latch and the inputs the
  // steps before it left latched.
  uint32_t Openable() const;
  void TickLink(double now, double wall);
  json LinkValues(const LinkSum& sum, const Step& step, bool final) const;
  // The first value of LinkValues outside of its bounds, as fields of LIMIT; nothing when all hold.
  void JudgeProof();
  // The refusal while an update or the firmware hold holds the mower.
  std::optional<Refusal> HoldRefused() const;
  std::optional<json> LinkFault(const LinkSum& sum, const Step& step) const;
  void TickLatch(double now, double wall);
  void LatchPartDone(double now, double wall);
  json LatchValues(const Run& run, const Step& step) const;
  void BeginFirmware(const Step& step, double now, double wall);
  void TickFirmware(double now, double wall);
  json FirmwareValues(const Step& step) const;
  void ForgetFirmware(const Step& step);
  // A part or round is done: the next round from the first part, or false after the last.
  bool NextRound(double now, double wall);
  int Rounds(const Step& step) const;
  // summary.cpp: the step that opens the lock.
  static bool IsSummary(const Step& step);
  static bool IsHardware(const Step& step);
  void MarkHardware();
  std::vector<Refusal> HardwareProblems() const;
  void BeginHardware(const Step& step, double wall);
  void TickHardware(double now, double wall);
  // The step platform is ok while the OS runs as a mower (platform_), open in the stage of the choice.
  void MarkPlatform();
  // What keeps the step summary from starting; the first of them refuses setup.start.
  std::vector<Refusal> SummaryProblems(double now) const;
  // The safety steps of the list that are not ok, or that a cause in the lock names.
  std::vector<const Step*> SafetyStepsDue() const;
  // The steps of the stage dimensions that are not ok: the summary comes only after the dimensions are confirmed.
  json DimensionsDue() const;
  // The longest stand time a passed step silence measured; nothing without one.
  std::optional<double> LongestSilence() const;
  void BeginSummary(const Step& step, double wall);
  void TickSummary(double now, double wall);
  // The run of a step summary that waits for the driver after its restart.
  Run SummaryRun(const Step& step, double wall) const;
  // What the running step summary wrote.
  json SummaryValues(const Step& step) const;
  // A summary that ended without passing: the parameter file gets back what it had.
  void ForgetSummary(const Step& step);
  // A safety step failed: a passed summary is open again.
  void ReopenSummary();
  // setup.reset: the settings the program wrote come out of the parameter file, and a lock the program opened closes.
  void ResetSettings(double wall);
  // Takes the settings of the program out of layer_; true when one was there. Again after a write that failed.
  bool EraseSettings();
  // The safety steps that are ok and the summary that passed, where their result names other firmware than the
  // boards report now: ids in the order of the list. Empty while a board has not told, with a date by hand, and for a
  // driver that judges the firmware itself (firmware_source). A result written before every board told does not count.
  json OtherFirmware() const;
  // The event SETUP_NOTE once for every firmware the boards report other than the measured one. Nothing closes.
  void TickFirmwareNote();
  // Who gave the date of hw/capabilities: hand, program, or empty without a date.
  std::string SafetySource() const;
  const Step* SummaryStep() const;
  // The part of the running step that waits for its input took it: trigger, expected emergency and own latch.
  bool TakeTrigger(const Part& part, double now);
  void NoteTrigger(double now);
  void NoteStop(const Hardware& hardware, double now);
  // kEnter of a step that turns the wheels: whether they may start now (kArmZero); fails the step without SETUP.
  bool InSetup(double now, double wall);
  void EnterDrive(Drive drive, double now, double wall);
  void NextPass(double now, double wall);
  void DriveFail(const std::string& reason, const std::string& message, json fields, double now, double wall);
  // The emergencies that may stand now in the running step, LATCH with them; anything else ends it.
  uint32_t AllowedNow() const;
  bool Standing(double now) const;
  bool Started() const;
  // speed (m/s) of a step, at most what the driver lets a wheel turn at.
  double Reachable(double speed) const;
  bool Turning(double speed) const;
  double Speed(const Step& step) const;
  double TurnRate(const Step& step) const;
  std::optional<Refusal> AnswerWheel(const Step& step, const json& params, double now, const Caller& by);
  json DriveValues(const Run& run, const Step& step, bool final) const;
  json MotionOf(const Step& step) const;
  // The position has the solution the step asks for.
  bool SolutionOk(const Step& step) const;
  void BeginPart(double now, double wall);
  void PartDone(double now, double wall);
  void TickBoard(double now, double wall);
  void TickInput(double now, double wall);
  void TickImu(double now, double wall);
  void NoteTilted(const Hardware& before, double before_at, double now);
  void NoteLevel(const ImuSample& sample, double now);
  void TickPosition(double now, double wall);
  void TickWaiting(double wall);
  void TrackWorld(double now);
  double QualityRate(double now) const;
  json BoardValues(const Run& run, const Step& step, double elapsed, bool final) const;
  std::optional<double> ImuValue(const Run& run, const std::string& move) const;

  StepList list_;
  std::string platform_;
  json platforms_ = json::array();
  // The name of the platform package the OS runs as; empty in the stage of the choice.
  std::string chosen_;
  bool fixed_ = false;
  std::optional<std::string> choice_;
  // When platform.json could not be written for it (below 0: not tried, or written).
  double choice_failed_ = -1;
  std::map<std::string, Record> records_;
  int version_ = 1;
  bool writable_ = true;
  bool changed_ = false;
  std::vector<Event> events_;
  std::optional<Run> run_;

  Hardware hardware_;
  double hardware_at_ = -1;
  // STOP on the mower as the driver hears it: free since the last press, in one run of the driver without a gap; when
  // it was pressed last, below 0 for never or used up.
  bool stop_free_ = false;
  double stop_pressed_at_ = -1;
  std::vector<Line> lines_;
  double inputs_stamp_ = 0;
  std::optional<OwnLatch> own_;
  // The inputs latched when the last step of the measurement ended, less those released since.
  uint32_t measure_left_ = 0;
  std::optional<ReleaseRequest> release_;
  bool inputs_known_ = false;
  bool learning_ = false;
  Layer layer_;
  // As the file is on disk: what layer_ goes back to when a write fails; when one did last (below 0: none).
  Layer layer_disk_;
  json started_with_ = json::object();
  double layer_failed_ = -1;
  bool layer_set_ = false;
  std::set<std::string> shadowed_;
  std::map<std::string, DrivingValue> driving_;
  // The file differs from layer_; it is with the node to be written.
  bool layer_dirty_ = false;
  bool layer_pending_ = false;
  // A restart is to be asked for; when it was (below 0: not yet, or one that did not come).
  bool restart_wanted_ = false;
  double restart_sent_ = -1;
  bool drivers_on_ = true;
  // setup.reset took settings out that are not on disk yet: tried again until a write goes through.
  bool settings_due_ = false;
  // A step inputs_assign ended without its table: the driver may still learn.
  bool leave_learning_ = false;
  Capabilities capabilities_;
  bool capabilities_known_ = false;
  double imu_at_ = -1;
  int solution_ = 0;
  double accuracy_ = 0;
  double fix_x_ = 0;
  double fix_y_ = 0;
  std::deque<double> fixes_;
  // gps/quality as the step position judges it.
  int quality_solution_ = 0;
  double quality_accuracy_ = 0;
  std::deque<double> qualities_;
  std::optional<DatumRequest> datum_due_;
  World world_;
  // The mower left the station, mowed and is on its way back by itself: what dock_test and mow wait for.
  bool undocked_ = false;
  bool mowed_ = false;
  bool docking_ = false;
  double docking_idle_since_ = -1;
  std::set<std::string> reached_;
  // hw/wheel_odom: the last speeds, the same filtered, when they came, and since when both stood below kStandSpeed.
  double left_ = 0;
  double right_ = 0;
  double left_filtered_ = 0;
  double right_filtered_ = 0;
  double wheels_at_ = -1;
  // Of Tick: the last one, and how long it was after the one before.
  double ticked_ = -1;
  double since_tick_ = 0;
  double still_since_ = -1;
  // still_since_ by the stamp of that hw/wheel_odom, below 0 for none.
  double still_stamp_ = -1;
  // Since when the blade turns below still_rpm of the running step (below 0: it turns or does not report).
  double blade_still_since_ = -1;
  double track_ = 0;
  int restarts_left_ = 0;
  // The step to end setup/motion for, and the services to call.
  std::optional<std::string> motion_end_;
  std::optional<double> silence_due_;
  bool end_due_ = false;
  // The lock as the file holds it, whether it is to be written, and whether the last write went through.
  mowbite_hold::LockRecord lock_;
  bool lock_due_ = false;
  bool lock_writable_ = true;
  // time/clock.
  bool clock_ok_ = false;
  std::string clock_reason_ = "never_synced";
  // The date setup.reset took out of the parameter file: the driver keeps it until the next restart.
  std::string reset_date_;
  std::string software_;
  // The firmware the last SETUP_NOTE of OtherFirmware named, kept in the record; empty while none stands.
  std::string firmware_noted_;
  // OtherFirmware of the last tick.
  json other_firmware_ = json::array();
  // The step blade whose allow_blade waits for the parameter file to be written.
  std::string allow_step_;
  // The owner measurement: firmware_measure_force, the last clear asked for and the last one the driver sent with
  // when it came and its clear_stamp, when the program last asked one by itself, the link counts of the run, the last
  // hw/link_stats, and the step to send the end of setup/firmware_measure for.
  bool force_ = false;
  uint32_t clear_seq_ = 0;
  uint32_t clear_sent_ = 0;
  double clear_sent_at_ = -1;
  double clear_sent_stamp_ = 0;
  double clear_auto_at_ = -1;
  LinkSum run_link_;
  // Ids of unknown modules the step link of the run saw; later ones fail the step firmware.
  std::set<uint16_t> link_ids_;
  std::optional<LinkCounts> link_last_;
  FirmwareProof proof_;
  double link_at_ = -1;
  std::optional<std::string> measure_end_;
};

}  // namespace mowbite_setup

#endif  // MOWBITE_SETUP_PROGRAM_H
