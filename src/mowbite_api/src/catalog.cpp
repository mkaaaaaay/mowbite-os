#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <utility>

#include "fields.h"
#include "internal.h"
#include "mowbite_api/catalog.h"
#include "mowbite_api/setup.h"

namespace mowbite_api {

namespace {

using namespace fields;

// An optional whole number with a unit.
Field Count(std::string name, std::string unit, std::string text) {
  return {std::move(name), Type::kInteger, std::move(unit), false, std::move(text), {}, false, {}, ""};
}

// A number of this unit from min to max.
Field Ranged(std::string name, std::string unit, double min, double max, std::string text, bool required = true) {
  Field field = Number(std::move(name), std::move(unit), std::move(text), required);
  field.min = min;
  field.max = max;
  return field;
}

// A whole number of this unit from min to max.
Field Whole(std::string name, std::string unit, double min, double max, std::string text, bool required = true) {
  Field field = Ranged(std::move(name), std::move(unit), min, max, std::move(text), required);
  field.type = Type::kInteger;
  return field;
}

// The running kernel of a Tron, in host.confirm_start.
Field KernelOf(bool required) {
  return Object("kernel", "Tron only: the running kernel",
                {Text("release", "As uname -r"), Text("kind", "mowbite: the MowBite kernel, else vendor", true,
                                                     {"mowbite", "vendor"})},
                required);
}

Field KernelChecks(bool required) {
  return Open(Object("checks",
                     "Tron only: {check: ok | missing} of the hardware MowBite OS needs under this kernel (wlan, mcu, "
                     "cameras, npu, modem, watchdog); ok once the kernel brought up its drivers",
                     {}, required));
}

Field Client() {
  Field field = Text("client", "Who sent the command (app, ha), for the log and the events of its step", false);
  field.pattern = kClientPattern;
  return field;
}

// Of a command of TakesMark.
Field Mark() {
  return Text("mark",
              "mark of the robot_state received last when the user asked, sent again unchanged: older than 10 s or of "
              "an earlier run the command is refused with COMMAND_LATE and nothing happens. Without it, it always "
              "counts",
              false);
}

// state and sub_state as robot_state has them right after the command, then the fields of the command.
std::vector<Field> Answer(std::vector<Field> fields = {}, std::vector<std::string> states = {}) {
  std::vector<Field> out = {
      Text("state", "current_state of robot_state right after the command", true, std::move(states)),
      Text("sub_state", "current_sub_state of robot_state right after the command")};
  for (auto& field : fields) out.push_back(std::move(field));
  return out;
}

// Of a command that sets the standing mower going.
Field Announced() {
  return Number("announced_s", "s",
                 "Only over rpc/remote: how long the mower announces it (REMOTE_START) before it checks again and "
                 "drives",
                 false);
}

// Of a command that sets the standing mower going, while the platform rests.
Field Waking() {
  return Bool("waking",
              "Only true: the mower wakes from standby first (standby of robot_state), then it checks again and "
              "drives, at most 15 s later",
              false);
}

// A command of the logic: client and the params of the command, its answer, the event of its refusal and its actions.
Command Logic(std::string name, std::string text, std::vector<Field> params, std::vector<Field> result,
              std::string refused, std::vector<CommandAction> actions, std::string offered = "") {
  params.insert(params.begin(), Client());
  if (TakesMark(name)) params.push_back(Mark());
  return {std::move(name), std::move(text), std::move(params), std::move(result), std::move(refused),
          std::move(actions), std::move(offered)};
}

const std::string kIdle = "mower_logic:idle/";
const std::string kMow = "mower_logic:mowing/";
const std::string kRecord = "mower_logic:area_recording/";
const std::string kManualOffered = "only where the platform offers manual mowing (manual_mowing)";

Field TrimmedPoints() {
  return Integer("trimmed_points", "Points cut off where the ring ran past its start, 0 for none");
}

// A switch as OpenMower sends it in robot_state: 0 or 1.
Field Switch(std::string name, std::string text) {
  return {std::move(name), Type::kInteger, "", true, std::move(text), {}, false, {}, ""};
}

Field NoParams() {
  return Object("params", "None", {}, false);
}

// mode and ntrip of the mobile connection, in its status and in host.cellular_set.
Field CellularMode(bool required) {
  return Text("mode", "off, always or no_wifi", required, {"off", "always", "no_wifi"});
}

Field NtripWay(bool required) {
  return Text("ntrip", "wifi, cellular or auto", required, {"wifi", "cellular", "auto"});
}

// The answer of ntrip.get, .set and .delete.
Field NtripAccess() {
  return Object("result", "The stored access to the caster; of user and password only whether they are set",
                {Bool("configured", "Whether an access is stored"),
                 Text("host", "Host of the caster", false), Integer("port", "Port of the caster", false),
                 Text("mountpoint", "Mountpoint at the caster", false),
                 Integer("version", "NTRIP version, 1 or 2", false), Bool("has_user", "A user is stored", false),
                 Bool("has_password", "A password is stored", false),
                 Text("error", "Why a stored file cannot be used", false)});
}

// Answer of a job of the modem that runs in the background; host.cellular_get.job tells how it goes.
Field Accepted() {
  return Object("result", "Taken: the job runs in the background", {Bool("accepted", "Always true")});
}

Field Deleted() {
  return Object("result", "How many were deleted", {Integer("deleted", "Number of files deleted")});
}

Field GeometryAnswer() {
  return Object("result", "The geometry now",
                {Object("settings",
                        "By key of x-geometry: value, default (the platform's), stored (entered by the user), type "
                        "(number, points or shape), unit, min and max of a number, settable, and for a settable key "
                        "confirmed (unix s the user set or confirmed its value, null before)"),
                 Integer("version", "Goes up with every change; robot.geometry.set needs the one read last"),
                 Text("platform", "The platform whose file gives the defaults"),
                 Object("calibration_fixed",
                        "The keys of x-geometry with calibrated the calibration drive leaves as they are: its result "
                        "has them skipped and does not ask for them",
                        {List("value", "The list now", Type::kString),
                         List("default", "The platform's list", Type::kString),
                         Bool("stored", "Whether the user set the list")}),
                 Rows("blade_sizes",
                      "The blade discs the mower comes with, [] where the platform names none. The one mounted is "
                      "the one with the value of mower_width; with none of them the user entered another width",
                      {Text("id", "Which one", true, BladeSizeIds()),
                       Number("value", "m", "mower_width with it, for robot.geometry.set")}),
                 Rows("wheel_sets", "The sets of wheels the mower is sold with, [] where the platform names none",
                      {Text("id", "Which one", true, WheelSetIds())}),
                 Nullable(Text("wheel_set",
                               "The id of wheel_sets the user says is on the mower, null while nobody said so. It "
                               "changes no dimension and opens no step of the setup",
                               true, WheelSetIds()))});
}

// calibration_applied of the geometry, applied in calibration.result: the last calibration.apply.
Field CalibrationApplied(bool required) {
  return Object("applied", "The last calibration.apply of this result, null before one",
                {Text("result_id", "id of the result it took from"), Integer("t", "unix s, when"),
                 List("keys", "The keys it took, [] for none", Type::kString),
                 Integer("geometry_version", "version of robot.geometry right after it"),
                 Object("values", "Each key of x-geometry with calibrated and its value right after it")},
                required);
}

// The answer of robot.geometry.get under another name.
Field GeometryAs(std::string name) {
  Field field = GeometryAnswer();
  field.name = std::move(name);
  return field;
}

// An effect of the lights, as light.get_profile has its effects and limits.
Field LightEffect(std::string name, std::string text) {
  return Object(std::move(name), std::move(text),
                {Text("effect", "One of the effects of light.get_profile"),
                 List("colors", "1 to limits.colors texts #rrggbb; none for off and rainbow", Type::kString, false),
                 Number("period", "s", "Time of one cycle of the effect; gradient, rainbow and level may be 0", false),
                 Number("brightness", "", "0 to 1 of what the OS allows", false)});
}

std::vector<std::string> SoundSituationNames() {
  std::vector<std::string> names;
  for (const auto& situation : SoundSituations()) names.push_back(situation.name);
  return names;
}

Field BoardSounds() {
  return Nullable(Text("board_sounds",
                       "The sounds the mower plays by itself: own (they play), quiet (turned off while the OS plays "
                       "its sounds), pending (the board did not take the last word of sound.speaker yet); null where "
                       "the OS does not ask for the speaker",
                       true, {"own", "quiet", "pending"}));
}

const char kSoundOffered[] =
    "with a speaker: a sound card once at least one sound is there, a board that plays files once it answers";
// talk.*: only in rpc.app_methods.
const char kTalkOffered[] =
    "in rpc.app_methods, over the branch of an account of the app: with a sound card (not a board that plays files), "
    "talk_max_gain and talk_path on the platform, once mowbite_camera runs; NO_MEDIA_SERVER while its stream server "
    "does not";
const char kSpeakerAsked[] =
    "where the OS cannot tell whether a speaker is connected: speaker of sound.list is not null";

// update.* and host.* are answered by mowbite-host on the broker, also while the OS is off.
const char kHostOffered[] = "while mowbite/host/status says online";
const char kPowerOffOffered[] =
    "while mowbite/host/status says online and lists it: a mower whose base cuts the power of its boards too";

Field CellularStatus() {
  return Object("result", "The mobile connection", CellularFields());
}

// host.cellular_* and host.esim_*: listed by mowbite-host only where the platform has a modem.
const char kModemOffered[] = "while mowbite/host/status says online and lists it: a mower with a modem";

// host.hotspot_*: switching on lets more devices into the home WLAN; Home Assistant has no use for them.
const char kHotspotOffered[] =
    "never in rpc.methods or on rpc/request: only in the box of a confirmation (auth.confirmed), only for a device "
    "of the app (NOT_APP for Home Assistant), where repeater of mowbite/host/status is not null (else UNSUPPORTED)";

// repeater of mowbite/host/status, and the answer of host.hotspot_get and host.hotspot_set.
Field RepeaterStatus() {
  return Object(
      "result", "repeater of mowbite/host/status",
      {Text("mode", "off or repeater: the mower sends the home WLAN on under its name and key", true,
            {"off", "repeater"}),
       Text("state", "off, on (the access point is up) or held (wanted, but not up)", true, {"off", "on", "held"}),
       Nullable(Text("reason",
                     "Why it is held, a reason of HOTSPOT; null while it starts. With state off why the mower "
                     "switched it off, until it is switched on again: LOGIN, the login was opened; ROUTER_SILENT, the "
                     "router went silent twice within a day")),
       Integer("devices", "Devices at the access point now; nothing else about them is kept")});
}

// host.remote_*: listed by mowbite-host only where it keeps the broker of the mower.
const char kRemoteOffered[] =
    "while mowbite/host/status says online and lists it: a mower whose broker MowBite set up";

// mowbite/host/remote, and the answer of host.remote_*; url only of host.remote_login.
std::vector<Field> RemoteFields() {
  return {Bool("available", "The mower can do it; false with the reason NO_TUN or NOT_IN_OS", true),
          Bool("enabled", "It is wanted, over restarts too", true),
          Text("state",
               "off; held (wanted, but it does not run, reason says why); connecting (no way out to the account now); "
               "needs_login (the owner has to sign in on the page of host.remote_login); needs_approval (the owner "
               "has to allow the mower in the account); on",
               true, {"off", "held", "connecting", "needs_login", "needs_approval", "on"}),
          Nullable(Text("reason", "With held, and with off where it is not available: a reason of REMOTE_ACCESS")),
          Nullable(Text("name",
                        "The full name of the mower, with the name of the network it is in "
                        "(mowbite.tail1234.ts.net); null while it is not signed in")),
          Nullable(Text("address", "Its IPv4 address there, null while it is not signed in")),
          Nullable(Integer("expires",
                           "The end of the sign-in (unix s); null while it is not signed in or the account sets none")),
          Integer("port", "The MQTT port for away from home (WebSocket) at name and address", true)};
}

// mowbite/host/firmware and the answer of firmware.get.
std::vector<Field> FirmwareFields() {
  return {Rows("boards", "Every board with firmware of its own",
               {Text("board", "rtk (positioning), chassis (drive) or cutter (blade)", true,
                     {"rtk", "chassis", "cutter"}),
                Nullable(Text("running", "The version it told the OS last, null while it tells none", true)),
                Nullable(Text("offered", "The version firmware.update writes, null for none. While locked names the "
                                         "board, or none, also the same version once more", true)),
                Bool("missing", "A newer version is known, but its file is not on the mower", true)}),
          Nullable(Object("job", "The firmware on its way, null for none",
                          {Nullable(Text("board", "The board, null when only the test runs and it is not known", true)),
                           Nullable(Text("to", "The version, null when it is not known", true)),
                           Text("phase", "gate (waits, reason says for what), stopping (MowBite OS stops), connect, "
                                         "write, verify, start, wait (the board), starting (MowBite OS starts and "
                                         "hears the boards), stop_test (the owner presses STOP on the mower once and "
                                         "releases it), check (the OS watches the link and the positions)",
                                true, {"gate", "stopping", "connect", "write", "verify", "start", "wait", "starting",
                                       "stop_test", "check"}),
                           Nullable(Integer("percent", "%, of phase write, null elsewhere", true)),
                           Nullable(Integer("round", "Which try of the write, null elsewhere", true)),
                           Nullable(Text("reason", "A reason of FIRMWARE: with gate what it waits for, with stop_test "
                                                   "EMERGENCY while an emergency has to be reset before STOP counts, "
                                                   "with check NO_POSITION while positions are missing", true)),
                           Nullable(Integer("ends_at", "When the time of stop_test or check is over (unix s), null "
                                                       "elsewhere", true))})),
          Nullable(Object("locked", "The mower stays where it is until this is done, null when it may drive",
                          {Nullable(Text("board", "The board to finish: every other one is refused with "
                                                  "FIRMWARE_LOCKED. null: any may be the one, suggest a board with "
                                                  "running null", true)),
                           Nullable(Text("reason", "Why, a reason of FIRMWARE; with STOP_TEST and "
                                                   "NO_POSITION firmware.stop_test is enough. null while a job runs or it is not known", true))})),
          Nullable(Object("last", "The last firmware.update, null for none",
                          {Nullable(Text("board", "The board", true)),
                           Nullable(Text("from", "The version before, null when it told none", true)),
                           Nullable(Text("to", "The version", true)),
                           Text("result", "refused: nothing was written", true, {"done", "refused", "failed"}),
                           Nullable(Text("reason", "A reason of FIRMWARE, null with done", true)),
                           Integer("t", "When (unix s)", true)}))};
}

const char kCameraOffered[] = "with at least one camera";

// openmower.*: on mowers with the MowBite Updater beside the OS (a compose stack), never on the Tron.
const char kUpdaterOffered[] =
    "while the MowBite Updater on 127.0.0.1:8083 says MowBite OS runs in OpenMower's place (os_switch on)";

Field OpenMowerStatus() {
  return Object(
      "result", "The way back",
      {Text("state",
            "ready: it can go back; running: a switch is on its way; failed: the last one stopped, reason says why "
            "and MowBite OS goes on; unavailable: the updater gave no answer at its last look",
            true, {"ready", "running", "failed", "unavailable"}),
       Nullable(Text("reason",
                     "With failed: not_docked or busy (the updater found the mower off the station or busy), stop, "
                     "back or keep (it stopped halfway; openmower.back goes on from there), other; null else",
                     true, {"not_docked", "busy", "stop", "back", "keep", "other"})),
       Nullable(Object("progress", "With running: the step of the updater; null else",
                       {Text("step", "The step of the updater, e.g. back", true),
                        Nullable(Integer("percent", "How far in %, null where the step tells none", true)),
                        Nullable(Integer("since", "Since when the step runs, unix time in s", true))},
                       true)),
       Nullable(Integer("t", "When the updater noted its last outcome, unix time in s; null for none", true)),
       Nullable(Object("last_back", "The last way back the updater noted, null for none",
                       {Integer("t", "When, unix time in s", true),
                        Text("map",
                             "os: OpenMower got the map of MowBite OS; os_lost: so, without what it could not take; "
                             "old: OpenMower kept its map from before; old_unsafe: so, the export of MowBite OS was "
                             "refused as unsafe",
                             true, {"os", "os_lost", "old", "old_unsafe"})},
                       true))});
}

const char kSetupOffered[] = "where the platform has a step list (setup/setup.yaml)";

const char kObstaclesOffered[] = "where the platform has an obstacle sensor (obstacle_sources of hw/capabilities)";
const char kEmergencyPhotosOffered[] = "where the platform gives still images (camera_shots of hw/capabilities)";

Field SetupAnswer() {
  Field state = SetupState();
  state.name = "result";
  state.text = "The state of the program after the call, as setup/json";
  state.defined = "setup";
  return state;
}

Field SetupStep() {
  return Text("step", "id of the step");
}

Field SetupVersion() {
  return Integer("version", "version of the state read last");
}

// The steps of sensors.history from first on, as "60, 300 or 900".
std::string HistorySteps(size_t first) {
  std::string text;
  for (size_t i = first; i < std::size(kSensorsHistorySteps); ++i) {
    if (i > first) text += i + 1 == std::size(kSensorsHistorySteps) ? " or " : ", ";
    text += std::to_string(kSensorsHistorySteps[i]);
  }
  return text;
}

Field UnixTime(std::string name, std::string text) {
  return {std::move(name), Type::kInteger, "unix s", true, std::move(text), {}, false, {}, ""};
}

// What the owner said an entry is (vision.obstacles.label); kept on the mower with the entry only.
Field ObstacleLabel() {
  return Object("label", "What the owner said it is, null without a label",
                {Text("verdict", "right: the kind is right, wrong: it is something else", true, {"right", "wrong"}),
                 Nullable(Text("class", "What it really is; with right null where not given", true,
                               ObstacleLabelClasses())),
                 Nullable(Text("other", "With class other: what it is, in the owner's words")),
                 UnixTime("t", "When it was given")});
}

// An obstacle as vision.obstacles.list has it; x, y and r in the map frame as map/json.
Field ObstacleRow() {
  return Rows(
      "obstacles", "The obstacles seen, last seen first",
      {Integer("id", "Its id, stable while it is in the list"), UnixTime("t", "When it was first seen"),
       UnixTime("last_t", "When it was last seen"), Integer("count", "How often it was seen anew"),
       Number("x", "m", "Middle in the map frame"), Number("y", "m", "Middle in the map frame"),
       Number("r", "m", "Radius on the ground"),
       Text("kind", "What it is", true, ObstacleKinds()),
       Text("class", "As the model of the platform names it, for the app only; empty for UNKNOWN"),
       Number("confidence", "", "Best score of the model, 0 to 1; 1 for UNKNOWN"),
       Text("camera_id", "The sensor that saw it, an id of camera.list for a camera"),
       Text("action", "What the mower did", true, ObstacleActions()),
       Nullable(Text("job_id",
                     "The job of mowing it was last seen in, the job_id of the events: while that job mowed, on the "
                     "way off the station before it or home after it. A sighting outside a job leaves it; null while "
                     "it was never seen in one")),
       Nullable(Number("keep_out_r", "m",
                       "While the mower keeps out of a circle around it (action avoided): its radius around x, y; "
                       "null without one")),
       Nullable(Number("left_out", "m", "With keep_out_r: m of the paths of the job left unmowed for it")),
       Nullable(Object("image", "Its photo, null without one",
                       {Text("name", "For vision.obstacles.image; stays while the entry stays"),
                        Text("sha256", "sha256 of the JPEG"), Integer("bytes", "Size of the JPEG"),
                        Integer("width", "Width in pixels"), Integer("height", "Height in pixels"),
                        Object("box", "Where it is in the photo, pixels from the top left",
                               {Number("x", "px", "Left edge"), Number("y", "px", "Upper edge"),
                                Number("w", "px", "Width"), Number("h", "px", "Height")})})),
       Nullable(ObstacleLabel())});
}

// unix s, or null when it is not known.
Field Time(std::string name, std::string text) {
  return Nullable(UnixTime(std::move(name), std::move(text)));
}

// The schedule of schedule.get; in schedule.set every key optional, each replaced whole.
Field Schedule(bool required) {
  const Field plan = Object(
      "plan", "A start time",
      {List("days", "1 Monday to 7 Sunday, none twice", Type::kInteger), Text("time", "HH:MM local, names the plan"),
       List("areas", "Area ids in order, none for every mowing area", Type::kString, false),
       Text("end", "HH:MM local, home then; not after time: the next day", false),
       Switch("dark", "1: also starts and mows in the dark"), Switch("sunset", "With dark 1: still home at sunset"),
       Switch("fresh", "1: a job of its own, the open one is dropped"),
       Ranged("angle_offset_deg", "deg", -180, 180, "Added to the lane direction of the planner for its job", false)});
  return Object(
      "schedule", "The schedule; its times local after tz",
      {Switch("enabled", "1: the plans start the mower"), Integer("min_battery", "% a plan waits for, 0 to 100"),
       Switch("skip_rain", "1: no start while the rain sensor is wet"),
       Switch("skip_forecast", "1: no start with rain now or in the next forecast_hours"),
       Integer("forecast_hours", "1, 2 or 3"), Switch("skip_cold", "1: no start below min_temp"),
       Integer("min_temp", "deg C: 3, 5, 8 or 10"), Text("tz", "POSIX TZ of the local times"),
       Rows("plans", "At most 32, no two at one time on a day", plan.fields),
       Nullable(Object("pause", "Paused through until, null for none",
                       {Text("until", "YYYY-MM-DD local"),
                        Field{"areas", Type::kAny, "", true, "all, or a list of area ids", {}, false, {}, ""}}))},
      required);
}

Field Required(Field field) {
  field.required = true;
  return field;
}

// The fields of an object all optional: what is left out stays as it is.
Field Partial(Field object) {
  for (auto& field : object.fields) field.required = false;
  return object;
}

Field ScheduleAnswer() {
  return Object(
      "result", "The schedule now",
      {Integer("schema", "Always 1"), Integer("version", "Goes up with every change; schedule.set may name it"),
       Bool("available", "Whether the schedule may start the mower now"),
       Nullable(Text("reason",
                     "Why not, else null: platform_off (not released yet: the setup releases it once its lock is open, "
                     "dock_test passed and so did every step the mower chosen may not skip; the platform file can "
                     "too), data_rollback (the data went back to an older backup and the map waits for "
                     "data.rollback.confirm; schedule.set still takes changes)",
                     true, {"platform_off", "data_rollback"})),
       Bool("clock_ok", "Whether the wall clock is safe for date, weekday and sun"),
       Nullable(Text("clock_reason", "Why it is not safe, null when it is", true,
                     {"never_synced", "clock_jump", "gnss_mismatch"})),
       Time("next_start", "The next start, now while a plan waits or is announced; null without one"),
       Schedule(true),
       Object("sun", "Of the local day after tz at the datum of the map; null without a datum or without one that day",
              {Time("rise", "Sunrise"), Time("set", "Sunset")})});
}

// The settings of the pushes as notify.get gives them; in notify.set every key optional.
std::vector<Field> NotifySettings(bool required) {
  Field topic = Text("topic", "ntfy topic, [A-Za-z0-9_-]{1,64}; empty for none", required);
  topic.pattern = kNotifyTopicPattern;
  std::string keys;
  for (const auto& event : NotifyEvents()) keys += (keys.empty() ? "" : ", ") + event.key;
  const Field events = List("events", "The events that send a push: " + keys, Type::kString, required);
  return {Bool("enabled", "false: nothing is sent, the rest stays", required),
          Text("server", "ntfy server, http(s)://host[:port][/path]", required),
          topic,
          Text("lang", "Language of the texts", required, {"de", "en"}),
          Text("name", "Name of the mower in the texts, at most " + std::to_string(kNotifyMaxName) +
                           " characters; empty: the mower",
               required),
          Text("url", "Address of MowBite for the button in the message; empty for none", required),
          events,
          Whole("remind", "min", 0, kNotifyMaxRemind, "Between reminders of a problem that stays; 0 for none",
                required),
          Whole("emergency_wait", "s", 0, kNotifyMaxEmergencyWait, "How long an emergency lasts before it is told",
                required)};
}

Field ReportKey() {
  Field key = Text("key", "32 random bytes in base64, made by the phone for the reports of an alarm alone; an address "
                          "already there gets it, without it the one of before stays. It never comes back",
                   false);
  key.pattern = "^[A-Za-z0-9+/]{43}=$";
  return key;
}

// A number of the SMS; in notify.sms_add only number and events are needed.
std::vector<Field> SmsFields(bool answer) {
  std::string keys;
  for (const auto& event : NotifyEvents()) {
    if (event.urgent) keys += (keys.empty() ? "" : ", ") + event.key;
  }
  Field number = Text("number", "+ and the country code, 7 to 15 digits; a number already there gets these settings");
  number.pattern = kSmsNumberPattern;
  Field quiet = Nullable(Object("quiet", "No SMS from to to, but of " + keys + "; null for never",
                                {Text("from", "HH:MM in the time zone of the schedule"),
                                 Text("to", "HH:MM, not the same as from; before from: over midnight")},
                                answer));
  return {number,
          Text("name", "Who it is, at most " + std::to_string(kNotifyMaxName) + " characters", answer),
          List("events", "The events that send an SMS, keys as in events", Type::kString),
          quiet,
          Bool("owner", "Gets the position of an alarm (numbers and a link to a map); false without", answer)};
}

Field NotifyAnswer() {
  std::vector<Field> fields = {Integer("schema", "Always 1")};
  for (auto& field : NotifySettings(true)) fields.push_back(std::move(field));
  fields.push_back(Bool("has_token", "A token for the ntfy server is stored; the token itself never comes back"));
  fields.push_back(List("pushes", "UnifiedPush addresses of the phones, oldest first; past " +
                                      std::to_string(kNotifyMaxPushes) + " the oldest goes",
                        Type::kString));
  fields.push_back(List("sealed", "Those of pushes with a key, which get the reports of an alarm", Type::kString));
  fields.push_back(Nullable(Object(
      "telegram", "The bot of the user that sends the pushes and the reports of an alarm to a chat; null without one",
      {Text("bot", "Its name at Telegram, without @"),
       Nullable(Text("chat", "Who it writes to, as the chat is called; null until someone opened the link")),
       Nullable(UnixTime("until", "While it waits for the link to be opened: how long, else null"))})));
  fields.push_back(Rows("sms", "Numbers that get SMS through the modem of the host, at most " +
                                  std::to_string(kNotifyMaxSms) + ", in the order they came",
                         SmsFields(true)));
  fields.push_back(UnixTime("snooze", "Reminders snoozed until then, 0 for not"));
  fields.push_back(Bool("stored", "Saved before: without, nothing is sent"));
  return Object("result", "The settings of the pushes", std::move(fields));
}

std::vector<Field> StatsAmounts() {
  return {Integer("blade_s", "Seconds the blade turned"), Number("mowed_m", "m", "Driven with the blade turning"),
          Number("driven_m", "m", "Driven without it, not in IDLE"),
          Integer("runs", "Left IDLE to undock or to mow")};
}

Field StatsAnswer() {
  std::vector<Field> hour = {UnixTime("t", "Start of the hour, a whole UTC hour")};
  for (auto& field : StatsAmounts()) hour.push_back(std::move(field));
  return Object(
      "result", "The statistics",
      {Integer("schema", "Always 1"), UnixTime("since", "Counting started then"),
       UnixTime("from", "The hours from then on: from of the request, later when the newest " +
                            std::to_string(kStatsMaxAnswerHours) + " are all"),
       Object("total", "Since counting started", StatsAmounts()),
       Rows("hours", "Each hour with something in it from from on, oldest first, the one going on last", hour),
       Rows("parts", "The parts to see to",
            {Text("key", "The part", true, {"blade", "clean"}),
             Number("due_h", "h", "Due again after so many blade hours"),
             Integer("base_blade_s", "total blade_s when it was last seen to"),
             UnixTime("done_at", "Last seen to, 0 not since counting started")})});
}

Field StopBookAnswer() {
  const auto cls = [] {
    return Text("class", "cause or symptom of the reason, see x-reasons", true, {kCause, kSymptom});
  };
  const std::string reason =
      "TYPE/REASON of the event that explained it, EMERGENCY/BIT for an emergency, TYPE/REASON or UNKNOWN of the best "
      "hint when none did; STANDSTILL and MARK for those kinds";
  return Object(
      "result", "The stop book",
      {Integer("schema", "Always 1"),
       Rows("weeks", "Each ISO week with something in it, oldest first, the one going on last",
            {Text("week", "As 2026-W48"), UnixTime("start", "Its Monday 00:00 UTC"),
             Integer("stops", "Stops without a command"),
             Integer("unexplained", "Of them those no event explained in time, and marks without a stop"),
             Integer("standstills", "Times it stood still while busy, not counted as stops"),
             Number("blade_h", "h", "Hours the blade turned, as stats.get counts them"),
             Rows("reasons", "Counts by reason, most first",
                  {Text("reason", reason), cls(), Integer("count", "How often")})}),
       Rows("last", "The last stops, standstills and marks, newest first",
            {UnixTime("t", "When"), Text("activity", "What the mower did then", true, kStopActivities),
             Text("kind",
                  "stop; standstill: stood still while busy, only observed; mark: incidents.mark without a stop "
                  "before",
                  true, {"stop", "standstill", "mark"}),
             Text("reason", reason), cls(), Bool("explained", "An event of class cause explained it in time"),
             Text("incident", "The incident about it, empty for none")})});
}

// The version of a planner or an app; the OS has none besides its revision.
Field Version() {
  return Nullable(Text("version", "Its version, null for os"));
}

Field Revision(std::string name, std::string text) {
  return Nullable(Object(std::move(name), std::move(text),
                         {Text("revision", "The revision, a commit of the component"),
                          Time("date", "When it was built, null when the bundle does not say"), Version()}));
}

// The components the updater keeps. The planner comes with the OS; only a host from before api 141 keeps one of its
// own.
const std::vector<std::string> kComponents = {"os", "planner", "app", "host"};

Field Component(std::string name = "component") {
  return Text(std::move(name), "The component", true, kComponents);
}

// component of update.start and update.rollback: a component, or the kernel or base system of a Tron beside them.
Field UpdateTarget() {
  std::vector<std::string> names = kComponents;
  names.push_back("kernel");
  names.push_back("base");
  return Text("component",
              "The component, or kernel or base: the kernel or the base system of a Tron (kernel and base of "
              "update.status)",
              true, std::move(names));
}

// confirm of update.start and update.rollback.
Field RestartConfirm() {
  return Bool("confirm",
              "kernel and base only (nothing for the components): true from the dialog of the app that tells the "
              "restart of the mower; without it refused with KERNEL_CONFIRM_NEEDED or BASE_CONFIRM_NEEDED",
              false);
}

// The charge and what the update of a kernel or a base system asks for, beside the reason BATTERY_LOW at the gate and
// in last.
Field GateCharge() {
  return Integer("battery_percentage", "Only with reason BATTERY_LOW: the charge of the battery, %", false);
}

Field GateLimit() {
  return Integer("limit",
                 "Only with reason BATTERY_LOW: the charge the update of a kernel or a base system asks for, %", false);
}

// The automatic update: on or off and its window.
std::vector<Field> Auto(bool required) {
  return {Bool("enabled", "On or off", required), Text("from", "Start of the window, HH:MM local time", required),
          Text("to", "End of the window, HH:MM local time", required)};
}

// reset_jobs of update.start and update.rollback, for the planner of a host from before api 141.
Field ResetJobs() {
  return Bool("reset_jobs",
              "Only for the planner of a host that still lists it (else INVALID): switch without waiting for an "
              "unfinished mowing job (JOB_OPEN), which then starts its area anew",
              false);
}

// The params of update.*: app_version in every call, for min_app of a bundle.
Field UpdateParams(std::vector<Field> fields, bool required = false) {
  fields.push_back(Text("app_version", "Version of the app that calls, e.g. 1.4.0 or 1.5.0-beta.2", false));
  return Object("params", "app_version and the fields of the call", std::move(fields), required);
}

// A revision update.status offers, and why it is not installed by itself.
Field Available() {
  return Nullable(Object(
      "available", "The newest revision found that is newer than what runs, null without one",
      {Text("revision", "The revision"), Time("date", "When it was built"), Version(),
       Nullable(Text("min_app", "The oldest app it works with")),
       Nullable(Integer("api", "os: the api it speaks, null for a bundle that does not say; absent for the others",
                        false)),
       Nullable(Integer("api_break",
                        "os: the break of its api, null for a bundle from before it; absent for the others", false)),
       Nullable(Object("blocked",
                       "Not installed by itself: why, the result of the attempt that ended so and when; update.start "
                       "of this revision tries it anyway",
                       {Text("reason", "A reason of UPDATE in x-reasons, never BLOCKED"),
                        Text("result", "How the attempt ended", false, {"rolled_back", "failed"}),
                        Time("t", "When, null for a reason reckoned from the installed OS (kept nowhere)")})),
       Text("from", "Where it was found: the inbox on the mower or the net (the release index)", false,
            {"inbox", "net"}),
       Bool("news", "Whether update.news has something to tell of it", false)}));
}

// The release index on the net the updater asks every 6 h and on update.check.
Field UpdateOrigin() {
  return Object(
      "origin", "The release index on the net and the last time it was asked",
      {Text("channel", "stable, or preview for previews as well", true, {"stable", "preview"}),
       Nullable(Text("url", "The address of the index, null without one")),
       Bool("downloading", "Whether the index or a bundle is being downloaded"),
       Nullable(Object(
           "download",
           "The bundle being downloaded, told at most once a second; null without one. One that broke off goes on "
           "where it was after 1, 5 and 15 min (after 1 min as long as more of it comes), then with the next asking; "
           "between them download is null and result says why",
           {Component(), Text("revision", "Its revision"), Version(),
            Integer("bytes", "The bytes of it that are there"), Integer("size", "Its bytes"),
            Integer("percent", "How far, 0 to 100"),
            Bool("resumed", "Whether it went on with an earlier part")},
           false)),
       Text("result",
            "How the last asking ended; absent before the first. wifi_wait: the index came, a bundle waits for WLAN "
            "(updates_cellular of host.cellular_set) and is asked for again once the data leave the modem",
            false, {"ok", "unreachable", "bad_index", "too_large", "no_space", "bad_bundle", "failed", "wifi_wait"}),
       Nullable(Text("message", "English text for the log, null when ok", false)),
       Integer("checked_at", "When it was last asked, unix s; absent before the first", false),
       Integer("index_serial", "The serial of the last index taken", false),
       Nullable(Integer("index_date", "When that index was published, unix s", false))},
      false);
}

// times of kernel and base in update.status; what: the one the mower restarts into.
Field RestartTimes(const std::string& what) {
  return Object("times", "Fixed values of the platform for the dialog and the wait of the app, in s",
                {Integer("expected_s", "How long the restart into a " + what + " takes until the mower answers again"),
                 Integer("guide_after_s",
                         "From when the app says that it takes longer and the mower goes back by itself"),
                 Integer("battery_after_s",
                         "From when the app asks to take the battery off and put it on again, not before"),
                 Integer("check_s", "How long after its start a new " + what + " has to be healthy")});
}

// kernel of update.status: the kernel of a Tron, beside the components and never one of them.
Field UpdateKernel() {
  const std::vector<std::string> slots = {"boot", "recovery"};
  return Nullable(Object(
      "kernel",
      "The kernel of a Tron that takes kernels over the app, also with the kernel of the vendor in boot: its rootfs "
      "trusts a signer for kernels and brings their writer; null on every other mower. A row like one of components, "
      "revision being the release of a kernel as uname -r tells it. boot keeps the fixed kernel, of the vendor or the "
      "installer; a kernel of the app goes to recovery and is selected with one start, three once the host found it "
      "healthy, and the mower goes back to the fixed kernel by itself when it does not start or is not healthy in "
      "time. From the switch to the result MowBite OS stays held over every restart and phase stays checking",
      {Text("id", "Always kernel", true, {"kernel"}), Text("name", "Its name to show"),
       Revision("running", "The kernel that runs"), Available(),
       Revision("previous", "Where update.rollback goes: the fixed kernel; null while it runs"),
       Open(Object("previous_features_off",
                   "What the mower lacks after update.rollback, as features_off of mowbite/host/status tells it of the "
                   "running kernel, for the dialog before it; {} while the fixed kernel runs and when it lacks nothing",
                   {}, false)),
       Time("installed_at", "When the kernel of the app was confirmed, null on the fixed kernel"),
       Integer("crashes_since_install", "Crashes of the kernel since then"),
       Bool("auto", "Always false: update.set_auto never reaches the kernel, it is never installed by itself"),
       Text("kind", "mowbite: a MowBite kernel runs, else vendor", false, {"mowbite", "vendor"}),
       Text("slot", "Where the kernel that runs came from: boot (the fixed kernel) or recovery (one of the app)", true,
            slots),
       Bool("vendor_exit",
            "Whether recovery still carries the kernel of the vendor, the way back to its system; gone with the "
            "first kernel of the app, which the dialog of the app says"),
       Nullable(Object("fallback",
                       "The last time a selected kernel did not stay and the fixed one took over, also outside an "
                       "update; null without one and after the next kernel update that is confirmed. The same went "
                       "out as KERNEL_FELL_BACK",
                       {Text("reason", "Why: a reason of KERNEL_FALLBACK in x-reasons"),
                        Text("release", "The kernel that fell back, written like revision"),
                        Integer("t", "When the host found it, unix s")})),
       RestartTimes("kernel"),
       Nullable(Object("restart",
                       "Set and published just before each restart of a kernel update or rollback, null in the first "
                       "status after it and else. The broker is gone with the restart, so the app keeps it and counts "
                       "from when it came",
                       {Integer("at", "When the mower restarts, unix s by its clock"),
                        Text("slot", "What starts then: recovery (the new kernel) or boot (the fixed one)", true,
                             slots)}))},
      false));
}

// base of update.status: the system under MowBite OS of a Tron, beside the components and never one of them.
Field UpdateBase() {
  return Nullable(Object(
      "base",
      "The base system of a Tron that takes base systems over the app: the system under MowBite OS with its packages "
      "and services; null on every other mower. A row like one of components, revision being the id of its package, "
      "installer for the one the installer wrote. A new one goes beside the one that runs and is selected with one "
      "start; the mower goes back by itself when it does not start or is not healthy in time. Settings, map, WLAN "
      "and login are the same in both. From the switch to the result MowBite OS stays held over every restart and "
      "phase stays checking",
      {Text("id", "Always base", true, {"base"}), Text("name", "Its name to show"),
       Revision("running", "The base system that runs"), Available(),
       Revision("previous",
                "Where update.rollback goes: the one before while the new one is on trial, then the one of the "
                "installer; null while that runs"),
       Time("installed_at", "When the one that runs was confirmed, null on the one of the installer"),
       Bool("auto", "Always false: update.set_auto never reaches it, it is never installed by itself"),
       Nullable(Object("fallback",
                       "The last time a base system did not stay and the one before took over, also outside an "
                       "update; null without one and after the next update of it that is confirmed. The same went out "
                       "as BASE_FELL_BACK",
                       {Text("reason", "Why: a reason of BASE_FELL_BACK in x-reasons"),
                        Text("revision", "The base system that fell back"),
                        Integer("t", "When the host found it, unix s")})),
       RestartTimes("base system"),
       Nullable(Object("restart",
                       "Set and published just before each restart of its update or rollback, null in the first status "
                       "after it and else. The broker is gone with the restart, so the app keeps it and counts from "
                       "when it came",
                       {Integer("at", "When the mower restarts, unix s by its clock"),
                        Text("system", "What starts then: new, or before (the one it goes back to)", true,
                             {"new", "before"})}))},
      false));
}

// update.status, the same as retained on mowbite/update/status.
Field UpdateStatus() {
  return Object(
      "result", "What the updater does, what runs and what is available, the last result",
      {Text("phase", "What it does now", true,
            {"idle", "verifying", "unpacking", "waiting_gate", "switching", "checking"}),
       Nullable(Text("component", "The component of the update that runs, kernel or base, null in idle")),
       Nullable(Text("revision", "The revision it installs or goes back to, null in idle")),
       Nullable(Text("reason", "Why the gate waits in waiting_gate: a reason of UPDATE in x-reasons")),
       GateCharge(), GateLimit(),
       Time("at", "With reason SCHEDULED_START: when the plan starts; else null"),
       Nullable(Integer("percent", "In verifying (the copy of the bundle) and unpacking: how far, 0 to 100. In "
                        "checking of the host and the OS: how much of the time it has to stay healthy is "
                        "over, 0 to 99; null before its first healthy answer and once it goes back. It may stay at 99 "
                        "and does not tell the result, that comes in last. Else null")),
       Nullable(Integer("bytes", "In verifying and unpacking: the bytes copied or unpacked so far; else null")),
       Rows("components",
            "Each component the updater keeps: os, app and host. The planner comes with the OS; only a host from before "
            "api 141 lists it as well",
            {Component("id"), Text("name", "Its name to show"),
             Revision("running", "What runs, null without an installation"), Available(),
             Revision("previous", "What ran before it, where update.rollback goes; null without one. After a way back "
                      "it is the newer one: date tells the direction"),
             Revision("before_previous",
                      "What was previous before that, where update.rollback goes with its revision: a third "
                      "installation, kept while the disk has room and first to go for an update; it may be newer than "
                      "running as well. null without one, always null for the host"),
             Time("installed_at", "When what runs was installed"),
             Integer("crashes_since_install", "Ends of the container since then"),
             Bool("auto", "Whether updates install by themselves at night"),
             Text("source", "app: own while its own installation is used, else bundled (the one the OS brings along)",
                  false, {"own", "bundled"}),
             Nullable(Object("own_skipped",
                             "app: its own installation the OS does not use, null without one",
                             {Text("revision", "The revision"),
                              Text("reason", "Why: a reason of UPDATE in x-reasons")}, false))}),
       UpdateKernel(),
       Bool("kernel_trial_hold",
            "Whether the host holds MowBite OS for a kernel of a Tron that is not confirmed: over the restarts of its "
            "update to the result, also for one selected by hand or whose update has ended, and as long as the kernel "
            "of the installer runs in its trial start. "
            "phase may be idle and kernel null meanwhile. Always false on every other mower",
            false),
       UpdateBase(),
       Bool("base_trial_hold",
            "The same as kernel_trial_hold for a base system that is not confirmed", false),
       Nullable(Object(
           "chain", "The last update.start_all, also after its end and over the restarts; null before the first",
           {Bool("running", "Whether it goes on; between two parts phase is idle"),
            Integer("t", "When it was started, unix s"),
            Nullable(Text("reason", "Why it ended before its last part: a reason of UPDATE in x-reasons, else null")),
            Rows("parts", "What it installs, in order; more may come as it goes on",
                 {Text("id", "The component, kernel or base"), Nullable(Text("revision", "The revision")),
                  Text("state", "How far it is; phase and reason of update.status tell more of a running one", true,
                       {"waiting", "running", "installed", "rolled_back", "refused", "aborted", "failed"}),
                  Nullable(Text("reason", "Why it was not installed: a reason of UPDATE in x-reasons, else null"))})},
           false)),
       Object("auto", "The automatic update", Auto(true)), UpdateOrigin(),
       Nullable(Object(
           "last", "The result of the last update or rollback, null before the first",
           {Text("result", "How it ended", true, {"installed", "rolled_back", "refused", "aborted", "failed"}),
            Nullable(Text("reason", "Why: a reason of UPDATE in x-reasons, null when installed")),
            Text("message", "English text for the log"), Nullable(Text("revision", "The revision")),
            Text("component", "The component, kernel or base"), Text("name", "Its name to show", false),
            GateCharge(), GateLimit(), Integer("t", "When, unix s")}))});
}

// os of mowbite/host/status: how the OS is, from systemd and its files.
std::vector<Field> HostOs() {
  return {Text("state", "How it is", true, {"starting", "running", "stopped", "down", "halted", "updating"}),
          Nullable(Text("reason",
                        "Why: CRASH_LOOP when down, the reason of the halt when halted (HOST_OS in x-reasons); else "
                        "null")),
          Integer("since", "Since when, unix s"), Integer("restarts", "Crashes since its last stable run of 10 min"),
          Time("last_crash", "The last end of its container"), Nullable(Text("revision", "The revision that runs")),
          Nullable(Object("stalled", "The node the watch ended it for at its last end, null without one",
                          {Text("node", "The node"), Number("seconds", "s", "How long it gave no sign"),
                           Number("limit", "s", "Its limit")}))};
}

// The quiet time of the lights or the sounds with the fields only they have; in an answer every field is there, in
// params only mode is needed.
Field Quiet(std::vector<Field> own, bool answer) {
  std::vector<Field> fields = {
      Text("mode", "never; time: from to to; dark: from sunset to sunrise at the datum of the map", true,
           {"never", "time", "dark"}),
      Text("from", "HH:MM in the time zone of the schedule; needed with mode time, else 22:00 without", answer),
      Text("to", "HH:MM, not the same as from (-32602 same); before from: over midnight; else 07:00 without", answer),
      Text("scope", "standing: only while the mower stands (IDLE without a sub state, or PAUSED); always. standing "
                    "without",
           answer, {"standing", "always"})};
  for (Field& field : own) {
    field.required = answer;
    fields.push_back(std::move(field));
  }
  return Object("quiet", "The quiet time", std::move(fields));
}

// The settings of the alarm; in an answer every field is there, in params only what changes.
std::vector<Field> AlarmSettingsFields(bool answer) {
  std::vector<Field> fields = {
      Bool("enabled", "Whether there is an alarm at all; false ends one that stands. true without"),
      Bool("dock", "On the docking station. true without"),
      Bool("dock_lift",
           "Lifted or moved on the station raises moved; false: nothing before taken, once it is carried off. true "
           "without"),
      Bool("garden", "Where it stands in the garden. true without"),
      Whole("garden_minutes", "min", 0, 60,
            "How long it stands in the garden until it is watched; where its own drive ended at once. 5 without"),
      Ranged("distance", "m", 1, 30, "How far outside of the drivable areas it is taken. 2 without"),
      Whole("pause_minutes", "min", 10, 720, "How long alarm.pause takes without seconds. 60 without"),
      Bool("siren", "Whether the speaker of the mower sounds the siren (situation SIREN of sound.list) at taken, at "
                    "the highest volume, whatever the volume and the quiet time of the sounds. false without"),
      Whole("siren_seconds", "s", 10, 600, "How long the siren sounds unless the alarm ends before. 60 without"),
      Text("siren_from", "moved: from moved on the station on, with dock_lift, and anew from taken; taken without",
           true, {"moved", "taken"}),
      Bool("light", "Whether the lights of the mower flash at taken, over the signal of an emergency and whatever "
                    "the quiet time of the lights. true without"),
      Text("light_from", "As siren_from", true, {"moved", "taken"}),
      Whole("light_seconds", "s", 10, 3600, "How long the lights flash unless the alarm ends before. 600 without"),
      Bool("photos", "Whether the cameras take photos until the alarm ends (alarm.photos.list); they stay on the mower "
                     "and show whoever is there. false without"),
      Text("photos_from", "As siren_from; moved without", true, {"moved", "taken"}),
      Whole("photos_seconds", "s", 3, 60,
            "Between two photos of a camera in the first 10 min, then at least 60 s. 5 without"),
      Bool("mobile", "Whether the modem comes on at once with the alarm, whatever the WLAN does, and stays until it "
                     "ends; with mode off of host.cellular_set it stays off. true without"),
      Whole("report_minutes", "min", 1, 60,
            "Between two reports of an alarm in its first hour, then at least 30 min. They go to the phones with a key "
            "(notify.push_add) and to the chat of notify.telegram_begin. 5 without"),
      Bool("report_position", "Whether the reports tell where the mower is while it is taken. true without"),
      Bool("report_photos", "Whether the reports carry a picture of all cameras while they take photos; it shows "
                            "whoever is there. Sealed for the phones, readable for Telegram. false without"),
      Object("hours", "When it watches; without a safe clock or, with dark, a datum always",
             {Text("mode", "always; time: from from to to; dark: from sunset to sunrise at the datum of the map", true,
                   {"always", "time", "dark"}),
              Text("from", "HH:MM in the time zone of the schedule; needed with mode time, else 22:00 without", answer),
              Text("to", "HH:MM, not the same as from; before from: over midnight; else 07:00 without", answer)})};
  for (Field& field : fields) field.required = answer;
  return fields;
}

Field LightQuiet(bool answer) {
  return Quiet({Text("effect", "off: the states dark; dim: at brightness % of their effect. dim without", true,
                     {"off", "dim"}),
                Whole("brightness", "%", 1, 100, "Of the effect of the state, with dim; 30 without")},
               answer);
}

Field SoundQuiet(bool answer) {
  return Quiet({Text("effect", "mute: no announcement; quieter: at volume % of the volume. quieter without", true,
                     {"mute", "quieter"}),
                Whole("volume", "%", 1, 100, "Of the volume, with quieter; 30 without"),
                Text("warnings",
                     "keep: the alarm of an emergency and the announcement of a start of the schedule at the volume; "
                     "quiet: these too as effect says. keep without",
                     true, {"keep", "quiet"})},
               answer);
}

// AlarmSettingsFields with what alarm.settings.get and .set answer of the code beside them.
std::vector<Field> AlarmSettingsAnswer() {
  std::vector<Field> fields = AlarmSettingsFields(true);
  fields.push_back(Bool("code_set", "Whether there is a code (alarm.code.set); the code itself is never told"));
  fields.push_back(
      List("code_buttons", "The buttons of this mower for a code, [] without such buttons", Type::kString));
  return fields;
}

// fields with what light.get_profile and sound.list tell of the quiet time beside it.
std::vector<Field> WithQuietStatus(std::vector<Field> fields) {
  for (Field& field : std::vector<Field>{Bool("quiet_now", "The quiet time holds now (whether the mower stands aside)"),
          Text("quiet_off_reason", "Only when the quiet time cannot hold now: no datum for the sun, or a clock "
                                   "that is not safe (time/clock)",
               false, {"no_datum", "clock_unsafe"}),
          Time("quiet_next", "The next start or end of the quiet time; null for mode never, with quiet_off_reason "
                             "or without one ahead")}) {
    fields.push_back(std::move(field));
  }
  return fields;
}

// The answer of light.set_profile and light.reset.
Field LightProfile() {
  return Object("result", "The profile now", {Object("profile", "An effect by state of light.get_profile")});
}

}  // namespace

const std::vector<Field>& RobotState() {
  static const std::vector<Field> fields = {
      Number("battery_percentage", "", "Charge of the battery from 0 to 1"),
      Number("gps_percentage", "", "Quality of the position from 0 to 1, 0 without a recent pose or heading"),
      Number("current_action_progress", "", "Always 0, kept for the app of OpenMower"),
      Text("current_state",
           "State of the logic: IDLE, MOWING, DOCKING, UNDOCKING, AREA_RECORDING, MANUAL_MOWING and the like"),
      Text("current_sub_state",
           "What the state does right now, empty for nothing in particular. PLANNING in MOWING: the job waits for the "
           "plan of its area, the mower stands; never for a preview of mowing.plan"),
      Integer("current_area", "While mowing the index of the area among the mowing areas of the map, otherwise -1"),
      Integer("current_path", "While mowing the index of the path in the plan of the area, otherwise -1"),
      Integer("current_path_index", "While mowing the index of the pose in the path, otherwise -1"),
      Rows("left_out",
           "While mowing the pieces of paths of the area left out (PIECE_LEFT_OUT), in the order of the plan; empty "
           "otherwise. A piece mowed again later (PIECE_MOWED) goes, one left unmowed stays until the area ends",
           {Integer("path", "The path in the plan of the area"), Integer("first", "Its first pose in the path"),
            Integer("last", "Its last pose in the path"),
            Bool("retry", "Mowed once the plan of the area is done; false: stays unmowed in this job")}),
      Nullable(Object("retry",
                      "Once the plan of the area is done, while current_path and current_path_index stay at its end: "
                      "the piece of left_out mowed again now; null otherwise",
                      {Integer("path", "The path in the plan of the area"),
                       Integer("first", "Its first pose in the path"), Integer("last", "Its last pose in the path"),
                       Integer("index", "The pose of the path the mower got to along it")})),
      Integer("task_index", "While mowing the place of the area in the list of the job from 0, otherwise -1"),
      Integer("task_count", "While mowing the number of areas in the list of the job, otherwise -1"),
      Text("pause_reason",
           "In PAUSED the reason of STATE that holds the mower: an emergency, a fault, the user (MANUAL), an obstacle "
           "(OBSTACLE), then the position; otherwise empty"),
      Text("pause_kind", "With pause_reason OBSTACLE the kind that held it (PERSON, ANIMAL, OBJECT, UNKNOWN), "
                         "otherwise empty"),
      Nullable(Object("waiting",
                      "While the mower waits on the station, or on the way there, to go on with the open job by "
                      "itself, or stands on the lawn and goes home by itself if nobody comes (unattended); null "
                      "otherwise. A command that starts or ends mowing ends the first (CONTINUE_CANCELED), any "
                      "command or key begins the time of the second anew",
                      {Text("for", "What it waits for now", true, {"charge", "rain", "heat", "unattended"}),
                       UnixTime("since", "Since when it waits; unattended: since the last time someone was at it"),
                       Time("from", "The earliest start as far as it is known, null while that is open"),
                       UnixTime("until", "No start after it")})),
      Nullable(Object("announced",
                      "While the mower stands and announces with light and sound that it drives in seconds_left, from "
                      "SCHEDULE_START, CONTINUE_START, HOME_START or REMOTE_START on; null otherwise. Any command, key "
                      "or stop ends it",
                      {Text("by", "Why: a plan, the open job goes on, home from a stand on the lawn or a command from "
                                  "away",
                            true, {"schedule", "continue", "home", "remote"}),
                       Text("command", "What it does then", true, AnnouncedCommands()),
                       Integer("seconds_left", "Seconds until it drives")})),
      Switch("starting",
             "1 while the mower is IDLE with a start on its way: announced, waiting until the mower is awake "
             "(waking_for), or checking its position on the station. Missing before api 159"),
      Switch("emergency", "1 while an emergency stops motion and blade"),
      Integer("emergency_reason", "The bits of the emergency (x-emergency-bits), 0 without one"),
      Switch("emergency_home_only",
             "1 once STOP was pressed or the mower was lifted in this emergency: emergency.reset over rpc/remote is "
             "refused then"),
      Switch("is_charging", "1 while the mower charges on the docking station"),
      Switch("rain_detected", "1 while the rain sensor reports rain"),
      Switch("hardware", "1 while the driver of the platform reports, 0 without a platform or while it is silent"),
      Switch("blade_running",
             "1 while the blade may turn: commanded on, its motor reports any speed, or no telemetry tells otherwise"),
      Text("rear_watch",
           "Whether the mower looks where it goes backwards by itself, as out of a strip. watching: it waits until its "
           "sensor behind sees, sounds BACKWARDS_START and stops for what it sees. off: it has one, but obstacle_mode "
           "is below 2. none, or missing before api 132: it has none or it is not set up. With off and none it goes "
           "blind: slowly and with the blade off, but it notices nothing until it bumps into it. Follows a change at "
           "once",
           true, {"watching", "off", "none"}),
      Text("standby",
           "Whether the cameras and clocks of the mower rest, because it only stands (setting standby). resting: they "
           "do. waking: something woke it, a drive begins once it is awake. awake, or missing before api 159",
           true, {"awake", "resting", "waking"}),
      Nullable(Text("waking_for",
                    "The command that was answered with waking and runs once the mower is awake, null without one or "
                    "before api 159. Any command, key, stop, emergency or hold drops it for good; where it cannot run "
                    "in the end, its refusal comes as an event (MOWING_REFUSED, DRIVE_REFUSED), as with STANDBY",
                    true, AnnouncedCommands())),
      Text("mark",
           "Another one with every message, opaque: the commands with mark in their params give the last one back. "
           "Missing before api 160"),
      {"pose",
       Type::kObject,
       "",
       true,
       "The pose of the mower in the map",
       {},
       false,
       {Number("x", "m", "East of the datum of the map"), Number("y", "m", "North of the datum of the map"),
        Number("heading", "rad", "Counter-clockwise from east, -pi to pi"),
        Number("pos_accuracy", "m", "Expected error of the position"),
        Number("heading_accuracy", "rad", "Expected error of the heading"),
        Switch("heading_valid", "1 once the heading is known")},
       ""},
  };
  return fields;
}

const std::vector<Field>& Envelope() {
  static const std::vector<Field> fields = {
      Text("id", "Random id of the event, 32 letters and digits"),
      Number("t", "unix s", "When it happened"),
      Text("type", "What happened; a type this version does not know carries only the envelope for sure"),
  };
  return fields;
}

const std::vector<Field>& LogicFields() {
  static const std::vector<Field> fields = {
      Number("x", "m", "Where the mower was, east of the datum of the map"),
      Number("y", "m", "Where the mower was, north of the datum of the map"),
      Text("job_id", "The job of mowing it belongs to", false),
      Text("session_id", "The session of the logic since its start", false),
      Client(),
      Text("source",
           "schedule while a run of the schedule lasts, from its start until the mower is idle again; an event with "
           "a source of its own names that instead",
           false, {"schedule"}),
  };
  return fields;
}

// The bits with their class: these only tell that a part is silent or timed out, the others why the mower stopped.
std::vector<EmergencyBit> ClassifiedBits(std::vector<EmergencyBit> bits) {
  static const std::set<std::string> symptoms = {"LATCH",           "TIMEOUT_INPUTS",    "TIMEOUT_HIGH_LEVEL",
                                                 "HIGH_LEVEL",      "SERVICE_NOT_READY", "MOWER_RPM_TIMEOUT",
                                                 "IMU_TIMEOUT",     "DRIVER_STALL",      "UNEXPECTED_RESTART",
                                                 "BOARD_NOT_HEARD"};
  for (auto& bit : bits) bit.cls = symptoms.count(bit.name) != 0 ? kSymptom : kCause;
  return bits;
}

const std::vector<EmergencyBit>& EmergencyBits() {
  static const std::vector<EmergencyBit> bits = ClassifiedBits({
      {0, "LATCH", "The emergency holds until it is reset"},
      {1, "TIMEOUT_INPUTS", "The inputs of the board did not report in time"},
      {2, "STOP", "A stop button was pressed"},
      {3, "LIFT", "The mower was lifted"},
      {4, "LIFT_MULTIPLE", "More than one lift sensor triggered"},
      {5, "COLLISION", "A bumper hit something"},
      {6, "TIMEOUT_HIGH_LEVEL", "The board heard nothing from the OS in time"},
      {7, "HIGH_LEVEL", "The OS asked for the emergency"},
      {8, "SERVICE_NOT_READY", "A service of the board was not ready"},
      {9, "COLLISION_MULTIPLE", "More than one bumper triggered"},
      {10, "MOWER_RPM_TIMEOUT", "The blade motor did not report its speed in time"},
      {11, "MOWER_RPM_LIMIT", "The blade motor turned outside its limits"},
      {12, "FIRMWARE_INCOMPATIBLE", "The firmware of the board does not fit the driver"},
      {13, "TILT", "The body tilted beyond its limit"},
      {14, "FENCE", "An autonomous drive took the mower outside of the allowed areas"},
      {15, "STUCK", "The wheels do not move the mower as GNSS shows it"},
      {16, "IMU_TIMEOUT", "No IMU sample for the board, whose tilt detection depends on it"},
      {17, "MOWER_NOT_STOPPED", "The blade still turns after it was switched off"},
      {18, "WHEEL_RUNAWAY", "A wheel turned against the drive command"},
      {19, "FOREIGN_HOST", "Another host talks to the board"},
      {20, "DRIVER_STALL", "The input and output of the driver stalled"},
      {21, "UNEXPECTED_RESTART",
       "The OS started after a kernel crash or after an end without its own stop while the mower worked; it holds "
       "until emergency.reset, also after power off and on",
       {{"de",
         {"Unerwarteter Neustart",
          "MowBite OS wurde während der Arbeit nicht geordnet beendet oder der Kernel ist abgestürzt. Der Mäher wartet "
          "auf die Freigabe, auch nach dem Aus- und Einschalten.",
          "Sieh dir den Mäher und die Umgebung an, dann setze den Notaus zurück. Das Ereignis UNEXPECTED_RESTART nennt "
          "die Ursache."}},
        {"en",
         {"Unexpected restart",
          "MowBite OS did not end in order while the mower worked, or the kernel crashed. The mower waits for a "
          "release, also after power off and on.",
          "Look at the mower and around it, then reset the emergency. The event UNEXPECTED_RESTART tells the "
          "cause."}}}},
      {22, "INPUTS_LEARNING",
       "The driver was started to learn its inputs (step inputs_assign of the setup): it watches its candidate lines, "
       "none of them stops anything, so it holds the mower until it starts without; no release ends it",
       {{"de",
         {"Eingänge werden zugeordnet",
          "Der Mäher beobachtet gerade seine Eingänge, um sie zuzuordnen. Solange stoppt kein Sensor, deshalb fährt "
          "und mäht er nicht.",
          "Schließe die Zuordnung in der Einrichtung ab oder brich sie ab. Danach startet MowBite OS neu."}},
        {"en",
         {"Inputs are being assigned",
          "The mower is watching its inputs to assign them. No sensor stops anything meanwhile, so it does not "
          "drive or mow.",
          "Finish or stop the assignment in the setup. MowBite OS restarts after it."}}}},
      {23, "BOARD_NOT_HEARD",
       "The driver opened its port and heard no frame of its board since: it sends nothing there until one comes, so "
       "a mower chosen wrong talks to no other board. The first frame ends it without a release",
       {{"de",
         {"Platine antwortet nicht",
          "Am Anschluss des gewählten Mähers meldet sich keine passende Platine. MowBite OS sendet nichts dorthin.",
          "Prüfe, ob der richtige Mäher gewählt ist und die Platine Strom hat. Sonst wähle in der Einrichtung einen "
          "anderen Mäher."}},
        {"en",
         {"Board not answering",
          "No board of the chosen mower reports at its port. MowBite OS sends nothing there.",
          "Check that the right mower is chosen and the board has power. Else choose another mower in the setup."}}}},
      {24, "REMOTE_STOP",
       "A stop over mowbite/stop, which needs no login, latched it while the mower moved, its blade ran or a job went "
       "on; only the OS sets it. Look at the mower and around it first; then it goes with emergency.reset or STOP "
       "held at the mower",
       {{"de",
         {"Notaus über das Netz",
          "Ein Stopp über das Netz hat den Notaus ausgelöst, während der Mäher fuhr, mähte oder arbeitete.",
          "Sieh dir den Mäher und die Umgebung an, bevor es weitergeht. Setze danach den Notaus in der App zurück oder "
          "halte STOP am Mäher."}},
        {"en",
         {"Stopped over the network",
          "A stop over the network latched the emergency while the mower drove, mowed or worked.",
          "Look at the mower and around it before it goes on. Then reset the emergency in the app or hold STOP at "
          "the mower."}}}},
  });
  return bits;
}

const std::vector<Command>& Commands() {
  static const std::vector<Command> commands = {
      {"system.info",
       "Name, version and platform of the OS with the versions of its data and of this interface",
       {},
       {Text("name", "Always mowbite-os"), Text("version", "Version of the OS image"),
        Text("platform", "The platform its driver reports, empty until it did"),
        Nullable(Object("board",
                        "The board the driver speaks to; null or missing where it names none",
                        {Text("type", "The family of the board, as its driver names it: xcore for the boards of "
                                      "OpenMower v2"),
                         Nullable(Text("variant",
                                       "Where one board runs several mowers: as which of them, for xcore the "
                                       "variant of its firmware such as YardForce; null where there is none"))},
                        false)),
        Integer("schema", "Version of the data in data_dir"),
        Integer("api", "Version of this interface, the x-api of the schema system.api gives"),
        Integer("api_break", "Break of this interface, the x-api-break of the schema system.api gives"),
        Integer("mqtt", "MQTT version of the bridge at the broker: 5 sends each answer to the response topic of its "
                        "request, 3 sends all to rpc/response"),
        Text("map_frame", "The frame of map/json and of every place: utm is the UTM grid less the datum, y to grid "
                          "north. Missing or tangent before api 121: the plane at the datum, y to true north", false,
             {"utm"}),
        Integer("map_frame_open", "Areas and docking stations with frame_open in map/json, 0 for none", false),
        Bool("standby", "The platform can rest while the mower only stands: /logic/standby has an effect", false),
        Nullable(Object("stop_release",
                        "Releasing the emergency with STOP at the mower: free for free_s, held for hold_s, let go "
                        "before max_hold_s; null or missing where the platform has no such release",
                        {Number("free_s", "s", "STOP not pressed for this long before"),
                         Number("hold_s", "s", "Held at least this long"),
                         Number("max_hold_s", "s", "Let go before this")},
                        false)),
        Nullable(Object("blade_height",
                        "Cutting heights the platform sets for /logic/mow_height_mm; null or missing where it "
                        "sets none, then the setting has no effect",
                        {Integer("min_mm", "Lowest height"), Integer("max_mm", "Highest height"),
                         Integer("default_mm", "Height of the platform for 0")},
                        false)),
        Nullable(Text("update_path",
                      "How the OS is updated: native as a bundle over mowbite-host, compose as an image by hand; "
                      "null where it does not know",
                      false, {"native", "compose"})),
        Text("names",
             "openmower: sensor ids, /ll/board and the line of emergency reasons in the log as the app of OpenMower "
             "knows them, each sensor with its own id as key; own: only the own ids",
             true, {"openmower", "own"}),
        Nullable(Object("data_rollback",
                        "The last way back of the data to an older backup until data.rollback.confirm or the next "
                        "update; null or missing without one",
                        {Integer("from", "Schema of the data before"),
                         Integer("to", "Schema of the backup that came back"),
                         Text("backup", "Folder in data_dir that keeps the data before"),
                         Integer("backup_of", "When the backup that came back was made, unix s"),
                         Integer("t", "When the way back was, unix s"),
                         Bool("confirm", "The map, the dimensions, the calibration or the schedule changed since the "
                                         "update: nothing mows by itself until data.rollback.confirm")},
                        false)),
        Rows("setting_notices",
             "The settings an update took to a new default and the user has not heard of yet, each until "
             "settings.notice.confirm or until the user changes that setting; empty or missing without one. Nothing "
             "waits for them",
             {Text("setting", "The setting, a name of x-settings"),
              Number("value", "", "What the update set it to"),
              Number("before", "", "What was saved before; missing when nothing was", false),
              Text("reason", "A reason of SETTING_CHANGED, with its texts in x-reasons"),
              Time("t", "When it was changed; null without a safe clock then")},
             false),
        Nullable(Object("setup_wifi_gesture",
                        "The gesture at the mower that opens its setup WLAN once its own WLAN is gone: presses short "
                        "presses of button within within_s, only at rest; it stays open open_s. null or missing where "
                        "the mower has none. A client keeps the last one, it needs it when the mower is out of reach",
                        {Nullable(Text("button", "Id of the key: on_ok (On/OK of the Tron); null where the platform "
                                                 "names none")),
                         Integer("presses", "Short presses"), Number("within_s", "s", "All of them within this"),
                         Integer("open_s", "How long the setup WLAN stays open, s")},
                        false))},
       "",
       {}},
      {"system.api",
       "This interface as JSON Schema with its version",
       {},
       {Integer("api", "Version of this interface"),
        Integer("api_break", "Break of this interface"),
        {"json_schema", Type::kObject, "", true, "This schema", {}, false, {}, ""}},
       "",
       {}},
      Logic("emergency.reset",
            "Asks the safety node to release the emergency; answers once the emergency ended, or with the refusal of "
            "the safety node or STILL_ACTIVE with the bits that stay, after at most 5 s. Without a driver it is "
            "refused with DRIVER_MISSING: the lock after an unexpected restart is released, the emergency stays; if it "
            "still stands once the driver is there, it has to be released again. Over rpc/remote refused with "
            "HOME_ONLY while emergency_home_only of robot_state is 1",
            {}, Answer({Bool("released", "Always true: the emergency ended")}),
            "EMERGENCY_RESET_REFUSED", {{"mower_logic/reset_emergency"}}),
      Logic("mowing.start", "Starts or continues the job of mowing from IDLE",
            {Rows("tasks",
                  "The areas of the job in this order; an inactive one is passed over. The list of the open job "
                  "continues it, another list starts a new one: a caller always sends the whole list of its plan, a "
                  "shorter one is another job. Without it every active mowing area. Unknown, twice or empty: -32602 "
                  "with field tasks",
                  {Text("area_id", "Id of a mowing area of the map")}, false),
             Bool("restart", "True starts a new job even with the list of the open one", false),
             {"areas", Type::kArray, "", false,
              "Not taken (open_mower_ros #359): -32602 with data field areas, never all areas instead; see tasks",
              {}, false, {}, ""}},
            Answer({Bool("check", "True when the reference check on the docking station comes first; its refusal "
                                  "comes as MOWING_REFUSED event"),
                    Announced(), Waking()}),
            "MOWING_REFUSED", {{kIdle + "start_mowing"}}),
      Logic("mowing.reset_job", "Drops the unfinished job in IDLE", {},
            Answer({Text("job_id", "Id of the dropped job")}), "COMMAND_REFUSED", {{kIdle + "reset_job"}}),
      Logic("mowing.pause", "Pauses mowing", {}, Answer(), "COMMAND_REFUSED", {{kMow + "pause"}}),
      Logic("mowing.continue", "Continues mowing after a pause that waits for the user", {},
            Answer({Announced(), Waking()}), "MOWING_REFUSED", {{kMow + "continue"}}),
      Logic("mowing.abort",
            "Ends mowing; the mower goes home where it docks by itself. Over rpc/remote out of a pause it ends as well "
            "at once, only the drive home is announced",
            {}, Answer({Announced(), Waking()}), "COMMAND_REFUSED", {{kMow + "abort_mowing"}}),
      Logic("mowing.skip_area", "Skips the area being mowed",
            {Integer("area", "current_area of robot_state the client saw; another one now gives CHANGED", false)},
            Answer({Integer("area", "The area skipped, current_area before")}), "COMMAND_REFUSED",
            {{kMow + "skip_area"}}),
      Logic("mowing.skip_path", "Skips the path being mowed",
            {Integer("path", "current_path of robot_state the client saw; another one now gives CHANGED", false)},
            Answer({Integer("path", "The path skipped, current_path before")}), "COMMAND_REFUSED",
            {{kMow + "skip_path"}}),
      Logic("undocking.start",
            "For host.power_off alone: drives about 20 cm off the charging contacts from IDLE and stays there, without "
            "the blade, after the checks of a drive from the station. There it is held at once in the name of owner, "
            "as by system.hold, whose leave tells how far it is. undocking.abort, STOP and an emergency drop it for "
            "good, also during the check, and any command while it is announced",
            {Text("owner", "Who holds the mower afterwards, 1 to 32 bytes as at system.hold"),
             Integer("hold_s", "How long it is held afterwards, 60 to 1800"),
             Bool("away", "Asked for from away: announced first", false)},
            Answer({Announced(), Waking()}, {"IDLE"}), "DRIVE_REFUSED", {}, "only where the OS docks by itself"),
      Logic("undocking.abort", "Stops leaving the docking station", {}, Answer(), "COMMAND_REFUSED",
            {{"mower_logic:undocking/abort_undocking"}}),
      Logic("docking.abort", "Stops docking", {}, Answer(), "COMMAND_REFUSED",
            {{"mower_logic:docking/abort_docking"}}),
      Logic("docking.start",
            "Drives home from IDLE to the docking station", {},
            Answer({Announced(), Waking()}, {"DOCKING", "IDLE"}), "DRIVE_REFUSED", {},
            "only where the OS docks by itself"),
      Logic("docking.test",
            "Docks by the dock camera alone from where the mower stands in front of the station, without map or "
            "position (the reason TEST at DOCKING). From beside the line, up to 0.11 m by the marker and at least "
            "0.6 m from the station, it first drives away from it, at most 0.3 m past the start of the line, to steer "
            "onto the line, once per try; farther beside it the marker would get out of sight on that way",
            {Integer("runs",
                     "1 to 10 (default 1): above 1 a series, after each DOCKED the mower drives out forwards to the "
                     "start of the line by the marker and docks again; DOCKING_TEST_RUN ends every run, the first "
                     "failure ends the series without a further try",
                     false)},
            Answer({}, {"DOCKING"}), "DRIVE_REFUSED", {}, "only where the platform has a dock marker"),
      Logic("manual_mowing.start",
            "Enters MANUAL_MOWING from IDLE without a sub state, also on the docking station: the mower drives by "
            "teleop as in the recording, the blade only on manual_mowing.blade_on",
            {}, Answer({}, {"MANUAL_MOWING"}), "MANUAL_MOWING_REFUSED", {}, kManualOffered),
      Logic("manual_mowing.stop", "Switches the blade off and leaves MANUAL_MOWING for IDLE", {}, Answer(),
            "MANUAL_MOWING_REFUSED", {}, kManualOffered),
      Logic("manual_mowing.blade_on",
            "Switches the blade on in MANUAL_MOWING for whoever holds the token: it goes off for good without "
            "manual_mowing.alive within lease_s, without teleop other than zero within idle_s, in an emergency, on "
            "the docking station, without telemetry, with the battery or the blade motor beyond the limits that send "
            "mowing home and on every way out; only a new blade_on starts it again",
            {},
            Answer({Text("token", "Kept alive by manual_mowing.alive"),
                    Number("lease_s", "s", "manual_mowing.alive within this, else the blade goes off"),
                    Number("idle_s", "s", "teleop other than zero within this, else the blade goes off"),
                    Number("max_forward", "m/s", "Forwards at most with the blade, as without it"),
                    Number("max_reverse", "m/s", "Backwards at most while the blade may turn")}),
            "MANUAL_MOWING_REFUSED", {}, kManualOffered),
      Logic("manual_mowing.alive", "The sign of life of the one who switched the blade on, every 0.5 s",
            {Text("token", "The token of manual_mowing.blade_on")}, Answer(), "MANUAL_MOWING_REFUSED", {},
            kManualOffered),
      Logic("manual_mowing.blade_off",
            "Switches the blade of MANUAL_MOWING off, in every state and from every client; cancels nothing else",
            {},
            Answer({Bool("blade_wanted", "The blade is still wanted for another reason, mowing for one")}),
            "MANUAL_MOWING_REFUSED", {}, kManualOffered),
      Logic("recording.start", "Enters the recording of areas from IDLE", {}, Answer(), "RECORDING_REFUSED",
            {{kIdle + "start_area_recording"}}),
      Logic("recording.exit", "Leaves the recording; what was not saved is gone", {}, Answer(), "COMMAND_REFUSED",
            {{kRecord + "exit_recording_mode"}}),
      Logic("recording.ring_start", "Starts recording a ring: the outline, after it an obstacle", {}, Answer(),
            "RECORDING_REFUSED", {{kRecord + "start_recording"}}),
      Logic("recording.ring_stop",
            "Closes the ring being recorded; one without points just ends, one whose end ran past its start is cut "
            "at the crossing",
            {}, Answer({TrimmedPoints()}), "RECORDING_REFUSED", {{kRecord + "stop_recording"}}),
      Logic("recording.save",
            "Saves the outline and its obstacles as an area, closing an open ring first; AREA_RECORDED follows",
            {Text("type", "mow for a mowing area, nav for a navigation area", true, {"mow", "nav"})},
            Answer({TrimmedPoints()}), "RECORDING_REFUSED",
            {{kRecord + "finish_mowing_area", {{"type", "mow"}}, "mow"},
             {kRecord + "finish_navigation_area", {{"type", "nav"}}, "nav"}}),
      Logic("recording.discard", "Drops what was recorded and not saved", {}, Answer(), "RECORDING_REFUSED",
            {{kRecord + "finish_discard"}}),
      Logic("recording.dock",
            "Records the docking station with one press on its contacts after at least 0.5 m straight onto them with an "
            "accurate position all the way (else DOCK_WAY_IN), where base_link of the docked mower becomes the position "
            "of the station; DOCK_RECORDED follows. Or with two: a point in front of it first, then on the contacts, "
            "in line with the first (else its way in has to be straight as with one press)",
            {}, Answer(), "RECORDING_REFUSED", {{kRecord + "record_dock"}}),
      Logic("recording.auto_points", "Switches the automatic points of the ring on or off",
            {Bool("enabled", "True: a point every few centimetres by itself; false: only recording.point")}, Answer(),
            "RECORDING_REFUSED",
            {{kRecord + "auto_point_collecting_enable", {{"enabled", true}}, "on"},
             {kRecord + "auto_point_collecting_disable", {{"enabled", false}}, "off"}}),
      Logic("recording.point", "Takes the next position as a point of the ring", {}, Answer(), "RECORDING_REFUSED",
            {{kRecord + "collect_point"}}),
      Logic("recording.undo",
            "Takes points back from the end of the open ring and switches the automatic points off; the mower stays",
            {Ranged("meters", "m", 0.1, 50, "Path to take back, default 1", false)},
            Answer({Integer("points", "Points left in the open ring")}), "RECORDING_REFUSED",
            {{kRecord + "undo_points"}}),
  };
  return commands;
}

const std::vector<Method>& Methods() {
  static const std::vector<Method> methods = {
      {"rpc.ping", "mowbite_bridge",
       "Answers pong. An app that is open calls it every 20 s: the mower then does not go to standby, or wakes",
       NoParams(), Text("result", "Always pong", true, {"pong"}), ""},
      {"rpc.methods", "mowbite_bridge", "The methods offered right now, of the OS and the planner", NoParams(),
       List("result", "Method names", Type::kString), ""},
      {"rpc.app_methods", "mowbite_bridge",
       "The methods offered right now only to the accounts of the app, over rpc/app/<account>/request and only while "
       "the login has a password (LOGIN_OPEN before); none while mowbite-host does not write the rights of these "
       "branches (app_rpc of mowbite/auth/status). Never also in rpc.methods; METHODS_CHANGED tells changes of both",
       NoParams(), List("result", "Method names", Type::kString), ""},
      {"sensors.list", "mowbite_bridge",
       "Every sensor of sensor_infos/json with its last value; ids selects some, unknown ids are left out",
       Object("params", "None for all",
              {List("ids", "Sensor ids or keys of x-sensors", Type::kString, false)}, false),
       Rows("result", "An entry of sensor_infos/json with value and stamp",
            {Text("sensor_id", "Id of x-sensors"), Text("sensor_name", "Name to show"),
             Text("value_type", "STRING or DOUBLE", true, {"STRING", "DOUBLE"}),
             Text("value_description", "What it measures", true,
                  {"VOLTAGE", "CURRENT", "TEMPERATURE", "REVOLUTIONS", "UNKNOWN"}),
             Text("unit", "Unit of the value, empty for none"), Switch("has_min_max", "1 with a range"),
             Number("min_value", "", "Low end of the range, 0 without one"),
             Number("max_value", "", "High end of the range, 0 without one"),
             Switch("has_critical_low", "1 with a lower critical value"),
             Number("lower_critical_value", "", "Below this the value is critical, 0 without one"),
             Switch("has_critical_high", "1 with an upper critical value"),
             Number("upper_critical_value", "", "Above this the value is critical, 0 without one"),
             Text("key", "Own id of the sensor (key of x-sensors), the same as sensor_id without openmower_names"),
             Nullable({"value", Type::kAny, "", true, "The last value, a text for a text sensor; null before one came",
                       {}, false, {}, ""}),
             Nullable(Number("stamp", "unix s", "When the last value came, null before one came"))}),
       ""},
      {"logs.recent", "mowbite_bridge", "The last log lines from WARN on, oldest first, logins hidden",
       Object("params", "All optional",
              {Number("since", "unix s", "Only lines after this time", false),
               Text("level", "Lowest level: WARN, ERROR or FATAL; another, also DEBUG or INFO, counts as WARN", false),
               Integer("limit", "Only the newest lines", false)},
              false),
       Rows("result", "A log line",
            {Number("t", "unix s", "When it was logged"), Text("level", "Its level", true, {"WARN", "ERROR", "FATAL"}),
             Text("node", "The node that logged it"), Text("msg", "The text, cut after 2000 bytes")}),
       ""},
      {"events.history", "mowbite_bridge", "The events of one local day as events/json sent them",
       Object("params", "None for today; [\"YYYYMMDD\"] works as well",
              {Text("date", "The day as YYYYMMDD", false)}, false),
       List("result",
            "Events, oldest first; none for an unknown day; over " + std::to_string(kHistoryMaxAnswerBytes) +
                " bytes the oldest of the day are left out",
            Type::kObject),
       ""},
      {"system.stats", "mowbite_bridge",
       "Memory, disks, load, temperature, uptime and network of the machine the OS runs on, with the keys and units "
       "of system.cgi of the app; a value that cannot be read is left out",
       NoParams(),
       Object("result", "The values that could be read",
              {Count("mem_total", "B", "Memory of the machine"),
               Count("mem_available", "B", "Memory free for new programs"),
               Count("disk_total", "B", "Size of the system disk"),
               Count("disk_free", "B", "Space left on the system disk"),
               Count("data_total", "B", "Size of the disk of data_dir"),
               Count("data_free", "B", "Space left on the disk of data_dir"),
               Number("load", "", "Load average over one minute, also of processes that only wait", false),
               Number("cpu_percent", "%",
                      "How busy all CPU cores together were over 5 s, 0 to 100; left out for the first 5 s", false),
               Count("cpus", "", "Number of CPU cores"),
               Number("cpu_temp", "deg.C", "Temperature of the CPU or SoC", false),
               Count("uptime", "s", "Time since the machine started"),
               Text("wifi_iface", "The first wifi interface", false),
               Count("wifi_signal", "dBm", "Signal of that wifi"),
               Text("net_iface", "The interface of the default route", false),
               Text("net_ip", "Its IPv4 address", false)}),
       ""},
      {"events.history.list", "mowbite_bridge", "The days with events", NoParams(),
       List("result", "Days as YYYYMMDD, newest first", Type::kString), ""},
      {"events.history.delete", "mowbite_bridge", "Deletes the events of one day, without a day of all",
       Object("params", "None for every day", {Text("date", "The day as YYYYMMDD", false)}, false), Deleted(), ""},
      {"live.subscribe", "mowbite_bridge",
       "How the mower stands and moves, many times a second, for a picture of it: for showing only, nothing may decide "
       "by it. Comes on topic, not retained, QoS 0, for expires_s from now; ask again before that, there is nothing to "
       "take back. Everyone on a topic gets the highest rate asked for there. A message is an object with t (unix s of "
       "the sample) and what is known at that moment, a value that is not is left out, never 0: x, y and heading as in "
       "position/json (x and y only while they are good to 0.5 m), speed (m/s, negative backwards), nose_up_deg, "
       "left_up_deg, accel (g, the highest since the message before on this topic, 1 at rest), wheel_left and "
       "wheel_right (m/s each drive wheel turns with, negative backwards; more than the mower drives where it slips). "
       "Without any but the wheels no message comes",
       Object("params", "Optional",
              {Integer("rate", "Messages a second wanted, 1 to 20; 10 without it, from away 5 at most", false)}, false),
       Object("result", "Where they come",
              {Text("topic", "The topic, without a prefix", true, {"live/json", "live/remote/json"}),
               Number("rate", "1/s", "What this subscription gets, at most the one asked for"),
               Integer("expires_s", "s until they end")}),
       ""},
      {"position.history", "mowbite_bridge", "The track of a job of mowing",
       Object("params", "None for the current job", {Text("job_id", "The job", false)}, false),
       Object("result", "The track, or error for an unknown job",
              {Rows("segments", "A stretch with the same job, session and blade",
                    {Object("attributes", "What the stretch belongs to",
                            {Text("job_id", "The job"), Text("session_id", "The session of the logic"),
                             Bool("blades", "Whether the blade ran")}),
                     List("points", "Points [x, y] in m", Type::kArray)},
                    false),
               List("buffer", "Points [x, y] in m not yet in a segment", Type::kArray, false),
               Bool("thinned",
                    "true when only every n-th point is in the answer (first and last of each stretch stay), so it "
                    "stays below " + std::to_string(kHistoryMaxAnswerBytes) + " bytes",
                    false),
               Text("error", "not found for an unknown job", false, {"not found"})}),
       ""},
      {"position.history.list", "mowbite_bridge", "The jobs with a track", NoParams(),
       Rows("result", "A job with a track, newest first",
            {Text("job_id", "The job"), Integer("timestamp", "When its track began, unix s")}),
       ""},
      {"position.history.delete", "mowbite_bridge", "Deletes the track of a job, without a job all but the current one",
       Object("params", "None for all", {Text("job_id", "The job", false)}, false), Deleted(), ""},
      {"mowing.plan", "mowbite_logic", "Asks the planner for the paths of an area without mowing it",
       Object("params", "area_id, or outline with obstacles; the rest overrides the planner's values for this plan",
              {Text("area_id", "A mowing area of the map", false),
               List("outline", "Points {x, y} in m", Type::kObject, false),
               List("obstacles", "Rings of points {x, y} in m", Type::kArray, false),
               Number("angle", "rad", "Direction of the lanes, 0 east, counter-clockwise", false),
               Integer("outline_count", "Loops along the outline", false),
               Integer("outline_overlap_count", "Lanes that overlap the loops", false),
               Number("outline_offset", "m", "Distance of the first loop from the outline", false)}),
       Object("result", "The plan",
              {Text("area_id", "The area, empty for an outline"),
               Number("angle", "rad", "Direction of the lanes the planner used"),
               Rows("paths", "A path of the plan",
                    {Bool("is_outline", "A loop along the outline"),
                     Bool("reverse", "Only where true: driven backwards all along, the blade off (a strip)", false),
                     List("points", "Points [x, y] in m, simplified to 1 cm", Type::kArray),
                     List("pose_index", "Index of each point in its path", Type::kInteger)}),
               Text("fingerprint", "The planner's fingerprint of the plan")}),
       ""},
      {"params.set", "mowbite_logic",
       "Changes settings of x-settings in IDLE, mow_height_mm alone at any time; all or nothing, a value outside its "
       "range is set to the bound",
       Object("params", "The settings by full name",
              {Object("params", "\"/logic/<name>\": number, for names of x-settings; \"/mower_logic/<name>\" names the "
                               "same setting")}),
       Object("result", "The values taken by full name, those outside the range at the bound"), ""},
      {"robot.geometry.get", "mowbite_logic", "The dimensions of the mower, keys of x-geometry", NoParams(),
       GeometryAnswer(), ""},
      {"robot.geometry.set", "mowbite_logic",
       "Changes dimensions in IDLE, all or nothing; GEOMETRY_CHANGED follows. A body that leaves out the drive wheels "
       "(track, wheel_width, wheel_radius) is refused with WHEELS_OUTSIDE, one that leaves out a part of the circle "
       "the blade cuts (mower_width around blade_ahead and blade_offset) with OUTSIDE_BODY and key mower_width, max "
       "the widest cut that lies on the body there. Dimensions saved with such a blade by an older version stay, and "
       "every request that names a key of the blade or the body is refused so until the blade lies on the body. A "
       "body that leaves out a part of robot_shape counts, and GEOMETRY_CHANGED warns with SHAPE_OUTSIDE. Keys of "
       "x-geometry with settable_by_platform can be set where robot.geometry.get says settable. dock_contact_x keeps "
       "its side while the map has a docking station (STATION_RECORDED: delete the station first, then record it anew). "
       "Another mower_width is refused with JOB_OPEN while a job is unfinished (mowing.reset_job is on then), whose "
       "paths are spaced for the blade of now. No change of mower_width opens a step of the setup",
       Object("params", "The change",
              {Integer("version", "version of the last robot.geometry.get"),
               Object("settings", "Values by key of x-geometry", {}, false),
               List("reset", "Keys back to the platform's value", Type::kString, false),
               List("confirm", "Keys the user confirms as they are; a key of settings counts as confirmed as well",
                    Type::kString, false),
               List("calibration_fixed",
                    "The new list of calibration_fixed, keys of x-geometry with calibrated only (else INVALID_VALUE "
                    "with key calibration_fixed); reset may name calibration_fixed for the platform's list",
                    Type::kString, false),
               Text("wheel_set",
                    "One of wheel_sets of robot.geometry.get (else INVALID_VALUE with key wheel_set); reset may name "
                    "wheel_set for none",
                    false, WheelSetIds())}),
       GeometryAnswer(), ""},
      {"system.hold", "mowbite_logic",
       "Holds the mower for an update: granted only in IDLE with nothing on its way and no start of the schedule "
       "within 1800 s, 0 lets go. A hold that stands is renewed also shortly before a start, and a call that is not granted "
       "leaves it as it is. Without seconds nothing changes, the answer tells what stands",
       Object("params", "The hold, optional",
              {Integer("seconds", "0 to 1800", false),
               Text("owner",
                    "Who holds, 1 to 32 bytes: a hold with an owner is changed and let go only by calls with the same "
                    "one, else it ends with its time. It keeps from mistakes, not from a client that names another's",
                    false)}),
       Object("result", "What the gate of the updater looks at",
              {Text("state", "current_state of robot_state"), Text("sub_state", "current_sub_state of robot_state"),
               Bool("is_charging", "On the charging contacts"),
               Integer("hold_until", "End of the hold in unix s, 0 without one"),
               Nullable(Text("owner", "The owner of the hold that stands, null without one")),
               Bool("idle",
                    "Whether a hold can be granted now: also false within 1800 s before next_start, unless one stands"),
               Integer("emergency_reason", "The bits of the emergency, 0 without one"),
               Time("next_start", "The next start of the schedule, null without one"),
               Bool("scheduled_start",
                    "Whether next_start refuses a hold now: within 1800 s or past it, and none stands"),
               Nullable(Object("waiting", "As in robot_state: a hold ends this wait",
                               {Text("for", "What it waits for now", true, {"charge", "rain", "heat"}),
                                UnixTime("since", "Since when it waits"),
                                Time("from", "The earliest start as far as it is known, null while that is open"),
                                UnixTime("until", "No start after it")})),
               Nullable(Object("leave", "The last undocking.start, null without one since the start of the logic",
                               {Text("owner", "Its owner"),
                                Text("step", "left: in front of the station, held", true, {"leaving", "left", "failed"}),
                                Nullable(Text("reason", "Why it failed, else null")),
                                Nullable(Text("message", "The same in words"))}))}),
       ""},
      {"alarm.get", "mowbite_logic",
       "The alarm of a mower moved or carried off while it stood, as the event ALARM tells it", NoParams(),
       Object("result", "The alarm now",
              {Text("state", "none, moved or taken", true, {"none", "moved", "taken"}),
               Time("since", "When it began, null without a safe clock then and with none"),
               Nullable(Text("reason", "Of the last change to moved or taken as at ALARM, null with none",
                             true, {"LIFTED", "LEFT_DOCK", "FAR_FROM_DOCK", "OUTSIDE_AREAS", "RAISED"})),
               Nullable(Number("distance", "m", "How far it was then (LEFT_DOCK, FAR_FROM_DOCK, OUTSIDE_AREAS)")),
               Nullable(Number("limit", "m", "The limit of the reason")),
               Text("watch",
                    "What would raise it now: dock (moved on the station or off it), garden (carried out of the areas "
                    "from where it stands), none (it works, is driven, stands outside or not long enough, or is paused)",
                    true, {"none", "dock", "garden"}),
               Time("paused_until", "The end of alarm.pause, null without one or without a safe clock then"),
               Bool("siren", "Whether the siren is to sound now"),
               Bool("light", "Whether the lights are to flash now"),
               Nullable(Integer("photos", "s between two photos of each camera now, null while none are taken")),
               Bool("mobile", "Whether the modem is to be on now"),
               Nullable(Object("report", "The reports that go out now, null without any",
                               {Integer("seconds", "s between two of them"), Bool("position", "With the position"),
                                Bool("photos", "With a picture of the cameras")})),
               Nullable(Text("code",
                             "The code at the buttons now: entering; right, wrong or locked (too many wrong ones) for "
                             "3 s; null without an entry",
                             true, {"entering", "right", "wrong", "locked"})),
               Integer("code_presses", "Presses of the code so far while entering, else 0"),
               Nullable(Object("position",
                               "Where the GNSS receiver saw the mower last, in WGS84, without RTK too; null without "
                               "an alarm, a datum or a solution",
                               {Number("lat", "deg", "Latitude"), Number("lon", "deg", "Longitude"),
                                Number("accuracy", "m", "Accuracy of the position"),
                                UnixTime("t", "When the receiver had it")}))}),
       ""},
      {"alarm.clear", "mowbite_logic",
       "Ends the alarm (ALARM with state none and the reason CLEARED); without one nothing happens",
       Open(Object("params", "None, or who sends it; other keys are ignored", {Client()}, false)),
       Object("result", "What happened", {Bool("cleared", "There was an alarm and it ended")}), ""},
      {"alarm.pause", "mowbite_logic",
       "For someone who carries the mower off themselves: nothing raises the alarm for so long, then it watches again "
       "by itself. An alarm that stands ends as by alarm.clear",
       Open(Object("params", "Optional, or who sends it; other keys are ignored",
                   {Integer("seconds",
                            "s, at most 43200; pause_minutes of alarm.settings without it; 0 watches again at once",
                            false),
                    Client()},
                   false)),
       Object("result", "What holds now",
              {Integer("seconds", "s it takes"), Time("paused_until", "The end, null with 0 or without a safe clock")}),
       ""},
      {"alarm.raise", "mowbite_logic",
       "The user raises the alarm: taken with the reason RAISED, in every state of the mower and whatever the "
       "settings; it drives and stops nothing. One that is taken already stays as it began. Ends by alarm.clear",
       Open(Object("params", "Optional; other keys are ignored",
                   {Bool("siren", "The siren sounds for siren_seconds. true without", false),
                    Bool("light", "The lights flash for light_seconds. true without", false),
                    Bool("photos", "The cameras take photos. photos of alarm.settings without", false), Client()},
                   false)),
       Object("result", "What happened", {Bool("raised", "false: it was taken already")}), ""},
      {"alarm.code.set", "mowbite_logic",
       "Sets the code that pauses the alarm at the mower, as alarm.pause without seconds: at rest a short press of "
       "power, then the buttons of the code, each pressed shortly and within 10 s of the one before. After 5 wrong "
       "codes none is taken for 5 min, twice as long after each 5 more up to an hour (CODE_LOCKED of "
       "ALARM_SETTINGS). While an alarm stands and there is a code, the buttons start nothing. -32602 with data "
       "{field, reason}: no_buttons where code_buttons is []; -32004 while an update holds the mower",
       Object("params", "The code",
              {List("code", "4 to 10 of code_buttons, power at most three times; [] removes it", Type::kString),
               Client()}),
       Object("result", "What holds now", {Bool("code_set", "Whether there is a code")}), ""},
      {"alarm.settings.get", "mowbite_logic", "What the user chose for the alarm", NoParams(),
       Object("result", "The settings", AlarmSettingsAnswer()), ""},
      {"alarm.settings.set", "mowbite_logic",
       "Changes settings of the alarm, all or nothing, in every state of the mower: -32602 with data {field, reason}, "
       "-32004 while an update holds the mower. Whether a message about the alarm comes to the phone is up to "
       "notify.set",
       Object("params", "What changes; a field left out stays",
              [] {
                std::vector<Field> fields = AlarmSettingsFields(false);
                fields.push_back(Client());
                return fields;
              }()),
       Object("result", "The settings now", AlarmSettingsAnswer()), ""},
      {"docking.history", "mowbite_logic",
       "The last tries of docking, oldest first, kept over a restart (at most 50 and 256 KB): t (unix s, null without "
       "a safe clock), job_id or null, try (from 1), guide (position or marker), result (docked, retry, failed, "
       "aborted), reason (a code, null when docked), gate {across m, heading deg, accuracy m} or null, rtk "
       "{approach, gate} (fixed, not_fixed or null), contact {along m past the recorded station at the first contact, "
       "gate_s, charge_s, current A} or null, nudges, realigns (gate or runup each), redock (after a lost contact), "
       "learned (what was used: along, across m, heading deg, contact_end m, odometry m) or null",
       Open(Object("params", "None, or how many",
                   {Integer("limit", "The newest tries, 1 to 50 (default 50)", false)}, false)),
       Object("result", "The tries", {List("tries", "Each try as above", Type::kObject)}), ""},
      {"docking.learned", "mowbite_logic",
       "What docking by the position learned from dockings confirmed with RTK fixed: where base_link stands on the "
       "recorded station (the median of the last 5, at least 3; it moves the line only within limits), where the "
       "first contact comes and how the odometry differs without a fix",
       NoParams(),
       Object("result", "The learned values",
              {Bool("active", "docking_learning of params.set"),
               Nullable(Object("station", "The offset the line uses, null without one or beyond the limits",
                               {Number("along", "m", "Past the recorded station along its way in"),
                                Number("across", "m", "Left of its line"),
                                Number("heading", "deg", "Turned off the heading on it")})),
               Nullable(Object("station_median", "The median of the samples, also beyond the limits",
                               {Number("along", "m", "As in station"), Number("across", "m", "As in station"),
                                Number("heading", "deg", "As in station")})),
               Nullable(Number("contact_along", "m", "Median of the first contact past the recorded station")),
               Nullable(Number("odometry_offset", "m",
                               "How far the pose without a fix ran ahead of the fixed one at the contact, within "
                               "its limit")),
               Object("samples", "Samples kept, at most 5 each",
                      {Integer("station", "Of the station"), Integer("contact", "Of the first contact"),
                       Integer("odometry", "Of the odometry")}),
               Object("limits", "The fixed limits of the platform",
                      {Number("along", "m", "Of station.along"), Number("across", "m", "Of station.across"),
                       Number("heading", "deg", "Of station.heading"),
                       Number("contact_margin", "m", "The contact stretch ends this far past the learned contact"),
                       Number("odometry", "m", "Of odometry_offset")})}),
       ""},
      {"docking.learned_reset", "mowbite_logic",
       "Forgets what docking learned at the station (also done by recording the station anew or another map); the "
       "history stays",
       NoParams(), Object("result", "Empty"), ""},
      {"data.rollback.confirm", "mowbite_logic",
       "The user checked the map after a way back of the data: the note goes and mowing by itself is free again "
       "(DATA_ROLLBACK confirmed); without a note nothing happens",
       NoParams(), Object("result", "What happened", {Bool("released", "A note was there and went")}), ""},
      {"settings.notice.confirm", "mowbite_logic",
       "The user knows of a change an update made to a setting: its notice in setting_notices of system.info goes for "
       "every client (SETTING_CHANGED confirmed), the setting stays; without that notice nothing happens",
       Object("params", "The notice", {Text("setting", "Its setting"), Text("reason", "Its reason")}),
       Object("result", "What happened", {Bool("removed", "The notice was there and went")}), ""},
      {"calibration.check", "mowbite_logic", "Whether a calibration drive could start here, without a drive",
       NoParams(),
       Object("result", "The check",
              {Bool("ok", "No problem"),
               List("problems", "Each with reason, message and its fields", Type::kObject),
               Nullable(Object("space", "Room for the drive, null without one",
                               {Number("length", "m", "Length of the strip"), Number("width", "m", "Width of the strip"),
                                Number("lane_length", "m", "Length of a lane"),
                                Number("heading", "rad", "Direction of the lanes")}))}),
       "while the calibration program runs"},
      {"calibration.start", "mowbite_logic",
       "Starts the calibration drive; a refusal is -32600 with the data of a refused command (event "
       "CALIBRATION_REFUSED, its reason and fields, state, sub_state, event_id), -32602 for params that do not fit",
       Open(Object("params", "None, or who sends it and mark; other keys are ignored", {Client(), Mark()}, false)),
       Object("result", "The drive began", {Text("state", "Always CALIBRATING", true, {"CALIBRATING"})}),
       "while the calibration program runs"},
      {"calibration.abort", "mowbite_logic", "Stops the calibration drive where the mower is", NoParams(),
       Object("result", "Whether a drive ran", {Bool("ok", "A drive was stopped")}),
       "while the calibration program runs"},
      {"calibration.result", "mowbite_calibration", "The result of the last calibration, null before one",
       NoParams(),
       Nullable(Open(Object("result", "As the calibration wrote it",
                            {Integer("geometry_version",
                                     "version of robot.geometry the drive ran with, 0 when it was not known; missing "
                                     "in results from before api 66",
                                     false),
                             Nullable(CalibrationApplied(false))}))),
       ""},
      {"calibration.apply", "mowbite_logic",
       "Takes values of the last calibration into robot.geometry, all or nothing, as robot.geometry.set would (in IDLE "
       "without a sub state and without a hold: -32600 BUSY or HOLD; a range or rule broken: -32602 with its reason "
       "and key). -32600 NO_RESULT without a result with status done or partial, OUTDATED when robot.geometry changed since the "
       "drive (version not geometry_version of the result, or the one after its last calibration.apply); -32602 "
       "NOT_OK with key for a key without a value that is ok. keys [] takes none on purpose. GEOMETRY_CHANGED follows "
       "a change; a second call for the same result replaces applied",
       Object("params", "What to take",
              {List("keys", "Keys of x-geometry with calibrated, each with a value that is ok in the result",
                    Type::kString),
               Client()}),
       Object("result", "What was taken and the geometry after it", {CalibrationApplied(true), GeometryAs("geometry")}),
       "while the calibration program runs"},
      {"schedule.get", "mowbite_schedule", "The schedule, whether it may start, the clock and the sun", NoParams(),
       ScheduleAnswer(), ""},
      {"schedule.set", "mowbite_schedule",
       "Changes keys of the schedule, all or nothing: -32602 with data {field, reason}, -32001 when version is not the "
       "one of the last schedule.get",
       Object("params", "The change",
              {Partial(Schedule(true)), Integer("version", "version of the last schedule.get", false)}),
       ScheduleAnswer(), ""},
      {"schedule.log", "mowbite_schedule", "The log of the schedule, oldest first; words in x-schedule-log",
       Object("params", "How many", {Integer("limit", "The last so many, at most 100", false)}, false),
       Object("result", "The log",
              {Rows("entries", "Each with t (unix s), what, detail, more and at (HH:MM of the plan or null)",
                    {UnixTime("t", "When"), Text("what", "A word of x-schedule-log"),
                     Nullable(Text("detail", "As x-schedule-log has it")),
                     Nullable(Text("more", "As x-schedule-log has it")),
                     Nullable(Text("at", "HH:MM of the plan, null for none"))})}),
       ""},
      {"schedule.leftovers", "mowbite_schedule",
       "The leftovers after a job: enabled 1 is refused (-32602 unsupported) until the planner prepares them on the OS",
       Object("params", "The change, none to read",
              {Switch("enabled", "1: leftovers after a job"), Number("min_m2", "m2", "Less is not mowed", false)},
              false),
       Object("result", "The leftovers now",
              {Switch("enabled", "1: leftovers after a job"), Number("min_m2", "m2", "Less is not mowed")}),
       ""},
      {"stats.get", "mowbite_stats", "Mowing statistics per hour and the parts to see to",
       Object("params", "None: the hours since the turn of the year, less a day",
              {UnixTime("from", "The hours from then on")}, false),
       StatsAnswer(), ""},
      {"stats.part_done", "mowbite_stats",
       "The part was seen to now: its blade hours start from 0; as stats.get from now",
       Object("params", "The part", {Text("part", "Its key", true, {"blade", "clean"})}), StatsAnswer(), ""},
      {"stats.part_due", "mowbite_stats", "After how many blade hours the part is due again; as stats.get from now",
       Object("params", "The part and its hours",
              {Text("part", "Its key", true, {"blade", "clean"}),
               Whole("hours", "h", 1, kStatsMaxDueHours, "Blade hours")}),
       StatsAnswer(), ""},
      {"stats.stops", "mowbite_stats",
       "The stop book: stops without a command by reason and ISO week (UTC, the last " +
           std::to_string(kStopBookWeeks) + "), and the last " + std::to_string(kStopBookLast) +
           "; a stop no event explains opens an incident",
       Object("params", "None", {Client()}, false), StopBookAnswer(), ""},
      {"stats.stops.delete", "mowbite_stats",
       "Empties the stop book (its weeks and last stops); it counts anew from then on. Blade hours, maintenance and "
       "incidents stay",
       Object("params", "None", {Client()}, false),
       Object("result", "How many were deleted",
              {Integer("deleted", "Entries of the weeks of the book: stops, standstills and marks")}),
       ""},
      {"journal.status", "mowbite_stats", "What the journal of the OS keeps, and its incidents", NoParams(),
       Object("result", "The journal and its incidents",
              {Bool("enabled", "Whether the OS records a journal (journal_enabled; a change counts from the next start)"),
               Text("problem", "Why no incident is kept right now, empty while they are"),
               Count("bytes", "B", "Size of the journal on the disk, incidents left out"),
               Count("max_bytes", "B", "Its limit: the oldest runs go first"),
               Count("max_days", "d", "Runs older than this go"),
               Count("free", "B", "Space left on its disk"),
               Count("reserve", "B", "Below this much free space nothing is written"),
               Count("runs", "", "Runs of processes kept"),
               Count("active", "", "Runs of processes going on now"),
               Object("incidents", "The incidents",
                      {Count("count", "", "Incidents kept"), Count("bytes", "B", "Their size, each file once"),
                       Count("max_bytes", "B", "Their limit: the oldest that are no safety go first"),
                       Count("max_days", "d", "Incidents older than this go"),
                       Count("max_days_safety", "d", "Safety incidents older than this go"),
                       Rows("throttled",
                            "Triggers that opened no incident since the start because their kind came too often",
                            {Text("kind", "The trigger"), Count("count", "", "How often")})})}),
       ""},
      {"incidents.list", "mowbite_stats", "The incidents kept, newest first", NoParams(),
       Rows("result", "An incident",
            {Text("id", "Its id"), UnixTime("created", "When its first trigger came"),
             Text("state", "collecting while its window is open, sealing until its files are complete, done", true,
                  {"collecting", "sealing", "done"}),
             Bool("safety", "Whether a trigger was about safety: kept longest"),
             List("triggers", "The kinds of its triggers in their order, each once", Type::kString),
             Text("reason", "The reason of its first trigger, empty for none"),
             Count("bytes", "B", "Size of its files"),
             Text("replay", "from_start when every run in it can be replayed, window when only its window is kept", true,
                  {"from_start", "window"})}),
       ""},
      {"incidents.get", "mowbite_stats",
       "The manifest of an incident and its timeline of at most " + std::to_string(kIncidentTimelineBytes) + " bytes",
       Object("params", "The incident", {Client(), Text("id", "Its id")}),
       Object("result", "The incident, or error for an unknown id",
              {Object("manifest", "Triggers, window, runs with versions and files, log lines of the window"),
               List("timeline", "Changes of state, events and calls of the cores in the window, oldest first",
                    Type::kObject)}),
       ""},
      {"setup.get", "mowbite_setup", "The state of the setup program: the steps of the platform with their texts",
       NoParams(), SetupAnswer(), kSetupOffered},
      {"setup.start", "mowbite_setup",
       "Begins a step whose start is true, or repeats one that ended; a step of the check confirm ends with it. "
       "SETUP_STEP follows when it ends",
       Object("params", "The step",
              {SetupStep(), SetupVersion(),
               List("confirm", "The points of confirm[] of the step the user confirmed", Type::kString, false),
               Mark()}),
       SetupAnswer(), kSetupOffered},
      {"setup.answer", "mowbite_setup",
       "Gives the inputs of a step: a choice, a number, the answer to a question, the delays of a step inputs_assign "
       "that is ok. What lets wheels or the blade turn again (wheel, yes to go_on) counts only from the client that "
       "sent setup.start (NOT_STARTER)",
       Object("params", "The answer",
              {SetupStep(), SetupVersion(), Object("values", "Values by name of inputs[] of the step"), Mark()}),
       SetupAnswer(), kSetupOffered},
      {"setup.skip", "mowbite_setup",
       "Skips a step that is skippable; it can be done later all the same. A skipped check never opens the lock of "
       "the safety measurement",
       Object("params", "The step and why",
              {SetupStep(), SetupVersion(), Text("reason", "One of skip_reasons[] of the step"),
               Text("note", "Text of the user, needed with other; at most " + std::to_string(kSetupMaxSkipText) +
                                " characters",
                    false)}),
       SetupAnswer(), kSetupOffered},
      {"setup.abort", "mowbite_setup", "Ends the running step with STOPPED; nothing happens without one",
       Object("params", "The step", {Text("step", "The running step; none for whichever runs", false)}, false),
       SetupAnswer(), kSetupOffered},
      {"setup.keep", "mowbite_setup",
       "Keeps a step that moves the wheels or the blade going: at least every " +
           std::to_string(static_cast<int>(kSetupKeepTimeout)) + " s" +
           " while it runs, else it stops with RELEASED. It counts only from the client that sent its setup.start, by "
           "the response topic (rpc/response/<client>) and account of the call; any other gets NOT_STARTER and keeps "
           "nothing going. Clients without a response topic (MQTT 3.1.1) are not told apart. Not needed for other "
           "steps",
       Object("params", "The step", {SetupStep()}),
       Object("result", "Whether the step still runs", {Bool("running", "It runs; false once it ended")}),
       kSetupOffered},
      {"setup.reset", "mowbite_setup",
       "Takes every result back: all steps are open again, the record starts anew. It takes the date, the stand time "
       "and allow_blade out of the parameter file of the program; a lock the program opened (safety.source program) "
       "closes with a reset until a summary passes again, a date from the file kept by hand stays as it is. The "
       "causes of failed safety steps stay. It takes measured_firmware out as well, with every run of the "
       "measurement",
       Object("params", "The version", {SetupVersion()}), SetupAnswer(), kSetupOffered},
      {"setup.firmware.export", "mowbite_setup",
       "The owner measurement of firmware as a file to share: platform, firmware of the boards, device_hash, the "
       "counts and every run kept with the values of each step and round, the operator errors and the link counts",
       NoParams(),
       Open(Object("result", "The measurement",
                   {Text("platform", "The platform"), Integer("api", "The api of the OS that measured"),
                    Integer("catalog", "Counter of the step list"),
                    Nullable(Text("firmware_source", "firmware_source of hw/capabilities now")),
                    Text("device_hash", "device_hash of hw/capabilities, empty without"),
                    Integer("passed", "Runs passed in a row"), Integer("needed", "Runs needed in a row"),
                    Integer("failed", "Runs that failed for real"),
                    Nullable(Text("written", "The entry of measured_firmware written, null for none")),
                    {"runs", Type::kAny, "", true, "The runs, oldest first: n, t0, t1, firmware, result (running, "
                     "passed, failed, aborted), reason, steps by id with state, reason, values and rounds, "
                     "operator_errors, link", {}, true, {}, ""}})),
       kSetupOffered},
      {"setup.export", "mowbite_setup",
       "The whole setup as a file to share, for the owner to pass on: the mower, its board and firmware, the lock and "
       "every step with its result, values and tries. Nothing of the map, the place, the network, accounts or a "
       "serial number is in it; the mower is named by device_hash only. The OS sends it nowhere",
       NoParams(),
       Object("result", "The file",
              {Text("name", "A file name for it, mowbite-setup-<platform>-<date>.json"),
               Open(Object(
                   "report", "Its content",
                   {Integer("schema", "Version of this report, 1"), Number("t", "s", "Unix time it was made"),
                    Text("platform", "The platform"),
                    Open(Object("choices", "The answer of every choice that is ok, by step: the profile among them")),
                    Nullable(Object("board", "board of system.info, null where the driver names none",
                                    {Text("type", "The board"), Nullable(Text("variant", "As which mower it runs"))})),
                    Rows("firmware", "The boards and their firmware as the driver names them",
                         {Text("board", "The board"), Text("version", "Its firmware, empty while unknown")}),
                    Nullable(Text("firmware_source", "firmware_source of hw/capabilities now")),
                    Text("device_hash", "device_hash of hw/capabilities, empty without"),
                    Text("os", "The version of the OS, empty for unknown"), Integer("api", "The api of the OS"),
                    Integer("catalog", "Counter of the step list"), Bool("complete", "complete of setup.get"),
                    Bool("schedule_ready", "Whether the schedule may be turned on"),
                    Open(Object("safety", "safety of setup.get: the lock, its date and the firmware measured")),
                    Object("firmware_measure", "The counts of the owner measurement; setup.firmware.export has it all",
                           {Integer("passed", "Runs passed in a row"), Integer("needed", "Runs needed in a row"),
                            Integer("failed", "Runs that failed for real"),
                            Nullable(Text("written", "The entry of measured_firmware written, null for none"))}),
                    Rows("inputs", "The inputs assigned now",
                         {Text("line", "The line of the board"), Text("role", "What it is"),
                          Bool("active_high", "Whether it switches to high")}),
                    {"steps", Type::kAny, "", true,
                     "The steps shown, in their order: id, stage, check, state, attempt, required, result (ok, "
                     "reason, part, skip and note of a skipped one, t, attempt, firmware; null before the first "
                     "end), values, rounds and parts (id, state)",
                     {}, true, {}, ""}}))}),
       kSetupOffered},
      {"setup.platforms", "mowbite_setup",
       "The mowers this image runs as, for the step platform: name, texts and image of each, the one chosen and "
       "whether the installation fixed it",
       NoParams(),
       Object("result", "The mowers",
              {Rows("platforms", "The platforms of the image, by name",
                    {Text("name", "Name for setup.platform.set"),
                     Object("texts", "name, text (what it is) and board (what the driver expects at which port) by "
                                     "language (de, en)"),
                     Nullable(SetupImage("Its drawing from above, null without one"))}),
               Text("current", "The platform the OS runs as, empty in the stage of the choice"),
               Bool("fixed", "The installation fixed it (MOWBITE_PLATFORM): setup.platform.set takes no other")}),
       ""},
      {"setup.platform.set", "mowbite_setup",
       "Chooses the mower and restarts the OS as it; refused while a step runs or the mower is not idle. On a mower "
       "that runs as another one every result goes back and the lock closes with a reset (SETUP platform); the one it "
       "runs as only takes back a choice that still waits for its restart",
       Object("params", "The mower", {Text("platform", "A name of setup.platforms"), SetupVersion()}),
       Object("result", "What happens", {Bool("restart", "The OS restarts as the mower chosen")}), ""},
      {"setup.ports", "mowbite_setup",
       "The serial ports of the mower, read from the system without opening one: for each its USB data, who holds it "
       "and whether a driver of the platform uses it",
       NoParams(),
       Object("result", "The ports",
              {Rows("ports", "Sorted by path",
                    {Text("path", "Device, e.g. /dev/ttyUSB0"),
                     List("by_id", "Links of /dev/serial/by-id to it", Type::kString),
                     Text("driver", "Kernel driver of the device behind it, empty without one"),
                     Nullable(Object("usb", "The USB device, null for a port on the board",
                                     {Text("vendor_id", "4 hex digits"), Text("product_id", "4 hex digits"),
                                      Text("manufacturer", "Text of the device, may be empty"),
                                      Text("product", "Text of the device, may be empty")})),
                     Rows("held_by", "Other processes that have it open", {Integer("pid", "Process id"),
                                                                            Text("name", "Its name")}),
                     Text("node", "The node of the platform that uses it, empty for none"),
                     Bool("free", "No node uses it and nobody holds it: setup.ports.listen takes it")}),
               Bool("resting", "The mower rests (choice of the mower, or SETUP or IDLE without a running step): only "
                               "then setup.ports.listen listens"),
               Bool("listening", "A setup.ports.listen runs")}),
       ""},
      {"setup.ports.listen", "mowbite_setup",
       "Listens on a free port without sending a byte, at the usual rates one after the other, and tells what comes: "
       "NMEA of a GNSS receiver, frames of a WIT IMU, RTCM or none of these. Only while the mower rests and no other "
       "listen runs; it ends early when the mower leaves rest. Opening a port may switch its DTR line, which restarts "
       "some devices: the app says so before. The answer comes when it ends",
       Object("params", "What to listen to",
              {Text("port", "path of setup.ports"),
               Whole("seconds", "s", 1, kSetupListenMaxS,
                     "How long at most, " + std::to_string(kSetupListenDefaultS) + " without", false),
               Integer("baud", "Only this rate, one of 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600",
                       false)}),
       Object("result", "What came",
              {Text("port", "The port"),
               Nullable(Integer("baud", "The rate it was recognized at, null for none")),
               Text("kind", "What it sends", true, {"nmea", "wit", "rtcm", "unknown", "silent"}),
               Number("bytes_per_s", "B/s", "At that rate, else at the rate with the most bytes"),
               Bool("stopped", "It ended early because the mower left rest"),
               Nullable(Object("nmea", "Lines of a GNSS receiver, null without",
                               {Integer("lines", "Lines with a valid checksum"),
                                List("talkers", "e.g. GN, GP; P for proprietary", Type::kString),
                                List("sentences", "e.g. GGA, RMC", Type::kString),
                                Number("gga_hz", "Hz", "GGA lines per second"),
                                Nullable(Integer("fix", "Quality of the last GGA: 0 none, 1 GPS, 2 DGPS, 4 RTK fixed, "
                                                        "5 RTK float; null without GGA"))})),
               Nullable(Object("wit", "Frames of a WIT IMU, null without",
                               {Integer("frames", "Frames with a valid checksum"),
                                List("types", "Frame types, 80 to 95", Type::kInteger)})),
               Nullable(Object("rtcm", "RTCM 3 frames, null without",
                               {Integer("frames", "Frames with a valid CRC"),
                                List("types", "Message numbers", Type::kInteger)})),
               Rows("tried", "Each rate tried, in order",
                    {Integer("baud", "The rate"), Text("kind", "What came at it"), Integer("bytes", "Bytes")})}),
       ""},
      {"setup.image", "mowbite_setup",
       "An image of a step in pieces of at most " + std::to_string(kSetupImageBytes) + " bytes",
       Object("params", "The piece",
              {Text("name", "name of image or image.accent of a step"),
               Count("offset", "B", "Where the piece begins, 0 without"),
               Whole("size", "B", 1, kSetupImageBytes, "Its size at most, the whole image without", false)}),
       Object("result", "The piece",
              {Required(Count("size", "B", "Size of the whole image")),
               Whole("offset", "B", 0, kSetupImageBytes, "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"), Text("sha256", "sha256 of the whole image"),
               Text("type", "Always image/svg+xml")}),
       kSetupOffered},
      {"incidents.download", "mowbite_stats",
       "An incident as a tar archive in pieces of at most " + std::to_string(kIncidentChunkBytes) +
           " bytes; without location the journal goes without place, names of areas and notes and with a shifted date; "
           "without full only the window of the incident (replay window), a run that crashed with its last segments",
       Object("params", "The piece",
              {Client(), Text("id", "The incident"), Count("offset", "B", "Where the piece begins in the archive"),
               Whole("size", "B", 1, kIncidentChunkBytes, "Its size at most"),
               Bool("location", "true for the archive with the place of the mower; none or false without", false),
               Bool("full", "true for the runs as the incident keeps them, from their start where it can be "
                            "replayed; none or false for the window only", false)}),
       Object("result", "The piece, or error for an unknown id or an incident still collecting",
              {Bool("ready", "false while the archive is made (the first call starts it): no data yet, ask again"),
               Count("size", "B", "Size of the whole archive"), Count("offset", "B", "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"),
               Text("sha256", "sha256 of the piece"), Text("archive_sha256", "sha256 of the whole archive")}),
       ""},
      {"incidents.mark", "mowbite_stats",
       "Keeps the last 5 min as an incident with a note, as a report of the user",
       Object("params", "The note",
              {Client(), Text("note", "What happened, at most " + std::to_string(kIncidentMaxNote) + " characters")}),
       Object("result", "The incident", {Text("id", "Its id")}), ""},
      {"incidents.delete", "mowbite_stats", "Deletes one incident, without an id all",
       Object("params", "None for all", {Client(), Text("id", "The incident", false)}, false), Deleted(), ""},
      {"sensors.history", "mowbite_stats",
       "Min, mean and max of the number sensors per step over the last " + std::to_string(kSensorsHistoryHours) +
           " h; the answer stays below " + std::to_string(kHistoryMaxAnswerBytes) +
           " bytes: the step grows to " + HistorySteps(1) + ", then the oldest points go",
       Object("params", "None: all number sensors over the last " + std::to_string(kSensorsHistoryHours) + " h",
              {Client(), List("sensor_ids",
                              "Sensor ids or keys, none for all; ids the history does not know are left out",
                              Type::kString, false),
               Count("from", "unix s", "Points from the one that holds this time on; none for " +
                                           std::to_string(kSensorsHistoryHours) + " h before to"),
               Count("to", "unix s", "Points that begin up to then, the one going on included; none for now"),
               Whole("step", "s", 1, kSensorsHistoryMaxStep, "At least so long a point: " + HistorySteps(0), false)},
              false),
       Object("result", "The history",
              {Whole("step", "s", kSensorsHistorySteps[0], kSensorsHistoryMaxStep, "The step taken: " + HistorySteps(0)),
               UnixTime("from", "The points from then on: from rounded down to the step, later when truncated"),
               UnixTime("to", "The points that begin up to then"),
               Bool("truncated", "The oldest points were left out to keep the answer small"),
               Rows("sensors", "Each number sensor asked for that is recorded now or has values kept, by sensor_id",
                    {Text("sensor_id", "Id of x-sensors or of the platform"),
                     Text("key", "Own id of the sensor, the same as sensor_id without openmower_names"),
                     Text("name", "Name to show"),
                     Text("unit", "Unit of the values, empty for none"),
                     List("points",
                          "[t, min, avg, max] per step with values, oldest first: t its start in unix s, avg "
                          "weighted by the values in it; a step without values is left out",
                          Type::kArray)})}),
       ""},
      {"notify.get", "mowbite_net",
       "The settings of the pushes; of the token only whether there is one. Outside the box of a confirmation once "
       "the login has a password, topic, pushes, sealed, telegram and sms are held back: has_topic, push_count, "
       "has_telegram and sms_count instead",
       NoParams(),
       NotifyAnswer(), ""},
      {"notify.set", "mowbite_net",
       "Changes settings, all or nothing: -32602 with data {field, reason}. A push says so to the targets of before",
       Object("params", "The change",
              [] {
                std::vector<Field> fields = NotifySettings(false);
                fields.push_back(List("offered",
                                      "With events only: the events the client shows; the others keep their "
                                      "choice. Without it the events before api 94 count as offered",
                                      Type::kString, false));
                fields.push_back(Text("token",
                                      "New token for the ntfy server; empty drops it, so does a server of another "
                                      "scheme, host or port without a new token",
                                      false));
                return fields;
              }()),
       NotifyAnswer(), ""},
      {"notify.test", "mowbite_net",
       "Sends a test push to the topic, the phones and the chat of Telegram, or to one address; with channel telegram "
       "to the chat alone; with channel sms a test SMS to the numbers, or to one, in their quiet time too. Goes "
       "in the box of a confirmation as well, since an address or number is personal",
       Object("params", "None for all pushes",
              {Text("channel", "push without", false, {"push", "sms", "telegram"}),
               Text("address", "push: one UnifiedPush address of pushes", false),
               Text("number", "sms: one number of sms", false)},
              false),
       Object("result", "How it went",
              {Text("result",
                    "sent: to at least one (sms: handed to the host; notify.log and the event SMS tell "
                    "the outcome); "
                    "no_target: no topic, no phone and no chat, or no number",
                    true, {"sent", "failed", "no_target"})}),
       ""},
      {"notify.push_add", "mowbite_net",
       "A phone's UnifiedPush address; past " + std::to_string(kNotifyMaxPushes) +
           " the oldest goes. With key the phone gets the reports of an alarm: a push {kind: alarm_report, v: 1, box}, "
           "box in base64: 12 bytes nonce, then AES-256-GCM with its tag of 16 bytes at the end, under the key, over "
           "JSON {alarm, t, state, name, api, lang, position {lat, lon, accuracy, t} or null, picture {url, key, "
           "bytes} or null}; url has a JPEG sealed the same way under that key, for 3 h on ntfy.sh",
       Object("params", "The address",
              {Text("address", "https URL, at most 1000 characters"), ReportKey()}),
       NotifyAnswer(), ""},
      {"notify.push_remove", "mowbite_net", "Drops a phone's UnifiedPush address",
       Object("params", "The address", {Text("address", "As in pushes")}), NotifyAnswer(), ""},
      {"notify.sms_add", "mowbite_net",
       "A number for SMS, at most " + std::to_string(kNotifyMaxSms) +
           " (-32602 number range past them); they go out only where the host has a modem (host.cellular_get)",
       Object("params", "The number", SmsFields(false)), NotifyAnswer(), ""},
      {"notify.sms_remove", "mowbite_net", "Drops a number of sms",
       Object("params", "The number", {Text("number", "As in sms")}), NotifyAnswer(), ""},
      {"notify.telegram_begin", "mowbite_net",
       "Sets a bot of Telegram up, which the user made with BotFather: the answer has a link that opens its chat on a "
       "phone; whoever presses Start there gets the pushes of events and the reports of an alarm, and the chat of "
       "before no more. Refusal TELEGRAM_REFUSED",
       Object("params", "The bot",
              {Text("token", "The token BotFather gave; the stored one without. It never comes back", false)}, false),
       Object("result", "What the user opens",
              {Text("bot", "Its name at Telegram, without @"), Text("link", "https://t.me/<bot>?start=<code>"),
               UnixTime("until", "How long the mower waits for it")}),
       ""},
      {"notify.telegram_remove", "mowbite_net", "Forgets the bot, its token and the chat", NoParams(), NotifyAnswer(),
       ""},
      {"notify.snooze", "mowbite_net", "No reminders for so long; 0 lifts it",
       Object("params", "How long", {Whole("seconds", "s", 0, kNotifyMaxSnooze, "Seconds from now")}), NotifyAnswer(),
       ""},
      {"notify.log", "mowbite_net", "The last pushes, newest first",
       Object("params", "How many", {Whole("limit", "", 1, kNotifyMaxLog, "The last so many", false)}, false),
       Rows("result", "A push",
            {UnixTime("t", "When"),
             Bool("sent", "Reached at least one target; an SMS: handed to the host and not known to have failed"),
             Text("result",
                  "Of an SMS: handed (to the host, no word yet), sent (the network took it), failed or held (by the "
                  "limits of the host)",
                  false, {"handed", "sent", "failed", "held"}),
             Text("reason", "Of an SMS that failed or was held: a reason of the event SMS", false),
             Text("sms_id", "Of an SMS: the one of the event SMS", false),
             Text("kind", "Its event or test"), Text("title", "Its title; an SMS: its text without a position"),
             Text("channel", "sms for an SMS, else not there", false, {"sms"})}),
       ""},
      {"count.get", "mowbite_net",
       "The count of mowers, on from the start: at most once on a UTC day the OS sends a random id (128 bits made on "
       "the mower, from nothing of it), mowbite-os, the platform, the version of the OS, its channel and the version "
       "of the app the mower serves to the counter of MowBite; nothing else, no retry. Where no OS runs the MowBite "
       "Updater counts instead",
       NoParams(), Object("result", "The state", {Bool("enabled", "The count is on")}), ""},
      {"count.set", "mowbite_net",
       "Turns the count on or off: off sends nothing more and deletes the id, on makes a new one at the next report. "
       "-32602 with data {field, reason} for other params",
       Object("params", "The switch", {Bool("enabled", "true: on, false: off")}),
       Object("result", "The state after the call", {Bool("enabled", "The count is on")}), ""},
      {"openmower.status", "mowbite_net",
       "The way back to OpenMower as the MowBite Updater beside the OS gave it at its last look (every 30 s, every "
       "5 s while a switch is on its way)",
       NoParams(), OpenMowerStatus(), kUpdaterOffered},
      {"openmower.back", "mowbite_net",
       "Hands the switch back to OpenMower to the MowBite Updater: only at rest without an emergency, an alarm or a "
       "hold, in the dock and with the blade still, else OPENMOWER_REFUSED; OPENMOWER_SWITCH once it took it. The "
       "updater checks rest and dock again when it runs the switch; its outcome is in openmower.status. Afterwards "
       "only the settings of OpenMower count, its own automatic mowing too: it knows nothing of the alarm, holds or "
       "the schedule of MowBite OS. No login yet: AUTH_CONFIRM_NEEDED comes once mowbite-host with its login runs in "
       "the compose stack",
       NoParams(), Object("result", "Taken by the updater", {Bool("accepted", "Always true")}), kUpdaterOffered},
      {"light.get_profile", "mowbite_light",
       "The lights: the states and effects there are, the profile by state, its defaults, the fixed signal of an "
       "emergency and the limits",
       NoParams(),
       Object("result", "The lights now",
              WithQuietStatus({List("states", "The states of a profile in the order to show them", Type::kString),
               List("effects", "The effects there are", Type::kString),
               Object("profile", "An effect by state"), Object("defaults", "The effect by state after light.reset"),
               LightEffect("emergency", "What every emergency shows; no profile changes it"),
               Object("limits", "Bounds of an effect",
                      {Integer("colors", "Most colours of an effect"),
                       Number("min_period", "s", "Shortest period"), Number("max_period", "s", "Longest period"),
                       Number("max_preview", "s", "Longest light.preview")}),
               Integer("leds", "LEDs on the mower"), LightQuiet(true)})),
       ""},
      {"light.set_profile", "mowbite_light",
       "Stores the profile, all or nothing; a state left out gets its default. The announcement of a command from "
       "away (REMOTE_START) always shows the default of SCHEDULE_START",
       Object("params", "The profile", {Object("profile", "An effect by state of light.get_profile")}),
       LightProfile(), ""},
      {"light.preview", "mowbite_light",
       "Shows an effect for a while, then the state again; an emergency shows over it",
       Object("params", "What to show",
              {LightEffect("effect", "The effect"),
               Number("duration", "s", "How long, more than 0 and at most limits.max_preview; that without", false)}),
       Object("result", "The preview",
              {Number("duration", "s", "How long it shows"),
               Bool("emergency", "An emergency shows over it right now")}),
       ""},
      {"light.reset", "mowbite_light", "Back to the default profile; ends a preview; keeps the quiet time", NoParams(),
       LightProfile(), ""},
      {"light.set_quiet", "mowbite_light",
       "Stores the quiet time of the lights. An emergency, the ready signal of STOP, the announcement of a start of "
       "the schedule and light.preview show as ever. -32602 with data field and reason (missing, value, time, same); "
       "-32004 while an update holds the mower",
       Object("params", "The quiet time", {LightQuiet(false)}),
       Object("result", "The quiet time now", {LightQuiet(true)}),
       ""},
      {"sound.list", "mowbite_sound", "The situations the OS has a sound for, the sound of each and the volume",
       NoParams(),
       Object("result", "The sounds",
              WithQuietStatus({Rows("situations", "A situation, in the order to show them",
                    {Text("name", "Name of the situation", true, SoundSituationNames()),
                     Text("event", "What makes the OS play it, in English"),
                     Nullable(Object("file", "Its sound, null without one",
                                     {Text("source",
                                           "vendor: of the maker of the mower; upload: of the user; os: made by "
                                           "MowBite OS where the maker has none",
                                           true, {"vendor", "upload", "os"}),
                                      Integer("size", "Bytes of the original"),
                                      Text("sha256", "SHA-256 of the original"),
                                      Number("seconds", "s", "How long it plays")}))}),
               Integer("volume", "0 to 100; 0 is silent"),
               Nullable(Text("siren_tone",
                             "The tone of the OS for SIREN, heard without an upload for it; null where the mower has "
                             "only the tone of its board",
                             true, SirenTones())),
               Nullable(Text("speaker",
                             "What the owner said of the speaker (sound.speaker), unset before he did; until it is "
                             "present the OS plays nothing but the test tone of sound.test. null where the OS knows "
                             "its speaker and does not ask",
                             true, {"unset", "present", "absent"})),
               BoardSounds(),
               SoundQuiet(true)})),
       kSoundOffered},
      {"sound.play", "mowbite_sound",
       "Plays the sound of a situation once, to listen to it; refused (SOUND_REFUSED) in an emergency (EMERGENCY), "
       "without a confirmed speaker (NO_SPEAKER), without a sound (NO_FILE) and while the sound is on its way to the "
       "speaker (NOT_READY)",
       Object("params", "The situation", {Text("situation", "A name of sound.list", true, SoundSituationNames())}),
       Object("result", "What plays",
              {Text("situation", "The situation"), Number("seconds", "s", "How long it plays")}),
       kSoundOffered},
      {"sound.stop", "mowbite_sound", "Ends the sound that plays; refused (SOUND_REFUSED) in an emergency", NoParams(),
       Object("result", "Empty"), kSoundOffered},
      {"sound.volume", "mowbite_sound",
       "Reads the volume of the sounds and that of the talk of the app, or sets either; volume 0 is silent, also in an "
       "emergency. The gain of talk.start follows talk alone: talk_max_gain of the platform at 100, never more, "
       "whatever the volume and the quiet time; talk 0 refuses it (MUTED). The warnings keep their volume. A change while an "
       "update holds the mower is refused with -32004",
       Object("params", "None to read",
              {Integer("volume", "0 to 100, the sounds", false), Integer("talk", "0 to 100, the talk of the app", false)},
              false),
       Object("result", "The volumes now",
              {Integer("volume", "0 to 100, the sounds"), Integer("talk", "0 to 100, the talk of the app")}),
       kSoundOffered},
      {"sound.set_quiet", "mowbite_sound",
       "Stores the quiet time of the sounds; sound.play plays as ever, volume 0 stays silent. -32602 with data field "
       "and reason (missing, value, time, same); -32004 while an update holds the mower",
       Object("params", "The quiet time", {SoundQuiet(false)}),
       Object("result", "The quiet time now", {SoundQuiet(true)}),
       kSoundOffered},
      {"sound.siren_tone", "mowbite_sound",
       "Chooses the tone of the OS for the siren of the alarm (situation SIREN); sound.play plays it to listen to. "
       "An upload for SIREN is heard instead until sound.delete. Refused (SOUND_REFUSED) with NO_FILE where "
       "siren_tone is null; -32004 while an update holds the mower",
       Object("params", "The tone", {Text("tone", "Which one", true, SirenTones())}),
       Object("result", "The tone now",
              {Text("siren_tone", "As in sound.list", true, SirenTones()),
               Number("seconds", "s", "How long one round of it takes")}),
       kSoundOffered},
      {"sound.test", "mowbite_sound",
       "Plays a short test tone, so that the owner can tell whether a speaker is connected; also before sound.speaker "
       "and in the quiet time, at the volume of sound.volume or at 60 while that is 0. It changes nothing at the "
       "mower. Refused (SOUND_REFUSED) in an emergency (EMERGENCY) and while the speaker does not answer (NOT_READY)",
       NoParams(),
       Object("result", "The tone that plays",
              {Number("seconds", "s", "How long it plays"), Integer("volume", "0 to 100, the volume it plays at")}),
       kSpeakerAsked},
      {"sound.speaker", "mowbite_sound",
       "Stores whether a speaker is connected, as the owner says; the OS asks for no test and takes false at any "
       "time. With true the OS plays its sounds and turns off those the mower played by itself; false gives them "
       "back. The board takes either only while the mower stands with the blade off (board_sounds pending until "
       "then). -32004 while an update holds the mower",
       Object("params", "The answer of the owner", {Bool("present", "A speaker is connected")}),
       Object("result", "The speaker now",
              {Text("speaker", "As in sound.list", true, {"present", "absent"}), BoardSounds()}),
       kSpeakerAsked},
      {"sound.login_tone", "mowbite_sound",
       "For mowbite-host: plays a tone of its login on the speaker of the OS, at the volume of sound.volume (silent at "
       "0), also in the quiet time; the host leaves out the tones of a waiting request there. Refused "
       "(SOUND_REFUSED) in an emergency (EMERGENCY), without a confirmed speaker (NO_SPEAKER) and while the speaker "
       "does not answer (NOT_READY)",
       Object("params", "The tone", {Text("tone", "Which one", true, LoginTones())}),
       Object("result", "What plays", {Number("seconds", "s", "How long it plays, 0 at volume 0")}),
       kSpeakerAsked},
      {"sound.upload", "mowbite_sound",
       "Uploads an MP3 of at most 2 MB and 30 s for a situation in parts, one upload at a time, also in an emergency; "
       "part 0 starts it, the same file from part 0 starts it again. The OS checks it after the last part and only "
       "then plays it instead of the vendor's sound. Refused (SOUND_REFUSED) for a wrong file, order or size and while "
       "another upload runs; an unfinished upload is dropped 60 s after its last part; -32004 while an update holds "
       "the mower",
       Object("params", "A part",
              {Text("situation", "A name of sound.list", true, SoundSituationNames()),
               Integer("part", "Number of this part, from 0"), Integer("parts", "How many parts the file has"),
               Text("data", "The bytes of this part in base64, at most 512 KB before base64"),
               Text("sha256", "SHA-256 of the whole file in lower-case hex, the same in every part")}),
       Object("result", "After a part before the last: received; after the last: the sound now",
              {Integer("received", "Number of the part taken", false),
               Text("situation", "The situation", false), Text("source", "Always upload", false, {"upload"}),
               Number("duration_s", "s", "How long it plays", false),
               Text("sha256", "SHA-256 of the file", false)}),
       kSoundOffered},
      {"sound.delete", "mowbite_sound",
       "Deletes the upload of a situation, so that the vendor's sound plays again, else the one of the OS, or none "
       "without either; nothing to delete is no error. -32004 while an update holds the mower",
       Object("params", "The situation", {Text("situation", "A name of sound.list", true, SoundSituationNames())}),
       Object("result", "The sound of the situation now, as sound.list has it",
              {Text("situation", "The situation"),
               Nullable(Text("source", "vendor or os, or null without a sound", true, {"vendor", "os"})),
               Nullable(Object("file", "Its sound, null without one",
                               {Text("source", "vendor or os", true, {"vendor", "os"}),
                                Integer("size", "Bytes of the original"), Text("sha256", "SHA-256 of the original"),
                                Number("seconds", "s", "How long it plays")}))}),
       kSoundOffered},
      {"talk.start", "mowbite_sound",
       "The owner talks over the speaker of the mower: keeps the place of the one sender on the stream server and "
       "gives the address the app sends to (WHIP, Opus) with a token for one connection, which has to begin before "
       "expires. The talk goes on while that connection does, at most seconds, and ends at talk.stop, after 0.5 s "
       "without sound, before any other sound of the mower, in an emergency, when the account is taken back or the "
       "login loses its password, and when the bridge goes offline (TALK_ENDED). Only for the accounts of the app; "
       "refused (TALK_REFUSED) while the login has no password (LOGIN_OPEN), not over the branch of an account "
       "(NOT_APP), in an emergency (EMERGENCY), while someone talks (BUSY), without a confirmed speaker "
       "(NO_SPEAKER), at talk 0 of sound.volume (MUTED), without the stream server (NO_MEDIA_SERVER), over the modem with "
       "live_cellular off (CELLULAR) and while the speaker does not answer (NOT_READY). The quiet time does not count",
       Open(Object("params", "None, or how the app reaches the mower; other keys are ignored",
                   {Bool("tls", "url leads through the encrypted door of the mower, as in camera.stream", false)},
                   false)),
       Object("result", "Where to send",
              {Text("url", "WHIP address with the token", true), Text("protocol", "Always whip", true, {"whip"}),
               Integer("seconds", "s, the longest talk", true),
               Integer("expires", "unix s, the connection has to begin before", true)}),
       kTalkOffered},
      {"talk.stop", "mowbite_sound",
       "Ends the talk of this account (TALK_ENDED with STOPPED); without one it does nothing and still succeeds",
       NoParams(), Object("result", "Empty"), kTalkOffered},
      {"camera.list", "mowbite_camera",
       "The cameras of the mower; CAMERA_CHANGED tells when one of them can stream again or no longer, or streams "
       "with other protocols or at another size", NoParams(),
       Rows("result", "A camera, in the order they first reported",
            {Text("id", "Its id for camera.stream"), Text("name", "Its name to show"),
             Text("kind", "What it is for: obstacle, stereo, rear or another kind of the platform"),
             Nullable(Text("position", "Where it looks, null when unknown or not fixed", true,
                           {"front", "rear", "left", "right"})),
             Integer("width", "Width of the picture in pixels"), Integer("height", "Height of the picture in pixels"),
             Bool("detections", "The boxes of the camera AI are drawn into the picture"),
             List("protocols", "How it streams, mjpeg or webrtc; camera.stream takes the first without a protocol",
                  Type::kString),
             Bool("available", "Whether it can stream now"),
             Text("reason", "Why not, only while it is not available: a reason of CAMERA_REFUSED in x-reasons", false),
             Text("detail", "A few English words on the reason, for the log", false)}),
       kCameraOffered},
      {"camera.stream", "mowbite_camera",
       "Keeps a place for one viewer and gives the address to watch from: for one connection, which has to begin "
       "before expires; the place is free again when that connection ends, and every new connection needs a new "
       "call. At most two viewers at once over all cameras (CAMERA_BUSY). mjpeg: a GET of url gives "
       "multipart/x-mixed-replace, every part one JPEG with its own Content-Length, and every answer to that GET, "
       "also a refusal, carries Access-Control-Allow-Origin: *; webrtc: url is a WHEP endpoint (H.264). Refused "
       "(CAMERA_REFUSED) while the camera is not available; -32602 for an id or a protocol it does not have and "
       "for detections true at a camera without",
       Object("params", "The camera",
              {Text("id", "An id of camera.list"),
               Text("protocol", "One of its protocols; its first without", false, {"mjpeg", "webrtc"}),
               Bool("detections",
                    "For this stream: true with the boxes of the camera AI, false without; without, the boxes are "
                    "there when camera.list has detections true",
                    false),
               Text("replaces",
                    "The url of an earlier camera.stream whose picture the viewer leaves for this one: its place, "
                    "waiting or connected, is free first and its connection ends; an unknown one is ignored",
                    false),
               Bool("tls",
                    "url leads through the encrypted door of the mower (field tls of mowbite/auth/status), for a "
                    "client that is connected there",
                    false)}),
       Object("result", "The stream",
              {Text("url", "http address with the token of this connection, https with tls; its host is the IPv4 of "
                    "the mower in the network of its default route"),
               Text("protocol", "The protocol of url", true, {"mjpeg", "webrtc"}),
               UnixTime("expires", "The connection has to begin before this"),
               Bool("detections", "Whether the boxes of the camera AI are in the picture")}),
       kCameraOffered},
      {"camera.unlock", "mowbite_camera",
       "Deletes the lock a camera keeps after a kernel crash while it ran (reason LOCKED_AFTER_CRASH in camera.list), "
       "so it may stream again. The camera may have caused the crash: unlock it only when it is clear it did not. "
       "Only at rest: IDLE without a sub state, docked or not, with the blade still. Refused (CAMERA_UNLOCK_REFUSED) "
       "for a camera without that lock, away from rest, without an unlock service at the camera, when the camera "
       "could not delete the lock, and after 5 s without an answer (TIMEOUT: camera.list tells whether it worked); "
       "-32602 for an id it does not have. CAMERA_CHANGED follows once the camera reports again",
       Object("params", "The camera", {Text("id", "An id of camera.list")}),
       Object("result", "The lock is deleted",
              {Bool("unlocked", "Always true"),
               Text("reason", "What the lock said of the crash, one line, may be empty")}),
       kCameraOffered},
      {"vision.obstacles.list", "mowbite_obstacles",
       "The obstacles the sensors of the mower saw, kept on the mower only: at most limit.entries, limit.bytes with "
       "the photos and limit.days since last seen, the least recently seen go first. Things of one place (objects "
       "within 0.5 m) or of one kind within 30 s are one entry; OBSTACLE_SEEN tells of a new one",
       Object("params", "Which",
              {Client(), Number("since", "s", "Only the entries last seen after this unix time; all without", false)}),
       Object("result", "The list",
              {Text("mode", "obstacle_mode now", true, ObstacleModes()),
               Text("mode_max",
                    "The highest obstacle_mode proven on this platform; a higher setting acts as this one", true,
                    ObstacleModes()),
               Text("sensitivity", "obstacle_sensitivity as it acts now", true, ObstacleSensitivities()),
               List("sensitivities",
                    "The levels of obstacle_sensitivity this platform offers; empty where there is no choice",
                    Type::kString),
               Bool("photos", "obstacle_photos now: whether new entries get a photo"),
               Object("sight", "Whether the sensors see now",
                      {Bool("ok", "All of them see"),
                       Nullable(Text("reason", "Why not, null with ok: a reason of OBSTACLE_SIGHT in x-reasons"))}),
               Object("limit", "What the mower keeps",
                      {Integer("entries", "Entries at most"), Integer("bytes", "Bytes with the photos at most"),
                       Number("days", "d", "Days since last seen at most")}),
               ObstacleRow()}),
       kObstaclesOffered},
      {"vision.obstacles.image", "mowbite_obstacles",
       "The photo of an entry in pieces of at most " + std::to_string(kObstacleImageBytes) +
           " bytes; -32602 for a name the list does not have",
       Object("params", "The piece",
              {Client(), Text("name", "image.name of an entry"), Count("offset", "B", "Where the piece begins, 0 without"),
               Whole("size", "B", 1, kObstacleImageBytes, "Its size at most, the most without", false)}),
       Object("result", "The piece",
              {Count("size", "B", "Size of the whole photo"), Count("offset", "B", "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"), Text("sha256", "sha256 of the whole photo"),
               Text("type", "Always image/jpeg", true, {"image/jpeg"})}),
       kObstaclesOffered},
      {"emergency.image", "mowbite_obstacles",
       "The photo of EMERGENCY_PHOTO in pieces of at most " + std::to_string(kObstacleImageBytes) +
           " bytes, as vision.obstacles.image. Kept on the mower only, the latest ones for a limited time; the OS puts "
           "none into a support file, backup or export, only this method gives one out. -32600 EMERGENCY_IMAGE_REFUSED "
           "PHOTO_GONE for a name it does not keep (any more), also after emergency_photos was switched off",
       Object("params", "The piece",
              {Client(), Text("name", "image.name of EMERGENCY_PHOTO"),
               Count("offset", "B", "Where the piece begins, 0 without"),
               Whole("size", "B", 1, kObstacleImageBytes, "Its size at most, the most without", false)}),
       Object("result", "The piece",
              {Count("size", "B", "Size of the whole photo"), Count("offset", "B", "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"), Text("sha256", "sha256 of the whole photo"),
               Text("type", "Always image/jpeg", true, {"image/jpeg"})}),
       kEmergencyPhotosOffered},
      {"alarm.photos.list", "mowbite_camera",
       "The photos of alarms on the mower, newest first. Earlier alarms give way first, then of the newest what lies "
       "between its first 200 photos and its latest",
       Object("params", "Which",
              {Integer("alarm", "One of alarms; that of before, else the newest without", false),
               Text("before", "Only photos older than this one, a name", false),
               Whole("limit", "", 1, kAlarmPhotosMax, "Photos at most, 200 without", false), Client()},
              false),
       Object("result", "What is there",
              {Rows("alarms", "Each alarm with photos",
                    {UnixTime("alarm", "since of alarm.get; without a safe clock then the time of the first photo"),
                     Integer("photos", "How many"), Integer("bytes", "Their bytes"),
                     Number("first_t", "unix s", "When the first was taken"),
                     Number("last_t", "unix s", "When the last was taken")}),
               Rows("photos", "The photos of one of them",
                    {Text("name", "For alarm.photos.image"), Text("camera_id", "The camera, an id of camera.list"),
                     Number("t", "unix s", "When it was taken"), Integer("bytes", "Bytes of the JPEG")}),
               Bool("more", "There are older ones of this alarm"),
               Object("limit", "What the mower keeps",
                      {Integer("bytes", "Bytes at most"), Number("days", "d", "Days at most")})}),
       "where the mower has a camera"},
      {"alarm.photos.image", "mowbite_camera",
       "A photo of alarm.photos.list in pieces of at most " + std::to_string(kObstacleImageBytes) +
           " bytes, as vision.obstacles.image. The OS puts none into a support file, backup or export. -32600 "
           "ALARM_PHOTO_REFUSED PHOTO_GONE for a name it does not keep (any more)",
       Object("params", "The piece",
              {Client(), Text("name", "name of a photo"), Count("offset", "B", "Where the piece begins, 0 without"),
               Whole("size", "B", 1, kObstacleImageBytes, "Its size at most, the most without", false)}),
       Object("result", "The piece",
              {Count("size", "B", "Size of the whole photo"), Count("offset", "B", "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"), Text("sha256", "sha256 of the whole photo"),
               Text("type", "Always image/jpeg", true, {"image/jpeg"})}),
       "where the mower has a camera"},
      {"alarm.photos.delete", "mowbite_camera",
       "Removes the photos of an alarm, or all without alarm; ALARM_PHOTOS tells the other clients",
       Object("params", "Which", {Integer("alarm", "One of alarms; all without", false), Client()}, false),
       Object("result", "What went", {Integer("removed", "Photos removed")}), "where the mower has a camera"},
      {"vision.obstacles.clear", "mowbite_obstacles",
       "Removes an entry with its photo, or all without id; OBSTACLES_CLEARED tells the other clients. A thing the "
       "sensors still see gets no new entry by that: only once it was out of sight for a while (30 s by default) and "
       "is seen and confirmed anew. -32602 for an id the list does not have",
       Object("params", "Which", {Client(), Integer("id", "The entry; all without", false)}),
       Object("result", "What went", {Integer("removed", "Entries removed")}), kObstaclesOffered},
      {"vision.obstacles.label", "mowbite_obstacles",
       "What the owner says an entry is, for checking the model by hand: right, or wrong with what it really is; "
       "none takes the label back. Kept with the entry on the mower only, gone with it; nothing leaves the mower by "
       "it. -32602 for an id the list does not have, a class not in the list, wrong without a class, other without "
       "a text or a text with another class",
       Object("params", "The label",
              {Client(), Integer("id", "The entry"),
               Text("verdict", "right, wrong, or none to take it back", true, {"right", "wrong", "none"}),
               Text("class", "What it really is; needed with wrong", false, ObstacleLabelClasses()),
               Text("other", "With class other: what it is, 1 to " + std::to_string(kObstacleLabelText) +
                                 " characters", false)}),
       Object("result", "The entry now", {Nullable(ObstacleLabel())}), kObstaclesOffered},
      {"map.replace", "mowbite_map",
       "Replaces the map with the one given, in the shape of map/json. With a second parameter {\"expected_sha256\": "
       "sha256 of the map/json text the client last read} another map stored meanwhile is not replaced (-32001 map "
       "changed meanwhile). The map carries frame as map/json does: without utm there it is refused (-32000 MAP_FRAME, "
       "the data as MAP_REFUSED), as a map from before api 121 or of another program lies askew here; an empty map "
       "needs none. A client hands frame on and never sets it. frame_open of an area or docking station ends only with "
       "map.frame.confirm, a new recording or its removal: left out here it stays, and brought along for one that is "
       "settled and lies elsewhere it opens that again",
       List("params", "[map] or [map, {expected_sha256}]", Type::kObject),
       Text("result", "Successfully stored map (n areas)"), ""},
      {"map.area_properties", "mowbite_map",
       "The properties an area of the map may have. mow_height_mm: the cutting height of a mowing area in mm instead of "
       "/logic/mow_height_mm while the blade cuts in it, a change at once; map.replace takes it as params.set takes "
       "that setting, rounded and within its range; no effect where system.info.blade_height is null",
       NoParams(),
       List("result", "Property names", Type::kString), ""},
      {"map.frame.confirm", "mowbite_map",
       "Says for an area or docking station with frame_open in map/json how it came about: driven, recorded with the mower "
       "under MowBite OS, moves it to the place in its frame_open; drawn, on the aerial view, from a file or taken over "
       "from OpenMower, leaves it where it is; then frame_open is gone. frame_open: {moved_m (how far the point that "
       "moves most would move), hint (driven, drawn or null), points (the outline then) or position and heading of a "
       "docking station}. Until all are settled nothing drives by itself (MAP_FRAME_OPEN). map/json goes "
       "out before the answer. -32000 with MAP_REFUSED in data: UNKNOWN_AREA, NOT_OPEN, BUSY while the mower does not "
       "rest; -32001 map changed meanwhile",
       Object("params", "The answer for one part",
              {Text("id", "Id of the area or docking station"),
               Text("as", "driven: with MowBite OS; drawn: also from OpenMower", true, {"driven", "drawn"}),
               Text("expected_sha256", "sha256 of the map/json text the client last read")}),
       Object("result", "What is left", {List("open", "Ids still open", Type::kString)}), ""},
      {"map.backup.list", "mowbite_map",
       "The earlier maps the mower keeps: one before every change by itself, the oldest of these go first, and those "
       "of map.backup.create, which stay until map.backup.delete. The order is that of making them, also when the "
       "clock was wrong",
       NoParams(),
       Object("result", "The backups",
              {Rows("backups", "The newest first",
                    {Text("id", "Its id, never given twice"), UnixTime("t", "When it was made, by the clock of the mower"),
                     Text("kind", "Made before a change or by hand", true, {"auto", "manual"}),
                     Nullable(Text("name", "The name given by hand, null for auto")),
                     Nullable(Text("before", "What changed the map then, null for manual: a client (map.replace), the "
                                   "planner, a recording, the docking station, map.frame.confirm, map.backup.restore",
                                   true, {"app", "planner", "recording", "dock", "frame", "restore"})),
                     Count("size", "B", "Size of its map/json text"),
                     Integer("areas", "How many areas it has, without the pictures on the map (decor with pin)"),
                     Integer("docking_stations", "How many docking stations it has"),
                     Text("sha256", "sha256 of its map/json text: the one of now is that map"),
                     Nullable(Object("datum", "The datum it was recorded in, null for unknown",
                                     {Number("lat", "deg", "Latitude"), Number("lon", "deg", "Longitude")})),
                     Bool("fits", "Whether its datum is the one in use, as map.backup.restore needs it")}),
               Nullable(Object("failed", "The last backup before a change, when it could not be stored; the change went on",
                               {UnixTime("t", "When"), Text("message", "Why, in English")})),
               Integer("max_auto", "Most backups by itself"), Integer("max_manual", "Most backups by hand"),
               Count("max_bytes", "B", "Most of all together"),
               Count("max_manual_bytes", "B", "Most of those by hand together, so that room stays for the others")}),
       ""},
      {"map.backup.create", "mowbite_map",
       "Keeps the map of now under a name. -32000 with MAP_REFUSED in data: NO_MAP, BACKUPS_FULL; -32004 while an "
       "update holds the mower",
       Object("params", "The name",
              {Text("name", "1 to " + std::to_string(kMapBackupMaxName) + " characters")}),
       Object("result", "The backup", {Text("id", "Its id")}), ""},
      {"map.backup.get", "mowbite_map",
       "The map/json text of a backup in pieces of at most " + std::to_string(kMapBackupChunkBytes) +
           " bytes, to look at or to save. -32000 with MAP_REFUSED in data: UNKNOWN_BACKUP",
       Object("params", "The piece",
              {Text("id", "The backup"), Integer("offset", "Where the piece begins in the text (B), 0 without", false),
               Whole("size", "B", 1, kMapBackupChunkBytes, "Its size at most", false)}),
       Object("result", "The piece",
              {Count("size", "B", "Size of the whole text"), Count("offset", "B", "Where the piece begins"),
               Text("data", "The piece in base64, empty at the end"), Text("sha256", "sha256 of the piece"),
               Text("map_sha256", "sha256 of the whole text")}),
       ""},
      {"map.backup.restore", "mowbite_map",
       "The map becomes the one of the backup, as map.replace would store it, frame_open included. The map of now is "
       "kept first (before restore); when that fails nothing changes. -32000 with MAP_REFUSED in data: UNKNOWN_BACKUP, "
       "BUSY while the mower does not rest, BACKUP_DATUM, BACKUP_FAILED, MAP_FRAME; -32001 map changed meanwhile; "
       "-32004 while an update holds the mower",
       Object("params", "Which",
              {Text("id", "The backup"),
               Text("expected_sha256", "sha256 of the map/json text the client last read")}),
       Object("result", "Empty"), ""},
      {"map.backup.delete", "mowbite_map",
       "Deletes one backup. -32000 with MAP_REFUSED in data: UNKNOWN_BACKUP; -32004 while an update holds the mower",
       Object("params", "Which", {Text("id", "The backup")}), Object("result", "Empty"), ""},
      {"ntrip.get", "mowbite_ntrip", "The access to the caster for corrections, without user and password",
       NoParams(), NtripAccess(), ""},
      {"ntrip.set", "mowbite_ntrip",
       "Stores the access in IDLE, all or nothing; a stored login stays only for the same host and port",
       Object("params", "The access",
              {Text("host", "Host of the caster"), Text("mountpoint", "Mountpoint"),
               Integer("port", "Port, 2101 without one", false), Integer("version", "1 or 2, 2 without one", false),
               Text("user", "User", false), Text("password", "Password", false)}),
       NtripAccess(), "only with access_over_rpc"},
      {"ntrip.delete", "mowbite_ntrip", "Removes the access in IDLE", NoParams(), NtripAccess(),
       "only with access_over_rpc"},
      {"ntrip.mountpoints", "mowbite_ntrip",
       "Asks a caster for the mountpoints it lists, without a login, at any time and over the way of the corrections. "
       "The answer comes within 20 s: wait longer than that. Nothing is stored, ntrip.set alone takes one of them; "
       "typing a name in stays possible, as not every caster gives a list. The answer tells about where the garden is: "
       "keep it out of support packages. -32000 with NTRIP_REFUSED in data: UNREACHABLE, NO_LIST, LOGIN, BUSY",
       Object("params", "The caster",
              {Text("host", "Host of the caster; not the mower itself"),
               Integer("port", "Port, 2101 without one", false)}),
       Object("result", "What the caster offers",
              {Text("host", "Host asked"), Integer("port", "Port asked"),
               Integer("total", "How many streams the caster lists"),
               Integer("skipped",
                       "How many of them are left out as they do not fit: other than RTCM 3, or a name ntrip.set would "
                       "not take. More than mountpoints and skipped together: only the first 200 are here"),
               Rows("mountpoints",
                    "Those that fit: with nearest first, then by distance, then without one; empty when none fits",
                    {Text("name", "Mountpoint for ntrip.set"), Text("place", "Place as the caster names it"),
                     Text("format", "Format as the caster names it, such as RTCM 3.2"),
                     Text("systems", "Satellite systems as the caster names them, such as GPS+GLO+GAL"),
                     Bool("nearest", "The caster computes the corrections for the place of the mower, or picks the "
                                     "station for it"),
                     Text("login", "What it wants; the mower cannot use one with digest", true,
                          {"none", "basic", "digest"}),
                     Bool("fee", "It costs money"),
                     Number("distance", "m",
                            "From the mower to the station, left out with nearest and when one of the two places is "
                            "unknown",
                            false)})}),
       "only with access_over_rpc"},
      {"update.status", "mowbite_host",
       "What the updater does and what is there; the same retained on mowbite/update/status", UpdateParams({}),
       UpdateStatus(), kHostOffered},
      {"update.start", "mowbite_host",
       "Installs the newest available revision of the component or the one given, one update at a time; os waits "
       "for the gate (IDLE on the charging contacts, the hold granted) for up to 30 min, the app and the host for "
       "none. The host starts itself anew and gives the result "
       "once the new one confirmed itself after 60 s, else it goes back. Refused (UPDATE_REFUSED) when none is there "
       "or one runs. kernel (a Tron with kernel in update.status): only with confirm; its gate asks besides for "
       "charging (NOT_CHARGING), the charge of battery_min of the platform (BATTERY_LOW with battery_percentage and "
       "limit) and no unfinished mowing job (JOB_OPEN). kernel.restart tells the restart; under the new kernel the "
       "host confirms it once the hardware checks of host.confirm_start are ok and MowBite OS is healthy, else the "
       "mower restarts into the fixed kernel after kernel.times.check_s and last ends rolled_back with "
       "KERNEL_FELL_BACK. A write that fails restarts nothing (KERNEL_WRITE_FAILED). BUSY while a kernel on trial "
       "of the installer waits in recovery. base (a Tron with base in update.status): the same with "
       "BASE_CONFIRM_NEEDED, base.restart, BASE_FELL_BACK and BASE_WRITE_FAILED; healthy means MowBite OS and those "
       "hardware checks that were ok before. When MowBite OS halted because it needs a newer base system, base goes in "
       "all the same, without the gate asking for the contacts, the charge or the job, also while the firmware of a "
       "board is not finished, and MowBite OS starts held in it. Only one of kernel, base and the components at a time",
       UpdateParams({UpdateTarget(),
                     Text("revision", "A revision of available or found by update.check; the newest without", false),
                     ResetJobs(), RestartConfirm()},
                    true),
       UpdateStatus(), kHostOffered},
      {"update.start_all", "mowbite_host",
       "Installs everything that is available, one after the other: host, app, os, base, kernel, each as update.start "
       "does with its gate. The host goes on by itself over the restarts, whether an app is open or not; chain of "
       "update.status tells how far it is. What does not fit yet (an os that needs the new base) comes after what it "
       "needs. A part that fails or that the mower does not take is told with its reason and the next one begins; a "
       "gate that stays closed for 30 min or update.abort ends the whole. On a Tron only with confirm "
       "(KERNEL_CONFIRM_NEEDED), two parts restart the mower. NO_NEWER when nothing is there and nothing is on its "
       "way. updates_open of mowbite/host/status: whether something is left to install, null while that is not known",
       UpdateParams({ResetJobs(), Bool("confirm",
                                       "true from the dialog of the app that tells the restarts of the mower", false)}),
       UpdateStatus(), kHostOffered},
      {"update.abort", "mowbite_host",
       "Stops the update before its switch; after it the health check decides. Ends update.start_all as a whole",
       UpdateParams({}), UpdateStatus(), kHostOffered},
      {"update.rollback", "mowbite_host",
       "Goes back to the previous installation through the same gate, the app without an own one before to the "
       "bundled one, the host to its seed in the rootfs; the revision left and every newer one skipped on the way "
       "are then not installed by themselves. The app sends revision whenever the component has before_previous in "
       "update.status, null included: without it a second call goes forward again. "
       "NO_PREVIOUS with no installation kept to go to, the seed of the host among them. os: BASE_TOO_OLD when that "
       "one needs a newer base system than the one that runs. kernel: only with confirm, "
       "through the gate of its update back to the fixed kernel with one restart (kernel.restart), nothing is written; "
       "NO_PREVIOUS while the fixed kernel runs. base: the same, back to previous of base; BASE_STILL_NEEDED while "
       "something installed or the kernel that runs needs the newer one",
       UpdateParams({UpdateTarget(),
                     Text("revision",
                          "The revision of previous or before_previous of update.status, another is refused with "
                          "UNKNOWN_REVISION; previous without. INVALID for kernel and base",
                          false),
                     ResetJobs(), RestartConfirm()},
                    true),
       UpdateStatus(), kHostOffered},
      {"update.check", "mowbite_host",
       "Looks for bundles in the inbox now and asks the release index on the net in the background, as it does every "
       "6 h; a bundle newer than what runs is downloaded, never installed by that. Over the modem only with "
       "updates_cellular of host.cellular_set, else the download waits for WLAN",
       UpdateParams({}), UpdateStatus(), kHostOffered},
      {"update.news", "mowbite_host",
       "What the releases after the one that runs up to the available one bring, for the screen of the update; of the "
       "chosen channel and this platform, as their release index tells it",
       UpdateParams({Component()}, true),
       Object("result", "The news",
              {Component(), Nullable(Text("revision", "The available revision, null without one")),
               Rows("news", "The releases with a text, newest first, at most 10",
                    {Text("revision", "Its revision"), Version(), Time("date", "When it was built"),
                     Object("notes", "What it brings, plain text, one thing a line",
                            {Text("de", "German"), Text("en", "English")})})}),
       kHostOffered},
      {"update.set_channel", "mowbite_host",
       "Chooses which releases of the index count: stable, or preview for previews as well; then asks the index",
       UpdateParams({Text("channel", "stable or preview", true, {"stable", "preview"})}, true), UpdateStatus(),
       kHostOffered},
      {"update.set_auto", "mowbite_host",
       "Switches the automatic update on or off and sets its window; it needs an app as new as min_app. It takes "
       "the switch also without a sure clock, only the update in the window waits for one",
       UpdateParams(Auto(false)),
       UpdateStatus(), kHostOffered},
      {"host.restart_os", "mowbite_host",
       "Starts MowBite OS again, its restarts from 0: always when it is stopped, down or halted, else only in IDLE "
       "without an emergency or the restart hold; never during an update. The restart hold judges at the start as "
       "always",
       NoParams(), Object("result", "os of mowbite/host/status after the restart", HostOs()), kHostOffered},
      {"host.hardware", "mowbite_host",
       "Switches the drivers of the platform on or off (MOWBITE_HARDWARE in the settings of the OS) and restarts the "
       "OS with the rule of host.restart_os; hardware in mowbite/host/status shows the setting. The setup program asks "
       "for it with its step hardware",
       Object("params", "On or off", {Bool("on", "true: the drivers run, false: they do not start", true)}),
       Object("result", "os of mowbite/host/status after the restart", HostOs()), kHostOffered},
      {"host.confirm_start", "mowbite_host",
       "Ends the trial period of a newly written system (trial in mowbite/host/status) once its start is good: the "
       "pack of the installer unpacked, a WLAN connection, MowBite OS running, the first installation done; else "
       "START_NOT_OK with what fails, or BUSY while the first installation runs or, in the first minute, the kernel "
       "still brings up its drivers. A call counts as reaching the "
       "mower only while the first installation runs or once the start is good, so a bad start still goes back into "
       "the USB mode on its own. Without a trial period nothing to do",
       Open(Object("params", "Optional",
                   {Text("challenge", "32 to 128 hex digits (0-9, a-f) for proof; INVALID otherwise", false)})),
       Object("result", "The trial period after the call",
              {Bool("trial", "Always false: it is over"),
               Text("proof",
                    "HMAC-SHA256 in hex of the challenge under the install id the installer put on this mower; "
                    "missing without a challenge or an id",
                    false),
               List("notes", "Other services that failed, as \"failed: <unit>\"; missing without", Type::kString,
                    false),
               KernelOf(false), KernelChecks(false),
               Text("kernel_proof",
                    "Tron only: HMAC-SHA256 in hex under the install id of the challenge, \":\" and {kernel, checks} "
                    "as JSON with sorted keys, no spaces and only ASCII; missing without a challenge or an id",
                    false)}),
       kHostOffered},
      {"host.wifi_scan", "mowbite_host",
       "The WLANs the mower sees now, the one in use first, then by signal; UNSUPPORTED without NetworkManager",
       NoParams(),
       Object("result", "What the mower sees",
              {List("networks", "Each {ssid, signal 0 to 100, secure, in_use}, at most 64", Type::kObject)}),
       kHostOffered},
      {"host.wifi_set", "mowbite_host",
       "Tries the WLAN in the background and answers at once: the mower keeps it only once it connected and any "
       "request reached it over the new WLAN within 5 min, else the connection before comes back (wifi failed, "
       "WIFI_FAILED). The outcome is wifi in mowbite/host/status. The password is never sent back, logged or shown in "
       "a status; INVALID for a name or password out of range, BUSY while a change runs or waits to be reached",
       Object("params", "The WLAN",
              {Text("ssid", "Its name, 1 to 32 bytes", true),
               Text("password", "8 to 63 printable ASCII characters or 64 hex digits; none for an open WLAN", false),
               Bool("hidden", "A WLAN that does not send its name; false without", false)}),
       Object("result", "wifi of mowbite/host/status",
              {Text("state", "trying, connected or failed", true, {"trying", "connected", "failed"}),
               Text("ssid", "The WLAN", true), Nullable(Text("reason", "Why it failed, else null")),
               Nullable(Text("message", "English text for the log, else null")), Integer("t", "unix s", "When")}),
       kHostOffered},
      {"host.cellular_get", "mowbite_host",
       "The mobile connection: mode, state, network, signal, eSIM profile in use, data of the month and the job that "
       "runs. Event CELLULAR with the same object at each change of state, job, way of NTRIP, limit or reason",
       NoParams(), CellularStatus(), kModemOffered},
      {"host.cellular_set", "mowbite_host",
       "Changes what is given and answers like host.cellular_get. mode off (from the start) | always | no_wifi (on "
       "while no WLAN is connected); ntrip wifi | cellular | auto (from the start: over the modem after 10 s without "
       "corrections over WLAN, back after 5 min of good WLAN; holds the modem on unless mode is off); limit_mb: over "
       "it the data stop for the month, null for none (CELLULAR_LIMIT at 80 and 100 %); updates_cellular, live_cellular "
       "and roaming as in the status. Setting the mode clears a fault. INVALID for any other key",
       Object("params", "What changes",
              {CellularMode(false),
               Nullable(Text("apn",
                             "Up to 63 letters, digits, dots, dashes or underscores; \"\" or null: the one of the "
                             "profile",
                             false)),
               Nullable(Integer("limit_mb", "MB of the month from 1 to 10000000, null for none", false)),
               NtripWay(false),
               Bool("updates_cellular", "Updates may download over the modem", false),
               Bool("live_cellular", "The live picture may go over the modem", false),
               Bool("roaming", "The modem may use networks abroad", false)}),
       CellularStatus(), kModemOffered},
      {"host.cellular_restart", "mowbite_host",
       "Restarts the modem in the background (job restart); only at rest, else NOT_AT_REST; BUSY after too many "
       "restarts within an hour",
       NoParams(), Accepted(), kModemOffered},
      {"host.esim_list", "mowbite_host",
       "The eSIM profiles as last read; refresh reads them again in the background (job list). The full ICCID names "
       "a profile in the calls below",
       Object("params", "Whether to read again", {Bool("refresh", "Read them again; false without", false)}, false),
       Object("result", "The profiles",
              {Nullable(Text("eid",
                             "EID of the eUICC, 32 digits, for a provider that asks for it; null before the first "
                             "read. It names the device: never in a log")),
               Nullable(Rows("profiles", "null before the first read",
                             {Text("iccid", "18 to 20 digits", true), Nullable(Text("name", "Nickname or name")),
                              Nullable(Text("provider", "Name of the provider")),
                              Text("class", "operational, provisioning or test", true,
                                   {"operational", "provisioning", "test"}),
                              Bool("enabled", "The one in use"),
                              Bool("deletable", "false for the profile of the maker and the one in use")}))}),
       kModemOffered},
      {"host.esim_add", "mowbite_host",
       "Downloads a profile in the background (job add). The activation code is a secret: only in the box of a "
       "confirmation once the login has a password, never logged, shown or sent back; it is valid only once",
       Object("params", "The code",
              {Text("code", "Activation code, LPA:1$<server>$<matching id>", true),
               Text("confirmation",
                    "Confirmation code of the provider, 1 to 32 printable ASCII characters without spaces", false)}),
       Accepted(), kModemOffered},
      {"host.esim_enable", "mowbite_host",
       "Switches to that profile in the background (job enable), then the modem restarts; only at rest",
       Object("params", "The profile", {Text("iccid", "Of host.esim_list", true)}), Accepted(), kModemOffered},
      {"host.esim_disable", "mowbite_host", "Switches that profile off in the background (job disable); only at rest",
       Object("params", "The profile", {Text("iccid", "Of host.esim_list", true)}), Accepted(), kModemOffered},
      {"host.esim_delete", "mowbite_host",
       "Deletes a deletable profile in the background (job delete); only at rest. Gone for good: ask first",
       Object("params", "The profile", {Text("iccid", "Of host.esim_list", true)}), Accepted(), kModemOffered},
      {"host.esim_rename", "mowbite_host", "Gives a profile a nickname in the background (job rename)",
       Object("params", "The profile and its name",
              {Text("iccid", "Of host.esim_list", true),
               Text("name", "0 to 32 characters without control characters, not starting with -", true)}),
       Accepted(), kModemOffered},
      {"host.reboot", "mowbite_host",
       "Restarts the whole mower, not only MowBite OS (host.restart_os). Through the gate of host.usb_mode: a running "
       "MowBite OS idles without an emergency (EMERGENCY: release it first) and grants its hold, so wheels and blade "
       "stay off until it runs again; an update that has not begun its switch ends for it (result aborted), during a "
       "switch HOLD. BUSY names in state what the mower does, or INSTALL_TRIAL, BASE_TRIAL or KERNEL_TRIAL while the "
       "next start counts for the first installation, a base system or a kernel on trial; SCHEDULED_START names in at "
       "when the plan starts; FIRMWARE_LOCKED while the firmware of a board is not finished. The mower goes offline "
       "about 2 s after the answer and is back once boot_id in mowbite/host/status is another one; reboot_times there "
       "{expected_s, guide_after_s, battery_after_s} mean what times of update.status does. A mowing job stays, but "
       "the mower no longer goes on with it by itself after charging. A restart that fails gives the hold back and "
       "shows as reboot_failed {t (unix s), error} there until the next try",
       NoParams(), Object("result", "Answered before the restart", {Bool("rebooting", "Always true")}), kHostOffered},
      {"host.power_off", "mowbite_host",
       "Switches the whole mower off, its boards and motors too: only its button switches it on again, so say so first. "
       "Refused as host.reboot is, and with ON_DOCK on the charging contacts and NOT_RUNNING while MowBite OS, which "
       "alone tells the contacts, does not run. With leave_station it drives about 20 cm off them first and goes off "
       "there (leaving), refused as a drive is; from away that is announced. Switched on again there it has no heading "
       "and does not drive back by itself: once it runs, push it onto the contacts. The mower goes offline about 2 s "
       "after the answer, or after it left, and takes some seconds more to go off. Until it is on again it neither "
       "mows by its schedule nor charges nor tells an alarm; a mowing job stays, but the mower does not go on with it "
       "by itself. mowbite/host/status shows it as power_off {step (leaving, off), since (unix s)}, null without one. "
       "undocking.abort, STOP, an emergency or a restart of the host or the OS while it leaves drops it for good. One "
       "that fails gives the hold back and shows as power_off_failed {t (unix s), error, reason} there until the next "
       "try, the reason that of the drive, TIMEOUT or NOT_RUNNING, null where the switching off itself failed",
       Open(Object("params", "Optional; other keys are ignored",
                   {Bool("leave_station",
                         "On the contacts it drives off them first instead of ON_DOCK; false without it", false)})),
       Object("result", "Answered before it drives or goes off",
              {Bool("powering_off", "Always true"), Bool("leaving", "It drives off the station first"),
               Integer("announced_s", "s until it drives, only from away", false)}),
       kPowerOffOffered},
      {"host.usb_mode", "mowbite_host",
       "Tron only: restarts the mower into the USB mode of its loader, where the installer on a PC takes over (back "
       "to the vendor system, or writing again). Only through the gate of a switch without the charging contacts: "
       "a running MowBite OS idles without an emergency and grants its hold, so wheels and blade stay off. An update "
       "that has not begun its switch ends for it (result aborted); during a switch HOLD. UNSUPPORTED on other "
       "mowers. A restart that fails gives the hold back and shows as usb_mode_failed {t (unix s), error} in "
       "mowbite/host/status until the next try",
       NoParams(), Object("result", "Answered before the restart", {Bool("rebooting", "Always true")}), kHostOffered},
      {"host.kernel_probe", "mowbite_host",
       "Tron only: restarts the mower once into the kernel the installer wrote to recovery, through the gate of "
       "host.usb_mode; any later start comes from boot again. Its report comes in host.confirm_start of that start. "
       "INVALID while that kernel runs already, NO_TRIAL_KERNEL unless recovery carries it "
       "(/etc/mowbite/kernel-trial.json), UNSUPPORTED on other mowers, BUSY while a kernel of the app is selected "
       "or its update waits for its result (they share recovery). A restart that fails gives the hold back and "
       "shows as kernel_probe_failed {t (unix s), error} in mowbite/host/status until the next try. kernel {release, "
       "kind}, kernel_checks ({} under the kernel of the vendor) and features_off {feature: reason} (what the app "
       "leaves out, reason KERNEL_VENDOR) in mowbite/host/status tell the running kernel on a Tron, null, {} and {} "
       "elsewhere",
       NoParams(), Object("result", "Answered before the restart", {Bool("rebooting", "Always true")}), kHostOffered},
      {"host.ssh", "mowbite_host",
       "SSH of the owner, off from the start: on with a password of root, or off. A new password needs no old one; "
       "on without one keeps the last (NO_PASSWORD when root has none). The password is never sent back, logged or "
       "shown. root logs in with it from private networks only. Only with a login that has a password (LOGIN_OPEN "
       "without one, off goes always): the login turns SSH off when it comes on by itself or is turned off, and the "
       "password of root no longer holds then. ssh in mowbite/host/status shows the state, null where the host does "
       "not handle SSH (UNSUPPORTED); INVALID for a password out of range, FAILED when the system did not take it",
       Object("params", "On or off",
              {Bool("enabled", "true: on, false: off", true),
               Text("password", "8 to 128 characters without control characters; only with enabled true", false)}),
       Object("result", "ssh of mowbite/host/status",
              {Bool("enabled", "SSH is on"), Bool("password", "root has a password"),
               Nullable(Text("turned_off", "update: SSH was on and went off as the login came on; null otherwise and "
                                           "once host.ssh was called", false, {"update"}))}),
       kHostOffered},
      {"host.hotspot_get", "mowbite_host",
       "The repeater of the home WLAN: the mower sends the home WLAN on under its name and key on its second WLAN "
       "interface, devices there get their address from the router and are in the home WLAN in both directions. "
       "repeater in mowbite/host/status shows the same, null on a mower without one",
       NoParams(), RepeaterStatus(), kHotspotOffered},
      {"host.hotspot_set", "mowbite_host",
       "Switches the repeater and answers like host.hotspot_get. repeater needs the login with a password "
       "(LOGIN_OPEN); a login that is opened switches it off until the next call. The access point is up only while "
       "the mower is at rest (held with MOWING else). INVALID names the field in data.field",
       Object("params", "What changes", {Text("mode", "off or repeater", true, {"off", "repeater"})}),
       RepeaterStatus(), kHotspotOffered},
      {"host.remote_get", "mowbite_host",
       "The mower from away: a tunnel (Tailscale) into the network of the owner's account, off from the start. A "
       "device in that network reaches the app on port 80, the pictures of the cameras and the MQTT port of the "
       "answer, nothing else of the mower; there the methods with home_only are refused. mowbite/host/remote shows "
       "the same, retained",
       NoParams(), Object("result", "The way from away", RemoteFields()), kRemoteOffered},
      {"host.remote_set", "mowbite_host",
       "Switches it on or off; the sign-in stays. NO_TUN, NOT_IN_OS where the mower cannot do it. From away off ends "
       "the connection it came over",
       Object("params", "On or off", {Bool("enabled", "true: on, false: off", true)}),
       Object("result", "As host.remote_get", RemoteFields()), kRemoteOffered},
      {"host.remote_login", "mowbite_host",
       "Switches it on and answers with the page where the owner signs the mower in; takes up to 30 s. Whoever opens "
       "the page can take the mower into their network: it is only in this answer. null when it is signed in and its "
       "end is more than 30 days away; before that the page renews the sign-in. Until the "
       "owner is through with it (needs_login) a connection there is stays, a new one may fail; after 10 min without "
       "it the sign-in from before is back. NO_INTERNET when no page came, else as host.remote_set",
       NoParams(),
       Object("result", "As host.remote_get, and the page",
              [] {
                auto fields = RemoteFields();
                fields.push_back(Nullable(Text("url", "The page; null when there is nothing to do")));
                fields.back().pattern = "^https://login\\.tailscale\\.com/";
                return fields;
              }()),
       kRemoteOffered},
      {"host.remote_forget", "mowbite_host",
       "Signs the mower out, switches it off and deletes its key. Without the internet the account keeps the device "
       "until its owner deletes it there",
       NoParams(), Object("result", "As host.remote_get", RemoteFields()), kRemoteOffered},
      {"firmware.get", "mowbite_host",
       "Tron only: the firmware of the boards. mowbite/host/firmware shows the same, retained. UNSUPPORTED on other "
       "mowers, which do not have the topic either",
       NoParams(), Object("result", "The firmware", FirmwareFields()), kHostOffered},
      {"firmware.update", "mowbite_host",
       "Tron only: writes the offered firmware of one board, only with confirm. It waits for the gate of a kernel "
       "update (on the contacts, charging, 50 %), removes a MowBite OS kept to go back to that does not know the lock "
       "(api below 133), stops MowBite OS, writes for about a minute and starts it again; "
       "after the gate update.abort answers BUSY. Then the mower stays locked until the new firmware has proven "
       "itself: every board tells its version, the link is clean for 60 s, STOP was pressed and released once at the "
       "mower, and after rtk positions come instead of STOP; both where it was not clear which board was not whole. "
       "While it is locked every start is refused with FIRMWARE_LOCKED. Refused right away with "
       "FIRMWARE_CONFIRM_NEEDED, FIRMWARE_NEWEST, NO_FIRMWARE, BOARD_SILENT, FIRMWARE_LOCKED (another board comes "
       "first), OS_TOO_OLD, BASE_TOO_OLD (the base system brings a host that does not know the lock), BUSY or "
       "UNSUPPORTED",
       Object("params", "Which board",
              {Text("board", "As in boards of firmware.get", true, {"rtk", "chassis", "cutter"}),
               Bool("confirm", "true: the owner saw that the mower stands meanwhile and must not lose power", true)}),
       Object("result", "Answered before it starts; the rest comes in mowbite/host/firmware", {}), kHostOffered},
      {"firmware.stop_test", "mowbite_host",
       "Tron only: begins the test of a written firmware once more, after its time (3 min for STOP, 10 min for "
       "positions) ran out. FIRMWARE_LOCKED while a board is not whole: firmware.update has to write it again; "
       "FIRMWARE_NOT_LOCKED when no firmware waits for its test",
       NoParams(), Object("result", "Answered before the test", {}), kHostOffered},
  };
  return methods;
}

const std::vector<NotifyEvent>& NotifyEvents() {
  static const std::vector<NotifyEvent> events = {
      {"emergency", true, true, true}, {"alarm", true, true, true, 94}, {"dock_failed", true, true},
      {"undock_failed", true, true},   {"nav_error", true, true},   {"spinup", true, true},
      {"standstill", true, true},      {"refused", true, true},     {"done"},
      {"rain"},                        {"battery"},                 {"dark"},
      {"maintenance", false, true},    {"schedule_skipped"},        {"data_limit", false, true, false, 98}};
  return events;
}

const std::vector<ScheduleLogWord>& ScheduleLogWords() {
  static const std::vector<ScheduleLogWord> words = {
      {"skip_missed", "The time of the plan passed while the OS was off, the clock jumped or the plan waited", "", "",
       false, true},
      {"skip_offline", "The logic was silent through the minute of the plan", "", "", true, true},
      {"skip_clock", "The clock was not safe", "clock_reason of schedule.get", "", true, true},
      {"skip_paused", "The pause covers every area of the plan", "", "", true},
      {"skip_no_area", "No area of the plan is a mowing area of the map", "", "", true, true},
      {"skip_end", "The end of the plan came while it waited", "", ""},
      {"skip_emergency", "An emergency, its latch or the restart hold", "", "", true, true},
      {"skip_busy", "The mower was busy", "The state of robot_state or the phase of a start of the schedule", "", true},
      {"skip_not_docked", "The mower was not on the contacts", "", "", true, true},
      {"skip_rain", "The rain sensor was wet with skip_rain 1 or rain_mode not 0", "", "", true},
      {"skip_dark", "The sun was down for a plan without dark", "", "", true},
      {"skip_no_position", "No datum for the sun, for a plan without dark", "", "", true, true},
      {"waiting_battery", "The plan waits up to 2 h for min_battery", "Battery %", "", true},
      {"skip_battery", "The battery stayed below min_battery for 2 h", "Battery %", "", false, true},
      {"waiting_hold", "The plan waits up to 2 h for the end of a hold", "", "", true},
      {"skip_hold", "A hold stayed for 2 h", "", "", false, true},
      {"skip_gone", "The plan was removed while it waited", "", ""},
      {"weather_unknown", "No usable weather; the plan goes on", "forecast or cold", ""},
      {"skip_forecast", "Rain now or in the next forecast_hours", "", ""},
      {"skip_cold", "Colder than min_temp", "deg C", ""},
      {"unknown_area", "An area of the plan is not on the map; the run leaves it out", "The area id", ""},
      {"paused_area", "An area of the plan is paused; the run leaves it out", "The area id", ""},
      {"start_refused", "The logic refused the start", "The reason of MOWING_REFUSED", "Its value, or null"},
      {"start_canceled", "The announcement was canceled, or a stop at rest ended the wait of the plan (rpc)",
       "Its source: emergency, rpc, undocked or hold", ""},
      {"start_failed", "The start did not reach mowing",
       "storage, service, timeout, or the end of the run (UNDOCKING_FAILED, EMERGENCY, ...)", "", false, true},
      {"started", "The mower mows", "Battery %", ""},
      {"stopped_end", "Home at the end of the plan", "", ""},
      {"stopped_dark", "Home at sunset", "", ""},
      {"stopped_rain", "Home for rain", "", ""},
      {"stopped_paused", "The pause covered every area left of the run", "", ""},
  };
  return words;
}

const std::vector<std::string>& SirenTones() {
  static const std::vector<std::string> tones = {"siren", "two_tone", "beeps", "horn"};
  return tones;
}

const std::vector<std::string>& AlarmCodeButtons() {
  static const std::vector<std::string> buttons = {"home", "start", "power"};
  return buttons;
}

const std::vector<std::string>& LoginTones() {
  static const std::vector<std::string> tones = {"login-request", "login-opened", "login-refused", "login-closed"};
  return tones;
}

const std::vector<SoundSituation>& SoundSituations() {
  static const std::vector<SoundSituation> situations = {
      {"MOWING_START", "STATE MOWING, not after PAUSED"},
      {"MANUAL_MOWING_START", "STATE MANUAL_MOWING"},
      {"MOWING_COMPLETE", "JOB_COMPLETE"},
      {"DOCKING_START", "STATE DOCKING"},
      {"LOW_BATTERY", "BATTERY_LOW, or DOCKING for BATTERY_LOW or BATTERY_CRITICAL"},
      {"RAIN_DETECTED", "DOCKING for RAIN"},
      {"MOWING_PAUSED", "STATE PAUSED"},
      {"AREA_RECORDING_MODE", "STATE AREA_RECORDING"},
      {"DOCKING_FAILED", "DOCKING_FAILED"},
      {"CHARGING_START", "is_charging of robot_state turns true"},
      {"CHARGING_DONE", "battery_percentage reaches 0.99 while charging"},
      {"EMERGENCY", "An emergency begins without LIFT or LIFT_MULTIPLE"},
      {"LIFT_TRIGGERED", "An emergency with LIFT or LIFT_MULTIPLE begins, or one of them joins it"},
      {"SCHEDULE_START", "SCHEDULE_START, CONTINUE_START, REMOTE_START, DRIVE_ON_START or HOME_START "
                         "(then every 10 s): the mower drives in seconds"},
      {"BACKWARDS_START", "BACKWARDS_START: a path backwards of a strip begins in seconds"},
      {"SIREN", "ALARM taken with siren of alarm.settings: again and again for siren_seconds"},
  };
  return situations;
}

const std::vector<std::string>& AnnouncedCommands() {
  static const std::vector<std::string> commands = {"mowing.start", "mowing.continue", "mowing.abort", "docking.start",
                                                    "undocking.start"};
  return commands;
}

bool HomeOnly(const std::string& method) {
  static const std::set<std::string> methods = {
      "calibration.start", "docking.test",        "firmware.get",          "firmware.stop_test",
      "firmware.update",   "host.hotspot_set",    "host.ssh",
      "host.wifi_set",     "manual_mowing.alive", "manual_mowing.blade_on", "manual_mowing.start",
      "setup.answer",      "setup.keep",          "setup.platform.set",     "setup.ports.listen",
      "setup.reset",       "setup.skip",          "setup.start",            "undocking.start"};
  return methods.count(method) != 0;
}

bool TakesMark(const std::string& method) {
  static const std::set<std::string> methods = {
      "calibration.start", "docking.start", "docking.test", "emergency.reset", "manual_mowing.blade_on",
      "mowing.continue",   "mowing.start",  "setup.answer", "setup.start",     "undocking.start"};
  return methods.count(method) != 0;
}

const Method* FindMethod(const std::string& name) {
  for (const auto& entry : Methods()) {
    if (entry.name == name) return &entry;
  }
  return nullptr;
}

std::string NodeOf(const std::string& method) {
  if (const Method* entry = FindMethod(method)) return entry->node;
  if (method.rfind("system.", 0) == 0 && FindCommand(method)) return "mowbite_bridge";
  return FindCommand(method) ? "mowbite_logic" : "";
}

const std::vector<std::string>& ReadableTopics() {
  static const std::vector<std::string> topics = {
      "actions/json",           "capabilities/json",        "events/json",             "keep_out/json",
      "live/json",              "live/remote/json",
      "map/json",               "map_overlay/json",         "params/json",             "position/json",
      "robot_state/json",       "sensor_infos/json",        "sensors/#",               "setup/json",
      "version/json",           "mowbite/bridge/status",    "mowbite/hold",            "mowbite/host/firmware",
      "mowbite/host/remote",
      "mowbite/host/status",    "mowbite/update/status",    "mowbite/planner/progress", "mowbite/schedule/ready",
      "mowbite/sound/talk"};
  return topics;
}

const std::vector<SensorEntry>& Sensors() {
  static const std::vector<SensorEntry> sensors = {
      {"battery_voltage", "Battery Voltage", "V", false, "logic", "Voltage of the battery", "om_v_battery",
       "V Battery"},
      {"charge_voltage", "Charge Voltage (derived)", "V", false, "logic",
       "The charge voltage while on the contacts, else 0; derived, the board reports none", "om_v_charge",
       "V Charge (dock contact)"},
      {"charge_current", "Charge Current", "A", false, "logic", "Current into the battery", "om_charge_current",
       "Charge Current"},
      {"charge_state", "Charge State (derived)", "", true, "logic",
       "idle, charging or done, derived from contact, current and charge; under om_charge_state Not Charging, Fast "
       "Charge or Done",
       "om_charge_state", "Charge State (derived)"},
      {"blade_rpm", "Blade Speed", "rpm", false, "logic", "Speed of the blade motor", "om_mow_motor_rpm",
       "Mow Motor Revolutions"},
      {"blade_current", "Blade Current", "A", false, "logic", "Current of the blade motor", "om_mow_motor_current",
       "Mow Motor Current"},
      {"position_accuracy", "Position Accuracy", "m", false, "logic", "Expected error of the position",
       "om_gps_accuracy", "GPS Accuracy"},
      {"blade_temp", "Blade Motor Temp", "deg.C", false, "logic", "Temperature of the blade motor",
       "om_mow_motor_temp", "Mow Motor Temp"},
      {"drive_left_temp", "Left Drive Temp", "deg.C", false, "logic", "Temperature of the left motor board",
       "om_left_esc_temp", "Left ESC Temp"},
      {"drive_right_temp", "Right Drive Temp", "deg.C", false, "logic", "Temperature of the right motor board",
       "om_right_esc_temp", "Right ESC Temp"},
      {"battery_temp", "Battery Temp", "deg.C", false, "logic", "Temperature of the battery from its BMS"},
      {"cpu_percent", "CPU Usage", "%", false, "bridge",
       "How busy all CPU cores together were over the last 5 s, as cpu_percent of system.stats"},
      {"accel", "Acceleration", "g", false, "bridge",
       "How hard the mower is shaken: the highest amount of the raw acceleration of the IMU over all axes since the "
       "last value, once a second. With gravity, so 1 at rest; only on a mower whose IMU sends"},
      {"accel_peak", "Strongest Shock", "g", false, "bridge",
       "The highest accel of the running or else the last job. The same job goes on after a pause and after charging; "
       "a new one starts anew. Counts only while the mower drives for the job by itself (MOWING, UNDOCKING, DOCKING), "
       "not in PAUSED, in an emergency, by hand or carried, also not the second before it. No value before the first "
       "drive of a job since the start of MowBite OS"},
      {"os_correction_age", "RTK Correction Age", "s", false, "gnss", "Age of the last RTK correction"},
      {"os_ntrip_state", "NTRIP", "", true, "ntrip", "State of the connection to the caster"},
      {"os_obstacle_sight", "Obstacle Sight", "", true, "obstacles",
       "ok while the obstacle sensors see, else the reason of OBSTACLE_SIGHT why not, off with obstacle_mode off; "
       "STATUS_MISSING from the logic while obstacles/status does not come (OBSTACLE_STATUS_MISSING); only on a mower "
       "with obstacle sensors"},
  };
  return sensors;
}

const SensorEntry* FindSensor(const std::string& id) {
  for (const auto& sensor : Sensors()) {
    if (sensor.id == id) return &sensor;
  }
  return nullptr;
}

const SensorEntry* FindOpenMowerSensor(const std::string& openmower_id) {
  for (const auto& sensor : Sensors()) {
    if (!sensor.openmower_id.empty() && sensor.openmower_id == openmower_id) return &sensor;
  }
  return nullptr;
}

const std::vector<std::string>& ObstacleModes() {
  static const std::vector<std::string> modes = {"off", "show", "stop", "avoid"};
  return modes;
}

const std::vector<std::string>& ObstacleKinds() {
  static const std::vector<std::string> kinds = {"PERSON", "ANIMAL", "OBJECT", "UNKNOWN"};
  return kinds;
}

const std::vector<std::string>& ObstacleActions() {
  static const std::vector<std::string> actions = {"seen", "slowed", "would_stop", "stopped", "avoided"};
  return actions;
}

const std::vector<std::string>& ObstacleLabelClasses() {
  static const std::vector<std::string> classes = {
      "person", "dog",  "cat",  "hedgehog", "rabbit", "bird",      "other_animal", "ball",    "toy",     "hose",
      "tool",   "shoe", "bucket", "pot",    "furniture", "stone", "branch",       "molehill", "nothing", "other"};
  return classes;
}

int EffectiveObstacleMode(int setting, int mode_max) {
  return std::clamp(std::min({setting, mode_max, kObstacleModeBuilt}), 0, kObstacleModeBuilt);
}

const std::vector<std::string>& ObstacleSensitivities() {
  static const std::vector<std::string> levels = {"careful", "normal", "relaxed"};
  return levels;
}

std::string EffectiveObstacleSensitivity(int setting, const std::vector<std::string>& offered) {
  const auto& levels = ObstacleSensitivities();
  const std::string& normal = levels.at(kObstacleSensitivityNormal);
  if (setting < 0 || setting >= static_cast<int>(levels.size())) return normal;
  const std::string& level = levels[static_cast<size_t>(setting)];
  return std::find(offered.begin(), offered.end(), level) != offered.end() ? level : normal;
}

bool ObstacleLiving(const std::string& kind) {
  return kind == "PERSON" || kind == "ANIMAL";
}

int ObstacleActionRank(const std::string& action) {
  const auto& actions = ObstacleActions();
  const auto it = std::find(actions.begin(), actions.end(), action);
  return it == actions.end() ? -1 : static_cast<int>(it - actions.begin());
}

const std::vector<SettingEntry>& LogicSettings() {
  // Bounds of MowBite OS beyond MowerLogic.cfg: max_position_accuracy at most 0.3 m, gps_timeout at least 1 s,
  // docking_approach_distance and undock_distance 0.5 to 2 m, docking_retry_count at most 5.
  static const std::vector<SettingEntry> settings = {
      {"rain_mode", true, 0, 3, 1, "",
       "What rain does: 0 nothing, the mower starts and mows in the rain; 1 and 2 no start, and from mowing home and "
       "on with the job once it was dry for rain_delay_minutes (auto_continue); 3 no start, home and there it stays"},
      {"rain_delay_minutes", true, 30, 1440, 30, "min",
       "How long the rain sensor has to be dry before the mower goes on by itself (auto_continue)"},
      {"rain_check_seconds", true, 20, 300, 20, "s", "How long rain has to last to count"},
      {"automatic_mode", true, 0, 2, 0, "",
       "No effect on MowBite OS, kept for clients of OpenMower: only the schedule starts the mower by itself"},
      {"gps_timeout", false, 1.0, 60.0, 10.0, "s", "Without a position this long the mower stops"},
      {"max_position_accuracy", false, 0.01, 0.3, 0.1, "m", "Worst expected error of the position to mow"},
      {"gps_wait_time", false, 0.0, 60.0, 10.0, "s", "How long the position has to be good again to go on"},
      {"docking_approach_distance", false, 0.5, 2.0, 1.5, "m", "Distance of the point in front of the station"},
      {"docking_distance", false, 0.0, 100.0, 2.0, "m", "No effect on MowBite OS, kept for clients of OpenMower"},
      {"docking_retry_count", true, 0, 5, 4, "", "Tries of docking after the first"},
      {"docking_learning", true, 0, 1, 1, "",
       "Whether docking by the position learns where the station really is and where its contacts begin, within "
       "fixed limits (docking.learned); 0 leaves what was learned unused, the history goes on"},
      {"undock_distance", false, 0.5, 2.0, 2.0, "m", "How far the mower backs off the station"},
      {"motor_hot_temperature", false, 20.0, 150.0, 70.0, "deg.C", "The blade motor is too hot from here"},
      {"motor_cold_temperature", false, 20.0, 150.0, 40.0, "deg.C",
       "The blade motor may run again below this; below motor_hot_temperature"},
      {"auto_continue", true, 0, 1, 1, "",
       "Whether the mower goes on with an open job by itself after going home for the battery, rain or heat: until the "
       "end of its plan, without one by day only until sunset, never after an emergency, a restart or a command that "
       "sent it home (waiting of robot_state). No effect while the schedule is not available: schedule.get says why, "
       "platform_off as long as the setup with its dock test is open"},
      {"dock_at_sunset", true, 0, 1, 1, "", "Whether a run started by hand goes home at sunset"},
      {"standby", true, 0, 1, 0, "",
       "Whether the cameras of the mower rest and its clocks go down once it only stood for 10 min and nobody sent a "
       "command, used a button or STOP, watched a camera or had an app open (rpc.ping). It wakes within a few seconds, "
       "always before it drives. Schedule, updates and theft alarm go on. No effect without standby of system.info"},
      {"mow_height_mm", true, 0, 150, 0, "mm",
       "Cutting height, a change at once also while the blade runs, within blade_height of system.info; 0 = that of "
       "the platform"},
      {"journal_enabled", true, 0, 1, 1, "",
       "Whether the OS keeps a journal of its processes for incidents; a change counts from the next start"},
      {"obstacle_mode", true, 0, 3, 3, "",
       "What obstacles the sensors see do: off; show them in the list and on the map without any effect on driving; "
       "stop: the mower stands with the blade off while one is in the way; avoid: as stop, but an object that stands "
       "3 s is driven around within its area with the blade on, a person or animal never. Above mode_max of "
       "vision.obstacles.list it acts as that",
       ObstacleModes()},
      {"obstacle_sensitivity", true, 0, 2, kObstacleSensitivityNormal, "",
       "How readily the sensors report an object: careful reports more and earlier, relaxed less. A person or an "
       "animal is always reported as with normal. A level that is not among sensitivities of vision.obstacles.list "
       "acts as normal",
       ObstacleSensitivities()},
      {"obstacle_photos", true, 0, 1, 1, "",
       "Whether a new entry of the obstacles gets a photo of the whole image, kept on the mower only"},
      {"emergency_photos", true, 0, 1, 1, "",
       "Whether the mower keeps a photo of the camera it moved towards from just before each emergency, on the mower "
       "only (EMERGENCY_PHOTO); obstacle_photos_people holds for it as well. 0 deletes every one kept"},
      {"obstacle_photos_people", true, 0, 1, 0, "",
       "Whether a photo may show persons: with 0 an image in which the sensor saw a person, also a second before or "
       "after it on the same camera, is not kept, nor one around which the camera did not see; photos kept stay"},
  };
  return settings;
}

std::optional<double> FitSetting(const std::string& name, double value) {
  if (!std::isfinite(value)) return std::nullopt;
  for (const auto& setting : LogicSettings()) {
    if (setting.name == name) return std::clamp(setting.integer ? std::round(value) : value, setting.min, setting.max);
  }
  return std::nullopt;
}

const std::vector<std::string>& BladeSizeIds() {
  static const std::vector<std::string> ids = {"small", "large"};
  return ids;
}

const std::vector<std::string>& WheelSetIds() {
  static const std::vector<std::string> ids = {"old", "new"};
  return ids;
}

const std::vector<std::string>& CalibrationKeys() {
  static const std::vector<std::string> keys = [] {
    std::vector<std::string> out;
    for (const auto& key : GeometryKeys()) {
      if (key.calibrated) out.push_back(key.name);
    }
    return out;
  }();
  return keys;
}

bool AppliedTo(const Json& applied, const Json& result) {
  if (!applied.is_object() || !result.is_object()) return false;
  const auto id = result.find("id");
  const auto of = applied.find("result_id");
  return id != result.end() && id->is_string() && of != applied.end() && *of == *id;
}

bool CalibrationTaken(const Json& result, const Json& geometry_params) {
  if (!result.is_object() || result.value("status", "") != "done" || !geometry_params.is_object()) return false;
  const auto applied = geometry_params.find("calibration_applied");
  if (applied == geometry_params.end() || !AppliedTo(*applied, result)) return false;
  const auto values = applied->find("values");
  if (values == applied->end() || !values->is_object()) return false;
  // A value the platform cannot measure (skipped, as the distance between the wheels without ticks) is not asked for.
  const auto skipped = [&](const std::string& key) {
    const auto list = result.find("values");
    if (list == result.end() || !list->is_array()) return false;
    return std::any_of(list->begin(), list->end(), [&](const Json& value) {
      return value.is_object() && value.value("key", Json()) == key && value.value("skipped", false) == true;
    });
  };
  return std::all_of(CalibrationKeys().begin(), CalibrationKeys().end(), [&](const std::string& key) {
    if (skipped(key)) return true;
    const auto now = geometry_params.find(key);
    const auto then = values->find(key);
    return now != geometry_params.end() && then != values->end() && now->is_number() && then->is_number() &&
           std::abs(now->get<double>() - then->get<double>()) <= 1e-9;
  });
}

const std::vector<GeometryEntry>& GeometryKeys() {
  // Ranges are against slips of the pen (cm for m, a wrong sign), not against the platform's values: a measured body
  // may be smaller than the one of the platform's file. The calibration drive sets track, the antenna, ticks_per_m and
  // the mounting of the IMU, which may differ from the platform's by 5 degrees at most.
  static const std::vector<GeometryEntry> keys = {
      {"robot_width", false, true, 0.1, 1.5, "m", false, "Width of the body"},
      {"robot_front", false, true, 0.0, 1.5, "m", false, "Front of the body ahead of the drive axle (base_link)"},
      {"robot_rear", false, true, 0.0, 1.5, "m", false, "Rear of the body behind the drive axle"},
      {"robot_outline", true, true, 0.0, 0.0, "m", false,
       "Outline of the body as points [x, y] from the drive axle, each at most 1.5 m away; [] for the rectangle of "
       "robot_width, robot_front and robot_rear, which also counts once one of them differs from its default and no "
       "outline is stored"},
      {"mower_width", false, true, 0.05, 1.5, "m", false, "Width the blade cuts"},
      {"blade_ahead", false, true, -1.5, 1.5, "m", false, "Centre of the blade ahead of the drive axle"},
      {"blade_offset", false, true, -0.75, 0.75, "m", false, "Centre of the blade left of the middle"},
      {"antenna_x", false, true, -0.6, 0.6, "m", false, "GNSS antenna ahead of the drive axle", false, true},
      {"antenna_y", false, true, -0.3, 0.3, "m", false, "GNSS antenna left of the middle", false, true},
      {"track", false, true, 0.15, 0.8, "m", false, "Distance between the wheels", false, true},
      {"wheel_radius", false, false, 0.02, 0.5, "m", false, "Radius of the drive wheels", false,
       false, true},
      {"wheel_width", false, false, 0.01, 0.3, "m", false,
       "Width of the tread of the drive wheels; the body has to cover the wheels from above", false, false, true},
      {"dock_contact_x", false, false, -1.5, 1.5, "m", false,
       "Charging contacts ahead of the drive axle: above 0 the mower docks forwards, below 0 backwards, 0 for none",
       false, false, true},
      {"dock_footprint", true, false, 0.0, 0.0, "m", false,
       "Footprint of the docking station as points [x, y] in base_link of the docked mower (x to its front, y left), "
       "each at most 1.5 m away; [] for a box behind the charging contacts"},
      {"ticks_per_m", false, true, 100.0, 10000.0, "1/m", false, "Wheel ticks per metre", false, true},
      {"imu_roll", false, true, -0.087, 0.087, "rad", true, "Roll of the IMU against the platform's value",
       false, true},
      {"imu_pitch", false, true, -0.087, 0.087, "rad", true, "Pitch of the IMU against the platform's value",
       false, true},
      {"robot_shape", false, false, 0.0, 0.0, "m", false,
       "How the mower looks from above, for the app to draw: parts {id, kind, points [x, y], closed} in the order to "
       "draw them, at most " +
           std::to_string(kShapeMaxParts) + " parts, " + std::to_string(kShapeMaxPartPoints) + " points a part and " +
           std::to_string(kShapeMaxPoints) +
           " in all; kind as x-setup.shape_kinds; [] for a platform without one. Shown only: robot_outline stays "
           "the body the mower drives and plans with",
       true},
  };
  return keys;
}

const EventEntry* FindEvent(const std::string& type) {
  static const std::map<std::string, const EventEntry*> index = [] {
    std::map<std::string, const EventEntry*> out;
    for (const auto& event : Events()) out[event.type] = &event;
    return out;
  }();
  const auto found = index.find(type);
  return found == index.end() ? nullptr : found->second;
}

const EventEntry* FindReasonGroup(const std::string& type) {
  if (const EventEntry* event = FindEvent(type)) return event;
  for (const auto& group : Refusals()) {
    if (group.type == type) return &group;
  }
  return nullptr;
}

const Command* FindCommand(const std::string& name) {
  for (const auto& command : Commands()) {
    if (command.name == name) return &command;
  }
  return nullptr;
}

std::vector<Field> CellularFields() {
  return {CellularMode(true),
          Text("state", "off, searching, registered, data or fault", true,
               {"off", "searching", "registered", "data", "fault"}),
          Nullable(Text("message", "English text of the fault or the last step, else null")),
          Nullable(Text("reason",
                        "Why the modem cannot run on this mower, a reason of CELLULAR_HELD, also while mode is off; "
                        "else null",
                        false)),
          Nullable(Text("operator", "Network the modem is on")), Nullable(Text("tech", "GSM, UMTS, LTE or 5G")),
          Object("signal", "null without a measurement",
                 {Nullable(Number("rssi", "dBm", "")), Nullable(Number("rsrp", "dBm", "")),
                  Nullable(Number("rsrq", "dB", ""))}),
          Nullable(Text("apn", "Set by the owner, null: the one of the profile")),
          Nullable(Object("profile", "The eSIM profile in use",
                          {Nullable(Text("name", "Its name")), Text("iccid_tail", "Last 4 digits of its ICCID")})),
          Bool("esim_ready", "An operational profile of the owner is on"),
          Bool("route", "Data go over the modem now: its connection is up and the default route goes through it"),
          Bool("updates_cellular", "Updates may download over the modem; false (from the start): they wait for WLAN"),
          Bool("live_cellular",
               "The live picture may go over the modem (camera.stream, else reason CELLULAR); false from the start. "
               "A taken mower (ALARM) shows it anyway"),
          Bool("roaming", "The modem may use networks abroad; false from the start"),
          NtripWay(true),
          Nullable(Text("ntrip_via", "The way the corrections take now, wifi or cellular")),
          Object("usage", "Data of the month",
                 {Text("month", "YYYY-MM"), Integer("rx", "Bytes received"), Integer("tx", "Bytes sent"),
                  Nullable(Integer("limit_mb", "MB of the month, null for none")),
                  Bool("over", "Over the limit: data stop until the next month")}),
          Nullable(Object("job", "The last job: add, enable, disable, delete, rename or restart",
                          {Text("op", "What it does"),
                           Text("state", "running, done or failed", true, {"running", "done", "failed"}),
                           Nullable(Text("message", "English text, never a code")),
                           Nullable(Text("reason",
                                         "Why it failed, a reason of UPDATE_REFUSED with its texts; null unless failed",
                                         false,
                                         {"NOT_AT_REST", "BUSY", "MODEM_FAILED", "ESIM_FAILED", "NOT_FOUND",
                                          "PROTECTED", "UNSUPPORTED", "INVALID", "FAILED"}))})),
          Integer("restarts_last_hour", "Restarts of the modem within the last hour")};
}

std::string ActionId(const Command& command, const CommandAction& action) {
  return action.variant.empty() ? command.name : command.name + ":" + action.variant;
}

namespace {

// The command of an own action id and its action; both null for an id without one.
std::pair<const Command*, const CommandAction*> FindAction(const std::string& id) {
  const Command* command = FindCommand(id.substr(0, id.find(':')));
  if (!command) return {nullptr, nullptr};
  for (const auto& entry : command->actions) {
    if (ActionId(*command, entry) == id) return {command, &entry};
  }
  return {nullptr, nullptr};
}

}  // namespace

const Command* CommandOfAction(const std::string& id, Json* params) {
  const auto [command, action] = FindAction(id);
  if (action && params) *params = action->params;
  return command;
}

std::string OwnActionId(const std::string& openmower_action) {
  for (const auto& command : Commands()) {
    for (const auto& entry : command.actions) {
      if (entry.action == openmower_action) return ActionId(command, entry);
    }
  }
  return "";
}

std::string OpenMowerActionId(const std::string& id) {
  const CommandAction* action = FindAction(id).second;
  return action ? action->action : "";
}

bool ReasonFits(const ReasonEntry& reason, const std::string& code, const Json& details) {
  if (reason.code != code) return false;
  for (const auto& [key, value] : reason.when.items()) {
    if (!details.is_object() || !details.contains(key) || details[key] != value) return false;
  }
  return true;
}

const ReasonEntry* FindReason(const std::string& event, const std::string& code, const Json& details) {
  const EventEntry* entry = FindReasonGroup(event);
  if (!entry) return nullptr;
  for (const auto& reason : entry->reasons) {
    if (ReasonFits(reason, code, details)) return &reason;
  }
  return nullptr;
}

Rating RateReason(const std::string& event, const std::string& code, const Json& details) {
  if (const ReasonEntry* reason = FindReason(event, code, details)) {
    return {reason->severity.c_str(), reason->resume.c_str()};
  }
  const EventEntry* entry = FindReasonGroup(event);
  if (!entry) return {"warning", "user"};
  return {entry->other_severity.c_str(), entry->other_resume.c_str()};
}

const std::string& ReasonClass(const std::string& event, const std::string& code) {
  static const std::string symptom = kSymptom;
  const ReasonEntry* reason = FindReason(event, code);
  return reason ? reason->cls : symptom;
}

const EmergencyBit* EmergencyReasonBit(int bits) {
  const EmergencyBit* found = nullptr;
  for (const auto& bit : EmergencyBits()) {
    if ((static_cast<uint32_t>(bits) & (1u << bit.bit)) == 0) continue;
    if (bit.cls == kCause) return &bit;
    if (!found || found->name == "LATCH") found = &bit;
  }
  return found;
}

std::vector<std::string> EmergencyNameList(int bits) {
  const uint32_t set = static_cast<uint32_t>(bits);
  uint32_t named = 0;
  std::vector<std::string> names;
  for (const auto& bit : EmergencyBits()) {
    named |= 1u << bit.bit;
    if ((set & (1u << bit.bit)) != 0) names.push_back(bit.name);
  }
  if ((set & ~named) != 0) names.push_back(kUnknownEmergency);
  return names;
}

std::string EmergencyNames(int bits) {
  std::string names;
  for (const auto& name : EmergencyNameList(bits)) names += (names.empty() ? "" : ", ") + name;
  return names;
}

}  // namespace mowbite_api
