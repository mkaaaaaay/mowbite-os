#ifndef MOWBITE_BRIDGE_APP_JSON_H
#define MOWBITE_BRIDGE_APP_JSON_H

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mowbite_bridge/json_rpc.h"

namespace mowbite_bridge {

// The texts the app reads on MQTT, in the field order it knows.

struct Teleop {
  double vx = 0.0;
  double vz = 0.0;
};

// teleop is a BSON document with the numbers vx and vz; anything else, or more than 1 kB, gives nothing.
std::optional<Teleop> ReadTeleop(std::string_view payload);

// A piece of a path of the plan left out (RobotState.msg).
struct LeftOutView {
  long long path = 0;
  long long first = 0;
  long long last = 0;
  bool retry = true;
};

// What the mower waits for to go on by itself (RobotState.msg); from 0: not known yet.
struct WaitingView {
  std::string what;
  long long since = 0;
  long long from = 0;
  long long until = 0;
};

// The mower drives in left s without anyone at it (RobotState.msg).
struct AnnouncedView {
  std::string by;
  std::string command;
  long long left = 0;
};

struct RobotStateView {
  double battery_percentage = 0.0;
  double gps_percentage = 0.0;
  std::string current_state;
  std::string current_sub_state;
  long long current_area = -1;
  long long current_path = -1;
  long long current_path_index = -1;
  std::vector<LeftOutView> left_out;
  long long retry_index = -1;
  long long task_index = -1;
  long long task_count = -1;
  std::string pause_reason;
  std::string pause_kind;
  std::optional<WaitingView> waiting;
  std::optional<AnnouncedView> announced;
  bool starting = false;
  bool emergency = false;
  long long emergency_reason = 0;
  bool emergency_home_only = false;
  std::string rear_watch = "none";
  std::string standby = "awake";
  // Empty without one.
  std::string waking_for;
  // Given by the bridge (marks.h), which keeps latch_count with it; latch_count itself is not in the text.
  std::string mark;
  uint32_t latch_count = 0;
  bool is_charging = false;
  bool rain_detected = false;
  bool hardware = false;
  // Unknown counts as turning.
  bool blade_running = true;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double pos_accuracy = 0.0;
  double heading_accuracy = 0.0;
  bool heading_valid = false;
};

// robot_state/json: switches as 0/1, current_action_progress always 0.0.
std::string RobotStateText(const RobotStateView& state);

struct PoseAttributes {
  std::string job_id;
  std::string session_id;
  bool blades = false;
};

// position/json.
std::string PositionText(double x, double y, double heading, const PoseAttributes& attributes);

// What a sensor value means; distances count as unknown for the app.
enum class Meaning { kUnknown, kVoltage, kCurrent, kTemperature, kRevolutions };

const char* MeaningName(Meaning meaning);

struct SensorDescription {
  std::string id;
  // The own id of the sensor; empty: the id.
  std::string key;
  std::string name;
  bool is_text = false;
  Meaning meaning = Meaning::kUnknown;
  std::string unit;
  // A range needs both ends.
  std::optional<double> min;
  std::optional<double> max;
  std::optional<double> critical_low;
  std::optional<double> critical_high;
};

// One entry of sensor_infos/json.
Json SensorInfo(const SensorDescription& sensor);

// sensor_infos/json: the entries sorted by id.
std::string SensorInfosText(const std::map<std::string, SensorDescription>& sensors);

// sensors/<id>/data of a number: six decimals.
std::string SensorNumberText(double value);

struct SensorReading {
  Json value;  // number or text
  double stamp = 0.0;
};

// sensors.list: sensor_infos/json entries with value and stamp; params {"ids": [...]} select by id or key, other
// shapes throw.
Json SensorList(const std::map<std::string, SensorDescription>& sensors,
                const std::map<std::string, SensorReading>& readings, const Json& params);

struct ActionItem {
  std::string id;
  std::string name;
  bool enabled = false;
  std::string reason = "";
};

// actions/json: the groups sorted by prefix, each in its order, as "<prefix>/<id>", the id alone in a group
// without a prefix; reason only on an action that is off and has one.
std::string ActionsText(const std::map<std::string, std::vector<ActionItem>>& groups);

// capabilities/json, indented by two spaces.
std::string CapabilitiesText();

// version/json; an empty version is "UNKNOWN VERSION".
std::string VersionText(const std::string& version);

// system.info; stop_release and blade_height are null where the platform offers no release with STOP or no height,
// update_path where it is empty; names openmower or own; data_rollback the note of the last way back of the data or
// null; setup_wifi_gesture as SetupWifiGesture gives it; board as Board gives it; setting_notices as SettingNotices
// gives them; map_frame_open as FrameOpenCount; standby of hw/capabilities.
Json SystemInfo(const std::string& version, const std::string& platform, int mqtt_version,
                const Json& stop_release = Json(), const Json& blade_height = Json(),
                const std::string& update_path = "", bool openmower_names = true, const Json& data_rollback = Json(),
                const Json& setup_wifi_gesture = Json(), const Json& board = Json(),
                const Json& setting_notices = Json::array(), int map_frame_open = 0, bool standby = false);

// How many areas and docking stations of map/json have frame_open; 0 for a text that is no map.
int FrameOpenCount(std::string_view map);

// setting_notices of system.info from logic/setting_notices: empty for a text that is no array.
Json SettingNotices(std::string_view text);

// setup_wifi_gesture of system.info from that of mowbite/host/status: null unless all fields are there and plausible.
Json SetupWifiGesture(const Json& from_host);

// The note data_store.py leaves after a way back (data_rollback.json) for system.info: its fields of the catalog, null
// for no text; a text that is no object counts as a note with confirm, as the logic takes it.
Json DataRollbackInfo(const std::optional<std::string>& text);

// stop_release of system.info from the times of hw/capabilities: null without a free time.
Json StopRelease(double free_s, double hold_s, double max_hold_s);

// board of system.info from hw/capabilities: null without a type, variant null where the driver names none.
Json Board(const std::string& type, const std::string& variant);

// blade_height of system.info from hw/capabilities: null without blade_height_control.
Json BladeHeight(bool control, int min_mm, int max_mm, int default_mm);

// The schema of data_dir this image writes, from data_schema.json of the package (the start of the stack reads the same
// file).
int DataSchema();

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_APP_JSON_H
