// The params of the methods and the settings of the logic at the node: the parameter files, what params.set saved,
// mower_logic.json and params/json, and what robot.geometry.set saved.
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>

#include "logic_node.h"

namespace mowbite_logic {
namespace {

constexpr size_t kMaxGeometryBytes = 1 << 20;

}  // namespace

// The parameter files, then what params.set saved. A file that cannot be read stays as it is, the parameter files
// hold.
void LogicNode::LoadLogicParams() {
  json base = json::object();
  base["max_position_accuracy"] = get_parameter("max_position_accuracy").as_double();
  base["gps_wait_time"] = get_parameter("gps_wait_time").as_double();
  base["gps_timeout"] = declare_parameter("gps_timeout", 10.0);
  base["undock_distance"] = get_parameter("undock_distance").as_double();
  base["docking_approach_distance"] = get_parameter("docking_approach_distance").as_double();
  base["docking_retry_count"] = get_parameter("docking_retry_count").as_int();
  logic_params_ = LogicParams(base);
  std::optional<std::string> saved;
  if (!data_dir_.empty()) logic_params_path_ = data_dir_ + "/params/mower_logic.json";
  if (logic_params_path_.empty()) {
    RCLCPP_WARN(get_logger(), "No data_dir: what params.set changes is gone after a restart");
  } else if (std::ifstream in(logic_params_path_); in) {
    std::stringstream text;
    text << in.rdbuf();
    if (logic_params_.Load(text.str())) {
      RCLCPP_INFO(get_logger(), "Settings from %s", logic_params_path_.c_str());
      saved = text.str();
    } else {
      RCLCPP_ERROR(get_logger(), "%s is not valid, the settings of the parameter files hold",
                   logic_params_path_.c_str());
    }
  }
  RestoreNewDefaults(saved);
  ApplyLogicParams();
}

// What of the settings of params.set the core uses. Called with the mutex held, or before the node runs.
void LogicNode::ApplyLogicParams() {
  core_.Call<&LogicCore::SetGpsSettings>(logic_params_.Get("max_position_accuracy"), logic_params_.Get("gps_wait_time"),
                                         logic_params_.Get("gps_timeout"));
  core_.Call<&LogicCore::SetUndockDistance>(logic_params_.Get("undock_distance"));
  core_.Call<&LogicCore::SetDockingSettings>(logic_params_.Get("docking_approach_distance"),
                                             static_cast<int>(logic_params_.Get("docking_retry_count")));
  core_.Call<&LogicCore::SetDockingLearning>(logic_params_.Get("docking_learning") != 0);
  core_.Call<&LogicCore::SetHomeSettings>(
      static_cast<int>(logic_params_.Get("rain_mode")), logic_params_.Get("rain_check_seconds"),
      logic_params_.Get("motor_hot_temperature"), logic_params_.Get("motor_cold_temperature"));
  core_.Call<&LogicCore::SetSunsetSettings>(logic_params_.Get("dock_at_sunset") != 0);
  core_.Call<&LogicCore::SetStandby>(logic_params_.Get("standby") != 0);
  core_.Call<&LogicCore::SetContinueSettings>(logic_params_.Get("auto_continue") != 0,
                                              logic_params_.Get("rain_delay_minutes") * 60);
  ApplyObstacleModeLocked();
  TellObstacleSensitivityLocked();
  TellRainWithoutSensor();
}

// rain_mode other than 0 does nothing on a platform without a rain sensor: told once, again after it was 0.
void LogicNode::TellRainWithoutSensor() {
  const int mode = static_cast<int>(logic_params_.Get("rain_mode"));
  if (mode == 0 || !rain_sensor_ || *rain_sensor_) {
    rain_told_ = false;
    return;
  }
  if (rain_told_) return;
  rain_told_ = true;
  // The default is no mistake of the user, another value was chosen.
  constexpr char kText[] = "rain_mode %d has no effect: this platform has no rain sensor (hw/capabilities)";
  if (mode == static_cast<int>(LogicParams().Get("rain_mode"))) {
    RCLCPP_INFO(get_logger(), kText, mode);
  } else {
    RCLCPP_WARN(get_logger(), kText, mode);
  }
}

// wait: true once the file is written, else it is queued for the writer and goes again when that fails.
bool LogicNode::SaveLogicParams(const LogicParams& params, bool wait, std::string& error) {
  if (logic_params_path_.empty()) return true;
  if (!wait && writer_) {
    writer_->Submit(logic_params_path_, params.Text());
    return true;
  }
  // Not before an older text that is still queued.
  if (writer_ && writer_->WaitFor(logic_params_path_, std::chrono::milliseconds(kWriterStuckMs)) ==
                     mowbite_hold::FileWriter::Wait::kTimeout) {
    error = "the last write has not ended within " + std::to_string(kWriterStuckMs) + " ms";
    return false;
  }
  if (!mowbite_hold::WriteFileSafely(logic_params_path_, params.Text(), &error)) return false;
  logic_params_failed_ = false;
  return true;
}

void LogicNode::PublishLogicParams() {
  LogicParams params;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    params = logic_params_;
  }
  std_msgs::msg::String msg;
  msg.data = json{{"node", kLogicParamsNode}, {"params", params.Values()}}.dump();
  logic_params_pub_->publish(msg);
  mowbite_msgs::msg::GpsLimits limits;
  limits.max_position_accuracy = params.Get("max_position_accuracy");
  limits.gps_timeout = params.Get("gps_timeout");
  gps_limits_pub_->publish(limits);
}

// Which new defaults this mower took before, and the notices the user has not confirmed. Without data_dir none is due:
// the parameter files hold after every start.
void LogicNode::RestoreNewDefaults(const std::optional<std::string>& settings) {
  if (data_dir_.empty()) return;
  new_defaults_path_ = data_dir_ + "/" + NewDefaults::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read =
      mowbite_hold::ReadSmallFile(new_defaults_path_, NewDefaults::kMaxBytes, &text, &error);
  std::optional<std::string> kept;
  if (read == mowbite_hold::FileRead::kText) kept = text;
  if (read != mowbite_hold::FileRead::kMissing && read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s: the settings stay as saved", new_defaults_path_.c_str(),
                 error.empty() ? "" : (": " + error).c_str());
    kept = "";
  }
  new_defaults_ = NewDefaults(settings, kept);
  new_defaults_saved_ = new_defaults_.Text();
}

// The new defaults this mower has not taken, at rest and outside a hold like params.set, once the map told its areas
// and the bridge listens, so that the event reaches the history. Called every second, without the mutex.
void LogicNode::TakeNewDefaults() {
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (new_defaults_path_.empty() || !map_areas_ || !core_.View().Idle() || core_.View().Held()) return;
    // Only where the driver of this mower can avoid.
    if (obstacle_mode_max_ >= kObstacleModeDefault.now) changed = TakeNewDefaultLocked(kObstacleModeDefault);
    // Told once it has an effect; without an area there is nobody to tell.
    if (core_.View().ScheduleReleased() || *map_areas_ == 0) {
      changed = TakeNewDefaultLocked(kAutoContinueDefault) || changed;
    }
  }
  if (changed) PublishLogicParams();
}

// Saves the setting first: a new default counts as taken only once it holds. The user of a mower without an area has
// not used it yet and gets no notice. True when a setting changed.
bool LogicNode::TakeNewDefaultLocked(const NewDefault& entry) {
  const auto step = new_defaults_.Due(entry);
  if (!step || !BridgeListens()) return false;
  if (step->save) {
    json value = json::object();
    value[std::string(kLogicParamsNode) + "/" + entry.setting] = entry.now;
    LogicParams changed = logic_params_;
    std::string error;
    if (!changed.Set(json{{"params", value}}).ok || !SaveLogicParams(changed, true, error)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 60000, "The new default of %s is not saved: %s", entry.setting,
                            error.c_str());
      return false;
    }
    logic_params_ = std::move(changed);
    ApplyLogicParams();
  }
  json notice;
  if (step->changed && *map_areas_ > 0) {
    notice = json{{"setting", entry.setting}, {"value", logic_params_.Values()[entry.setting]}};
    if (!step->before.is_null()) notice["before"] = step->before;
    notice["reason"] = entry.reason;
    notice["t"] = clock_ok_ ? json(static_cast<int64_t>(rclcpp::Clock(RCL_SYSTEM_TIME).now().seconds())) : json();
    core_.Call<&LogicCore::TellSetting>(notice, false);
  }
  new_defaults_.Take(entry, notice);
  RCLCPP_INFO(get_logger(), "The new default of %s (%g) is taken: %g holds", entry.setting, entry.now,
              logic_params_.Get(entry.setting));
  return step->save;
}

// logic/setting_notices and new_defaults.json follow the notices and what was taken; a write that failed is queued
// again, that of the settings too. Without the mutex.
void LogicNode::SaveNewDefaultsIfChanged() {
  std_msgs::msg::String msg;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string error;
    if (logic_params_failed_.exchange(false)) SaveLogicParams(logic_params_, false, error);
    msg.data = new_defaults_.notices().dump();
    text = new_defaults_.Text();
  }
  if (msg.data != notices_published_) {
    notices_published_ = msg.data;
    notices_pub_->publish(msg);
  }
  if (new_defaults_path_.empty() || !writer_) return;
  if (text == new_defaults_saved_ && !new_defaults_failed_.exchange(false)) return;
  new_defaults_saved_ = text;
  writer_->Submit(new_defaults_path_, std::move(text));
}

void LogicNode::OnSettingsNoticeConfirm(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!ReadMethodParams(request, &params)) return;
  json notice;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    notice = new_defaults_.Confirm(params.value("setting", ""), params.value("reason", ""));
    if (notice.is_object()) core_.Call<&LogicCore::TellSetting>(notice, true);
  }
  Step();
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = json{{"removed", notice.is_object()}}.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

// The dimensions of the platform (geometry.yaml of its package); the entries of the user follow.
Geometry LogicNode::FactoryGeometry() {
  json factory = json::object();
  for (const auto& key : GeometryKeys()) {
    if (key.type == GeometryType::kNumber) factory[key.name] = GeometryNumber(*this, key.name);
  }
  // The points of a parameter x0, y0, x1, y1, ...
  const auto points_of = [this](const std::string& name) {
    const std::vector<double> flat = declare_parameter(name, std::vector<double>());
    if (flat.size() % 2 != 0) throw std::invalid_argument(name + " needs pairs of x and y");
    json points = json::array();
    for (size_t i = 0; i < flat.size(); i += 2) points.push_back(json::array({flat[i], flat[i + 1]}));
    return points;
  };
  // Another mower with the board of the platform has neither its outline nor its looks.
  const bool same_body = declare_parameter("platform_body", true);
  // The outline of the body and the footprint of the station, if the platform has them.
  json outline = points_of("geometry.robot_outline");
  if (same_body && !outline.empty()) factory["robot_outline"] = std::move(outline);
  json footprint = points_of("geometry.dock_footprint");
  if (!footprint.empty()) factory["dock_footprint"] = std::move(footprint);
  // How the mower looks from above, for the app: the parts in their order, each with kind, points and closed.
  json shape = json::array();
  for (const std::string& id : declare_parameter("geometry.robot_shape.parts", std::vector<std::string>())) {
    const std::string name = "geometry.robot_shape." + id;
    shape.push_back({{"id", id},
                     {"kind", declare_parameter(name + ".kind", std::string())},
                     {"points", points_of(name + ".points")},
                     {"closed", declare_parameter(name + ".closed", true)}});
  }
  if (same_body && !shape.empty()) factory["robot_shape"] = std::move(shape);
  // The calibrated keys the calibration drive leaves as the platform has them.
  const auto fixed = declare_parameter(std::string("geometry.") + kCalibrationFixed, std::vector<std::string>());
  if (!fixed.empty()) factory[kCalibrationFixed] = fixed;
  // The keys of the platform the user may set on it.
  const auto settable = declare_parameter(std::string("geometry.") + kSettable, std::vector<std::string>());
  if (!settable.empty()) factory[kSettable] = settable;
  // The blade discs the mower comes with.
  for (const auto& id : mowbite_api::BladeSizeIds()) {
    const double width = declare_parameter("geometry.blade_sizes." + id, 0.0);
    if (width > 0) factory["blade_sizes"][id] = width;
  }
  // The sets of wheels the mower is sold with.
  const auto wheels = declare_parameter(std::string("geometry.") + kWheelSets, std::vector<std::string>());
  if (!wheels.empty()) factory[kWheelSets] = wheels;
  const std::string platform = declare_parameter("geometry.platform", std::string());
  if (platform.empty()) throw std::invalid_argument("platform is missing in the geometry file of the platform");
  return Geometry(platform, factory);
}

std::string LogicNode::GeometryPath() const {
  return data_dir_.empty() ? "" : data_dir_ + "/geometry.json";
}

// What robot.geometry.set saved. A file that cannot be read stays as it is, the dimensions of the platform hold.
void LogicNode::LoadGeometryEntries() {
  const std::string path = GeometryPath();
  if (path.empty()) {
    RCLCPP_WARN(get_logger(), "No data_dir: what robot.geometry.set changes is gone after a restart");
    return;
  }
  std::string text;
  std::string why;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(path, kMaxGeometryBytes, &text, &why);
  if (read == mowbite_hold::FileRead::kMissing) return;
  if (read == mowbite_hold::FileRead::kTooLarge) why = "it is too large";
  if (read == mowbite_hold::FileRead::kText && geometry_.Load(text, &why)) {
    RCLCPP_INFO(get_logger(), "Dimensions of the mower from %s (version %d)", path.c_str(), geometry_.version());
    if (!why.empty()) RCLCPP_WARN(get_logger(), "Left out of %s: %s", path.c_str(), why.c_str());
    if (const auto blade = geometry_.BladeOutside()) {
      RCLCPP_WARN(get_logger(), "%s: robot.geometry.set changes blade and body only once the blade lies on it",
                  blade->message.c_str());
    }
  } else {
    RCLCPP_ERROR(get_logger(), "%s cannot be used (%s), the dimensions of the platform hold", path.c_str(),
                 why.c_str());
    core_.Call<&LogicCore::SetGeometryLost>(why.empty() ? "it cannot be read" : why);
  }
}

// The params of a method of the catalog, checked against it; false after the -32602 with the field at fault.
bool LogicNode::ReadMethodParams(const mowbite_msgs::msg::RpcRequest& request, json* params) {
  *params = request.params.empty() ? json::object() : json::parse(request.params, nullptr, false);
  std::string field;
  const std::string invalid =
      params->is_discarded() ? "The parameters are not valid JSON"
                             : mowbite_api::CheckParams(*mowbite_api::FindMethod(request.method), *params, &field);
  if (invalid.empty()) return true;
  PublishRpcError(request.id, mowbite_msgs::msg::RpcError::ERROR_INVALID_PARAMS, invalid,
                  json{{"field", field}}.dump());
  return false;
}

}  // namespace mowbite_logic
