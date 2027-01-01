#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <iterator>
#include <map>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/clock_status.hpp>
#include <mowbite_msgs/msg/firmware_measure.hpp>
#include <mowbite_msgs/msg/gnss_fix.hpp>
#include <mowbite_msgs/msg/gnss_quality.hpp>
#include <mowbite_msgs/srv/set_datum.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/hardware_inputs.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/link_stats.hpp>
#include <mowbite_msgs/msg/map_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/ntrip_status.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/setup_motion.hpp>
#include <mowbite_msgs/srv/end_driver.hpp>
#include <mowbite_msgs/srv/set_emergency.hpp>
#include <mowbite_msgs/srv/silence_driver.hpp>
#include <mutex>
#include <optional>
#include <std_msgs/msg/bool.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <set>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_api/setup.h"
#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/rpc_reply.h"
#include "mowbite_hold/file_io.h"
#include "mowbite_hold/file_writer.h"
#include "mowbite_hold/firmware.h"
#include "mowbite_hold/lock.h"
#include "mowbite_hold/restart.h"
#include "mowbite_map/sha256.h"
#include "mowbite_ntrip/ntrip_protocol.h"
#include "mowbite_serial/ports.h"
#include "mowbite_setup/layer.h"
#include "mowbite_setup/ports.h"
#include "mowbite_setup/program.h"
#include "mowbite_setup/steps.h"
#include "mowbite_watch/attach.h"
#include "mowbite_watch/tick_gap.h"
#include "program_util.h"

namespace mowbite_setup {

namespace {

using mowbite_msgs::msg::HardwareStatus;
using mowbite_msgs::msg::RpcError;
using mowbite_msgs::srv::EndDriver;
using mowbite_msgs::srv::SetEmergency;
using mowbite_msgs::srv::SilenceDriver;

constexpr const char* kTopic = "setup/json";
constexpr const char* kRefused = "SETUP_REFUSED";
constexpr const char* kGeometryNode = "/mowbite_geometry";
// setup/json goes out again this often without a change (s), for a bridge that came later.
constexpr double kRepeat = 30.0;
// A write that failed is tried again this often (s); the lock of autonomous driving sooner.
constexpr double kWriteRetry = 5.0;
constexpr double kLockRetry = 1.0;
// The firmware hold is looked at this often (s).
constexpr double kFirmwarePoll = 0.25;
// Correction data counts as arriving with a frame this young (s).
constexpr double kFrameAge = 10.0;
// In data_dir: the setup program asked for a restart of the OS; the launch ends when it sees it (stack.py).
constexpr const char* kRestartFile = "setup_restart.json";
// The step list of the stage of the choice: the step platform alone.
constexpr char kChoiceSteps[] =
    R"({"catalog": 1, "steps": [{"id": "platform", "stage": "device", "check": "platform", "symbol": "board"}]})";
// In data_dir: the start noted the last end of the driver there (stack.py), read this often (s).
constexpr const char* kDriverExitFile = "driver_exit.json";
constexpr double kRestartsEvery = 1.0;
// A note older than its stable_s and this (s): the driver ran long enough since, the start counts anew.
constexpr double kStableMargin = 5.0;
// setup/motion goes out this often while a step moves the wheels (s); setup/cmd_vel with every tick.
constexpr double kMotionPeriod = 0.25;
// setup/firmware_measure while a step with firmware runs (s): 10 Hz, the 0.5 s the driver holds it bridges a late tick.
constexpr double kMeasurePeriod = 0.1;

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double WallSeconds() {
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

struct Image {
  std::string bytes;
  std::string sha256;
};

}  // namespace

// The setup program of the platform: answers setup.*, keeps <data_dir>/setup.json, sends the state retained on
// setup/json and the events SETUP_STEP and SETUP. What it asks of the mower: the release of an emergency a part of
// its own brought (Program::OwnLatch), over the checks of the safety filter; a restart of the OS for a step that
// changed a setting of the driver, with the mower in IDLE (Program::TakeRestart); and in a step that moves the
// wheels of the mower jacked up, setup/motion and commands on setup/cmd_vel, which the logic passes only in SETUP and
// mowbite_safety caps, and hw/silence or hw/end of the driver.
class SetupNode : public rclcpp::Node {
 public:
  ~SetupNode() override {
    listen_stop_ = true;
    if (listen_thread_.joinable()) listen_thread_.join();
  }

  explicit SetupNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_setup", mowbite_component::StartupOnly(options)) {
    data_dir_ = declare_parameter("data_dir", std::string());
    const std::string platform = declare_parameter("platform", std::string());
    const std::string steps = declare_parameter("steps", std::string());
    const std::string image_dir = declare_parameter("image_dir", std::string());
    layer_path_ = declare_parameter("layer", std::string());
    const std::string shadowed = declare_parameter("shadowed", std::string());
    const std::string layer_started = declare_parameter("layer_started", std::string());
    const std::string restarts = declare_parameter("driver_restarts", std::string("0"));
    driver_restarts_ = std::atoi(restarts.c_str());
    // The mowers of the image, the one the OS runs as (empty: the stage of the choice) and whether it is fixed.
    json platforms = json::parse(declare_parameter("platforms", std::string("[]")), nullptr, false);
    if (!platforms.is_array()) platforms = json::array();
    LoadPlatformImages(&platforms);
    chosen_ = declare_parameter("chosen", std::string());
    const bool fixed = declare_parameter("fixed", std::string("false")) == "true";
    // MOWBITE_HARDWARE as the start took it: false, the drivers of the platform did not start.
    const bool drivers_on = declare_parameter("hardware", std::string("true")) != "false";
    // The ports the nodes of the platform use ({path: node}), whether setup.ports lists those of /sys (off in the
    // simulation) and paths listed besides.
    const json drivers = json::parse(declare_parameter("driver_ports", std::string("{}")), nullptr, false);
    if (drivers.is_object()) {
      for (const auto& [path, node] : drivers.items()) {
        if (node.is_string()) driver_ports_[CanonicalPort(path)] = node.get<std::string>();
      }
    }
    ports_scan_ = declare_parameter("ports_scan", true);
    // The file kept by hand can offer the measurement of firmware for listed firmware too; it writes nothing then.
    const bool force = declare_parameter(mowbite_api::kFirmwareMeasureForce, false);
    const json extra = json::parse(declare_parameter("ports_extra", std::string("[]")), nullptr, false);
    if (extra.is_array()) {
      for (const auto& path : extra) {
        if (path.is_string()) ports_extra_.push_back(path.get<std::string>());
      }
    }

    response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
    error_pub_ = create_publisher<RpcError>("bridge/rpc/error", 100);
    methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);

    mowbite_msgs::msg::RpcMethods methods;
    methods.node_id = "mowbite_setup";
    choice_ = platform.empty() && steps.empty() && !data_dir_.empty();
    if (choice_) {
      // The stage of the choice: the step platform alone, nothing else runs.
      program_.emplace(*ParseSteps(json::parse(kChoiceSteps), nullptr), "");
      program_->SetPlatforms(platforms, "", false);
      LoadLock();
      for (const auto& method : mowbite_api::Methods()) {
        if (method.node == methods.node_id) methods.methods.push_back(method.name);
      }
    } else if (steps.empty()) {
      RCLCPP_INFO(get_logger(), "The platform has no step list: setup.* is not offered");
    } else if (data_dir_.empty()) {
      // Without a place for the lock a failed safety check could not close it.
      RCLCPP_WARN(get_logger(), "No data_dir: setup.* is not offered");
    } else {
      std::string why;
      const std::optional<StepList> list = ParseSteps(json::parse(steps, nullptr, false), &why);
      if (!list) {
        RCLCPP_ERROR(get_logger(), "The step list of the platform is not valid, setup.* is not offered: %s",
                     why.c_str());
      } else {
        LoadImages(*list, image_dir);
        program_.emplace(*list, platform);
        program_->SetPlatforms(platforms, chosen_, fixed);
        program_->SetDrivers(drivers_on);
        program_->SetMeasureForce(force);
        program_->SetSoftware(declare_parameter("software_version", std::string()));
        LoadRecord();
        LoadLock();
        LoadLayer(shadowed, layer_started);
        LoadDriving(declare_parameter("driving", std::string("{}")));
        for (const auto& method : mowbite_api::Methods()) {
          if (method.node == methods.node_id) methods.methods.push_back(method.name);
        }
      }
    }
    methods_pub_->publish(methods);
    watch_ = mowbite_watch::Attach(*this);
    if (!program_) return;
    writer_ = std::make_unique<mowbite_hold::FileWriter>(
        [](const std::string& path, const std::string& text, std::string* error) {
          return mowbite_hold::WriteFileSafely(path, text, error);
        },
        [this](const mowbite_hold::FileWriter::Done& done) {
          if (!done.ok) RCLCPP_ERROR(get_logger(), "Cannot write %s: %s", done.path.c_str(), done.error.c_str());
        });
    if (!data_dir_.empty()) {
      firmware_watch_ =
          std::make_unique<mowbite_hold::FirmwareHoldWatch>(data_dir_ + "/" + mowbite_hold::kFirmwareHoldFile);
      program_->SetFirmwareHold(firmware_watch_->Poll());
    }

    hw_sub_ = create_subscription<HardwareStatus>("hw/status", 10, [this](HardwareStatus::ConstSharedPtr msg,
                                                                          const rclcpp::MessageInfo& info) {
      Hardware hardware;
      hardware.emergency_reason = msg->emergency_reason;
      hardware.latch_count = msg->latch_count;
      hardware.telemetry_ok = msg->telemetry_ok;
      hardware.stop = msg->stop;
      hardware.lift = msg->lift;
      hardware.bumper = msg->bumper;
      hardware.bumper_left = msg->bumper_left;
      hardware.bumper_right = msg->bumper_right;
      hardware.dock_contact = msg->dock_contact;
      hardware.hold = msg->hold;
      hardware.battery = msg->battery_source != HardwareStatus::BATTERY_SOURCE_NONE;
      hardware.battery_percentage = msg->battery_percentage;
      if (!msg->blade_motor.ok) hardware.motors_down.push_back("blade");
      hardware.blade_ok = msg->blade_motor.ok;
      hardware.blade_rpm = msg->blade_motor.rpm;
      if (!msg->left_motor.ok) hardware.motors_down.push_back("left");
      if (!msg->right_motor.ok) hardware.motors_down.push_back("right");
      hardware.link_errors = msg->link_errors;
      const double stamp = rclcpp::Time(msg->stamp).seconds();
      hardware.stamp = stamp > 0 ? stamp : -1;
      const auto& gid = info.get_rmw_message_info().publisher_gid.data;
      hardware.source.assign(std::begin(gid), std::end(gid));
      std::lock_guard<std::mutex> lock(mutex_);
      program_->OnHardware(hardware, MonotonicSeconds());
    });
    inputs_sub_ = create_subscription<mowbite_msgs::msg::HardwareInputs>(
        "hw/inputs", LatchedQos(1), [this](mowbite_msgs::msg::HardwareInputs::ConstSharedPtr msg) {
          std::vector<Line> lines;
          lines.reserve(msg->inputs.size());
          for (const auto& input : msg->inputs) {
            Line line;
            line.name = input.name;
            line.role = input.role;
            line.reason = input.reason;
            line.active = input.active;
            line.assigned = input.assigned;
            line.held = input.held;
            line.active_high = input.active_high;
            line.delay_ms = input.delay_ms;
            lines.push_back(std::move(line));
          }
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnInputs(lines, msg->learning, rclcpp::Time(msg->stamp).seconds());
        });
    release_client_ = create_client<SetEmergency>("safety/release_emergency");
    caps_sub_ = create_subscription<mowbite_msgs::msg::HardwareCapabilities>(
        "hw/capabilities", LatchedQos(1), [this](mowbite_msgs::msg::HardwareCapabilities::ConstSharedPtr msg) {
          Capabilities capabilities;
          for (const auto& entry : msg->firmware) capabilities.firmware.emplace_back(entry.key, entry.value);
          capabilities.safety_measurement_date = msg->safety_measurement_date;
          capabilities.max_linear_speed = msg->max_linear_speed;
          capabilities.silence_max_s = msg->silence_max_s;
          capabilities.driver_end = msg->driver_end;
          capabilities.blade_allowed = msg->blade_allowed;
          capabilities.blade_lease_max_s = msg->blade_lease_max_s;
          capabilities.failsafe_without_host_s = msg->failsafe_without_host_s;
          capabilities.silence_last_setpoint_max_s = msg->silence_last_setpoint_max_s;
          capabilities.firmware_source = msg->firmware_source;
          capabilities.device_hash = msg->device_hash;
          capabilities.board = msg->board;
          capabilities.board_variant = msg->board_variant;
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnCapabilities(capabilities);
          state_due_ = true;
        });
    imu_in_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
          const ImuSample sample{msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z,
                                 msg->angular_velocity.z};
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnImu(sample, MonotonicSeconds());
        });
    wheels_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "hw/wheel_odom", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          const double v = msg->twist.linear.x;
          const double turn = msg->twist.angular.z * track_ / 2;
          const double stamp = rclcpp::Time(msg->header.stamp).seconds();
          program_->OnWheels(v - turn, v + turn, MonotonicSeconds(), stamp > 0 ? stamp : -1);
        });
    link_sub_ = create_subscription<mowbite_msgs::msg::LinkStats>(
        "hw/link_stats", 10, [this](mowbite_msgs::msg::LinkStats::ConstSharedPtr msg) {
          LinkCounts counts;
          counts.stamp = rclcpp::Time(msg->stamp).seconds();
          counts.checksum_errors = msg->checksum_errors;
          counts.length_errors = msg->length_errors;
          counts.unknown_frames = msg->unknown_frames;
          for (size_t i = 0; i < msg->modules.size() && i < msg->frames.size(); ++i) {
            counts.frames[msg->modules[i]] = msg->frames[i];
          }
          for (size_t i = 0; i < msg->unknown_ids.size() && i < msg->unknown_counts.size(); ++i) {
            counts.unknown[msg->unknown_ids[i]] = msg->unknown_counts[i];
          }
          counts.clear_seq = msg->clear_seq;
          counts.clear_stamp = rclcpp::Time(msg->clear_stamp).seconds();
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnLinkStats(counts, MonotonicSeconds());
        });
    measure_pub_ = create_publisher<mowbite_msgs::msg::FirmwareMeasure>("setup/firmware_measure", 10);
    schedule_ready_pub_ = create_publisher<std_msgs::msg::Bool>("setup/schedule_ready", LatchedQos(1));
    lock_unwritten_pub_ = create_publisher<std_msgs::msg::Bool>(mowbite_hold::kLockUnwrittenTopic, LatchedQos(1));
    PublishLockUnwritten(false);
    motion_pub_ = create_publisher<mowbite_msgs::msg::SetupMotion>("setup/motion", 10);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("setup/cmd_vel", 10);
    silence_client_ = create_client<SilenceDriver>("hw/silence");
    end_client_ = create_client<EndDriver>("hw/end");
    gnss_sub_ = create_subscription<mowbite_msgs::msg::GnssFix>(
        "gps/absolute_pose", 10, [this](mowbite_msgs::msg::GnssFix::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnFix(msg->solution, msg->accuracy, msg->x, msg->y, MonotonicSeconds());
        });
    gnss_firmware_sub_ = create_subscription<std_msgs::msg::String>(
        "gps/board_firmware", LatchedQos(1), [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnBoardFirmware("rtk", msg->data);
        });
    quality_sub_ = create_subscription<mowbite_msgs::msg::GnssQuality>(
        "gps/quality", 10, [this](mowbite_msgs::msg::GnssQuality::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnQuality(msg->solution, msg->accuracy, msg->latitude, msg->longitude, msg->height,
                              MonotonicSeconds());
        });
    datum_client_ = create_client<mowbite_msgs::srv::SetDatum>("map/set_datum");
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](mowbite_msgs::msg::RobotState::ConstSharedPtr msg) {
          // Driving by hand and calibrating are IDLE with a sub state: the program takes IDLE as standing.
          std::string state = mowbite_hold::SessionState(msg->current_state, msg->current_sub_state);
          const bool held = (msg->emergency_reason & util::RestartHoldBit()) != 0;
          std::lock_guard<std::mutex> lock(mutex_);
          if (world_.state == state && world_.restart_held == held) return;
          world_.state = std::move(state);
          world_.restart_held = held;
          program_->OnWorld(world_);
          state_due_ = true;
        });
    map_sub_ = create_subscription<mowbite_msgs::msg::MapStatus>(
        "map/status", LatchedQos(1), [this](mowbite_msgs::msg::MapStatus::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          world_.areas = static_cast<int>(msg->areas);
          world_.docking_stations = static_cast<int>(msg->docking_stations);
          world_.mowing_allowed = msg->mowing_allowed;
          program_->OnWorld(world_);
        });
    ntrip_sub_ = create_subscription<mowbite_msgs::msg::NtripStatus>(
        "gnss/ntrip_status", 10, [this](mowbite_msgs::msg::NtripStatus::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          world_.ntrip = msg->state == "connected" && msg->frames > 0 && msg->last_frame_age >= 0 &&
                         msg->last_frame_age < kFrameAge;
          program_->OnWorld(world_);
        });
    // The date a summary writes needs a safe wall clock.
    clock_sub_ = create_subscription<mowbite_msgs::msg::ClockStatus>(
        "time/clock", LatchedQos(1), [this](mowbite_msgs::msg::ClockStatus::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          program_->OnClock(msg->ok, msg->reason);
        });
    params_sub_ = create_subscription<std_msgs::msg::String>(
        "bridge/params", LatchedQos(50), [this](std_msgs::msg::String::ConstSharedPtr msg) { OnParams(msg->data); });
    updated_sub_ = create_subscription<std_msgs::msg::Bool>(
        "host/updated", LatchedQos(1), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          world_.updated = msg->data;
          program_->OnWorld(world_);
        });
    calibration_sub_ = create_subscription<std_msgs::msg::String>(
        "calibration/result", LatchedQos(1), [this](std_msgs::msg::String::ConstSharedPtr msg) {
          const json parsed = json::parse(msg->data, nullptr, false);
          std::lock_guard<std::mutex> lock(mutex_);
          calibration_result_ = parsed.is_object() ? parsed : json();
          world_.calibration = mowbite_api::CalibrationTaken(calibration_result_, geometry_params_);
          program_->OnWorld(world_);
        });
    request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
        "bridge/rpc/request", 100, [this](mowbite_msgs::msg::RpcRequest::ConstSharedPtr msg) { OnRequest(*msg); });
    tick_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { OnTick(); });
    // A platform with a dock marker needs the camera that measures it (hw/dock_marker) before the station counts.
    const bool marker = declare_parameter("marker_range", 0.0) > 0;
    world_.dock_camera = !marker;
    if (marker) {
      camera_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
        const bool there = count_publishers("hw/dock_marker") > 0;
        if (world_.dock_camera == there) return;
        world_.dock_camera = there;
        program_->OnWorld(world_);
      });
    }
    if (choice_) {
      // Without the logic in the stage of the choice robot_state comes from here: SETUP, PLATFORM, no hardware.
      robot_state_pub_ = create_publisher<mowbite_msgs::msg::RobotState>("bridge/robot_state", 10);
      choice_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
        mowbite_msgs::msg::RobotState state;
        state.current_state = "SETUP";
        state.current_sub_state = "PLATFORM";
        state.hardware = false;
        state.current_area = -1;
        state.current_path = -1;
        state.current_path_index = -1;
        state.task_index = -1;
        state.task_count = -1;
        robot_state_pub_->publish(state);
      });
    }
  }

 private:
  std::string RecordPath() const { return data_dir_ + "/setup.json"; }

  // The images the steps name, from the folder of the platform; one that is missing or breaks the rules is left out.
  void LoadImages(const StepList& list, const std::string& folder) {
    for (const std::string& name : list.Images()) AddImage(folder, name, name);
  }

  // Reads file of folder as the image name; false and a log line when it is missing or breaks the rules.
  bool AddImage(const std::string& folder, const std::string& file, const std::string& name) {
    std::string bytes;
    const std::string wrong = LoadImage(folder, file, &bytes);
    if (!wrong.empty()) {
      RCLCPP_ERROR(get_logger(), "The image %s/%s is not used: %s", folder.c_str(), file.c_str(), wrong.c_str());
      return false;
    }
    images_[name] = {bytes, mowbite_map::Sha256Hex(bytes)};
    image_infos_[name] = {images_[name].sha256, static_cast<int>(bytes.size())};
    return true;
  }

  // The drawing of each mower (mower.svg in its image_dir) as image mower-<name>.svg; one that breaks the rules is
  // left out.
  void LoadPlatformImages(json* platforms) {
    for (json& platform : *platforms) {
      if (!platform.is_object()) continue;
      const std::string folder = platform.value("image_dir", "");
      platform.erase("image_dir");
      const std::string name = "mower-" + platform.value("name", "") + ".svg";
      if (!folder.empty() && AddImage(folder, "mower.svg", name)) platform["image"] = name;
    }
  }

  void LoadRecord() {
    std::string text, error;
    const auto read = mowbite_hold::ReadSmallFile(RecordPath(), 4 * 1024 * 1024, &text, &error);
    if (read == mowbite_hold::FileRead::kMissing) return;
    std::string why = error;
    if (read != mowbite_hold::FileRead::kText || !program_->Load(text, WallSeconds(), &why)) {
      RCLCPP_ERROR(get_logger(), "%s is not used, the program starts anew: %s", RecordPath().c_str(), why.c_str());
    }
  }

  std::string LockPath() const { return data_dir_ + "/" + mowbite_hold::kSafetyLockFile; }

  // The lock as the last start left it; one that cannot be read closes with a reset.
  void LoadLock() {
    std::string text, error;
    const auto read = mowbite_hold::ReadSmallFile(LockPath(), 1024 * 1024, &text, &error);
    // Without a file the lock is open, unless setup.json tells of a failed safety step it never got to.
    if (read == mowbite_hold::FileRead::kMissing) {
      program_->LoadLock(std::nullopt, WallSeconds());
      return;
    }
    if (read != mowbite_hold::FileRead::kText) text.clear();
    program_->LoadLock(text, WallSeconds());
    if (!mowbite_hold::ParseSafetyLock(text)) {
      RCLCPP_ERROR(get_logger(), "%s cannot be read (%s): the lock stays closed until a summary passes",
                   LockPath().c_str(), error.empty() ? "not a lock" : error.c_str());
    }
  }

  // Writes or removes the lock; a failure keeps it due and blocks every change. Called with the mutex held.
  void WriteLock(double now) {
    if (!program_->lock_writable() && now - lock_tried_ < kLockRetry) return;
    const auto text = program_->TakeLock();
    if (!text) return;
    std::string error;
    const bool written = text->empty() ? mowbite_hold::RemoveFileSynced(LockPath(), &error)
                                       : mowbite_hold::WriteFileAtomic(LockPath(), *text, &error);
    const bool before = program_->lock_writable();
    if (!written && before) RCLCPP_ERROR(get_logger(), "Cannot write %s: %s", LockPath().c_str(), error.c_str());
    if (written && !before) RCLCPP_INFO(get_logger(), "%s is written again", LockPath().c_str());
    lock_tried_ = now;
    program_->LockWritten(written);
    if (written != before) {
      state_due_ = true;
      PublishLockUnwritten(!written);
    }
  }

  // The readers of the lock hold it closed while one that is due cannot be written.
  void PublishLockUnwritten(bool unwritten) {
    std_msgs::msg::Bool msg;
    msg.data = unwritten;
    lock_unwritten_pub_->publish(msg);
  }

  // The parameter file the program wrote for this mower, and what the file kept by hand overrules of it
  // (<node>.<parameter>, with commas, from the start). started: {text} of the file as the launch read it; after a crash
  // the container loads again with what the launch had then.
  void LoadLayer(const std::string& shadowed, const std::string& started) {
    if (layer_path_.empty()) return;
    Layer layer;
    std::string text, error;
    const auto read = mowbite_hold::ReadSmallFile(layer_path_, 1024 * 1024, &text, &error);
    if (read == mowbite_hold::FileRead::kText) {
      if (!layer.Parse(text, &error)) {
        RCLCPP_ERROR(get_logger(), "%s is not as the setup program writes it (%s): its values are left out of the "
                                   "next one",
                     layer_path_.c_str(), error.c_str());
      }
    } else if (read != mowbite_hold::FileRead::kMissing) {
      RCLCPP_ERROR(get_logger(), "%s cannot be read: %s", layer_path_.c_str(), error.c_str());
    }
    std::set<std::string> names;
    for (size_t begin = 0; begin < shadowed.size();) {
      const size_t end = std::min(shadowed.find(',', begin), shadowed.size());
      if (end > begin) names.insert(shadowed.substr(begin, end - begin));
      begin = end + 1;
    }
    std::optional<Layer> at_start;
    const json told = json::parse(started, nullptr, false);
    if (told.is_object() && told.contains("text") && told["text"].is_string()) {
      at_start.emplace();
      at_start->Parse(told["text"].get<std::string>(), &error);
    }
    program_->SetLayer(std::move(layer), std::move(names), at_start);
  }

  // {id: {platform, now, by_hand}} of driving_values, from the start.
  void LoadDriving(const std::string& text) {
    const json parsed = json::parse(text, nullptr, false);
    if (!parsed.is_object()) return;
    std::map<std::string, Program::DrivingValue> driving;
    for (const auto& [id, value] : parsed.items()) {
      if (!value.is_object() || !value.contains("platform") || !value["platform"].is_number() ||
          !value.contains("now") || !value["now"].is_number()) {
        continue;
      }
      driving[id] = {value["platform"].get<double>(), value["now"].get<double>(),
                     value.contains("by_hand") && value["by_hand"] == json(true)};
    }
    program_->SetDriving(std::move(driving));
  }

  void OnParams(const std::string& text) {
    const json parsed = json::parse(text, nullptr, false);
    if (!parsed.is_object() || !parsed.contains("node") || parsed["node"] != kGeometryNode) return;
    if (!parsed.contains("params")) return;
    const json& params = parsed["params"];
    if (!params.is_object()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    geometry_params_ = params;
    world_.calibration = mowbite_api::CalibrationTaken(calibration_result_, geometry_params_);
    world_.wheel_set = params.contains("wheel_set") && params["wheel_set"].is_string();
    if (params.contains("track") && params["track"].is_number()) {
      track_ = params["track"].get<double>();
      program_->SetTrack(track_);
    }
    if (params.contains("confirmed") && params["confirmed"].is_array()) {
      world_.at_platform.clear();
      for (const auto& key : params.value("at_platform", json::array())) {
        if (key.is_string()) world_.at_platform.insert(key.get<std::string>());
      }
      world_.confirmed.clear();
      for (const auto& key : params["confirmed"]) {
        if (key.is_string()) world_.confirmed.insert(key.get<std::string>());
      }
    }
    program_->OnWorld(world_);
  }

  // Called with the mutex held.
  json State(double now) const { return program_->State(now, image_infos_); }

  // Hands the record to the writer thread, so no fsync stops the tick of a motion (G34). Called with the mutex held.
  void Save(double now) {
    writer_->Submit(RecordPath(), program_->Text());
    save_pending_ = true;
    write_tried_ = now;
  }

  std::string ProofPath() const { return data_dir_ + "/" + mowbite_hold::kFirmwareProofFile; }

  // The firmware hold and the file of its proof. Called with the mutex held.
  void PollFirmwareHold(double now) {
    if (!firmware_watch_ || now - firmware_polled_ < kFirmwarePoll) return;
    firmware_polled_ = now;
    program_->SetFirmwareHold(firmware_watch_->Poll());
    if (proof_pending_) {
      const auto result = writer_->WaitFor(ProofPath(), std::chrono::steady_clock::duration::zero());
      if (result == mowbite_hold::FileWriter::Wait::kTimeout) return;
      proof_pending_ = false;
      if (result == mowbite_hold::FileWriter::Wait::kFailed) {
        program_->ProofNotWritten();
        proof_failed_ = now;
      }
    }
    if (now - proof_failed_ < kWriteRetry) return;
    if (const auto text = program_->TakeProof()) {
      writer_->Submit(ProofPath(), *text);
      proof_pending_ = true;
    }
  }

  // How the last write of the record went, once the writer is through with it; a failure blocks every change until a
  // write goes through again. Called with the mutex held.
  void TakeSaved() {
    if (!save_pending_) return;
    const auto result = writer_->WaitFor(RecordPath(), std::chrono::steady_clock::duration::zero());
    if (result == mowbite_hold::FileWriter::Wait::kTimeout) return;
    save_pending_ = false;
    const bool written = result == mowbite_hold::FileWriter::Wait::kWritten;
    if (written && !program_->writable()) RCLCPP_INFO(get_logger(), "%s is written again", RecordPath().c_str());
    if (written != program_->writable()) state_due_ = true;
    program_->SetWritable(written);
  }

  // What the program has to tell after a change: the lock first, then the record, the parameter file and the events.
  // Called with the mutex held.
  void Flush(double now) {
    WriteLock(now);
    if (program_->TakeChanged()) {
      state_due_ = true;
      Save(now);
    }
    if (const auto layer = program_->TakeLayer(!save_pending_)) {
      std::string error;
      const bool written = layer->empty() ? mowbite_hold::RemoveRecordFile(layer_path_, &error)
                                          : mowbite_hold::WriteFileSafely(layer_path_, *layer, &error);
      if (!written) RCLCPP_ERROR(get_logger(), "Cannot write %s: %s", layer_path_.c_str(), error.c_str());
      program_->LayerWritten(written, now, WallSeconds());
      if (program_->TakeChanged()) Save(now);
    }
    for (const Event& event : program_->TakeEvents()) {
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = "events/json";
      msg.payload = mowbite_bridge::BuildEvent(event.type, event.details, WallSeconds())
                        .dump(-1, ' ', false, json::error_handler_t::replace);
      publish_pub_->publish(msg);
    }
  }

  // A mower chosen with setup.platform.set: platform.json once the lock is on the disk, then the restart as it. Called
  // with the mutex held.
  void TakePlatform(double now) {
    const auto name = program_->TakePlatform(now);
    if (!name) return;
    const std::string path = data_dir_ + "/" + mowbite_hold::kPlatformFile;
    std::string error = "the lock cannot be written";
    if (!program_->lock_writable() ||
        !mowbite_hold::WriteFileSafely(path, json{{"platform", *name}, {"t", std::floor(WallSeconds())}}.dump() + "\n",
                                       &error)) {
      RCLCPP_ERROR(get_logger(), "%s is not written, the mower stays as it is: %s", path.c_str(), error.c_str());
      program_->PlatformNotWritten(*name, now);
      return;
    }
    RCLCPP_INFO(get_logger(), "The mower is chosen as %s", name->c_str());
    Restart();
  }

  // The restart a step asked for, by the way of the step list: self leaves a note for the launch and ends this
  // process in order, so that whatever runs the OS starts it again; host asks mowbite-host over the broker, for the
  // step hardware with the drivers switched on.
  void Restart() {
    if (!choice_ && program_->restart_way() == "host") {
      const bool hardware = program_->HardwareRestart();
      json request = {{"jsonrpc", "2.0"}, {"method", hardware ? "host.hardware" : "host.restart_os"}};
      if (hardware) request["params"] = {{"on", true}};
      RCLCPP_INFO(get_logger(), "The setup program asks mowbite-host for %s",
                  request["method"].get<std::string>().c_str());
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = "rpc/request";
      msg.payload = request.dump();
      publish_pub_->publish(msg);
      return;
    }
    std::string error;
    const std::string note = data_dir_ + "/" + kRestartFile;
    if (!mowbite_hold::WriteFileSafely(note, json{{"t", std::floor(WallSeconds())}}.dump() + "\n", &error)) {
      RCLCPP_ERROR(get_logger(), "Cannot write %s, the OS does not restart: %s", note.c_str(), error.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "The setup program restarts the OS");
    rclcpp::shutdown();
  }

  void OnTick() {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = MonotonicSeconds();
    if (!listening_.empty() && !Resting()) listen_stop_ = true;
    // Right after this node stood still, setup.keep and hw/status may still wait in the queue: the next tick judges.
    if (!tick_gap_.Judge(now)) return;
    TakeSaved();
    if (now - restarts_read_ >= kRestartsEvery) {
      restarts_read_ = now;
      program_->SetDriverRestarts(RestartsLeft(now));
    }
    PollFirmwareHold(now);
    program_->Tick(now, WallSeconds());
    const bool ready = program_->ScheduleReady();
    if (!schedule_ready_ || *schedule_ready_ != ready) {
      schedule_ready_ = ready;
      std_msgs::msg::Bool msg;
      msg.data = ready;
      schedule_ready_pub_->publish(msg);
    }
    if (const auto release = program_->TakeRelease()) SendRelease(*release);
    if (const auto datum = program_->TakeDatum()) SendDatum(*datum);
    SendMeasure(now);
    Drive(now);
    Flush(now);
    // A restart waits until the record is on the disk.
    if (!save_pending_ && program_->TakeRestart(now)) Restart();
    TakePlatform(now);
    if (!save_pending_ && !program_->writable() && now - write_tried_ >= kWriteRetry) Save(now);
    // What blocks a step changes without a change of the record: the app has to see it as well.
    std::string blocked = program_->BlockedNow(now);
    if (blocked != blocked_) {
      blocked_ = std::move(blocked);
      state_due_ = true;
    }
    // The state waits for the bridge; while a step runs it goes out at the live rate.
    if (publish_pub_->get_subscription_count() == 0) return;
    const double age = state_sent_ < 0 ? kRepeat : now - state_sent_;
    const bool due = state_due_ || age >= (program_->running() ? mowbite_api::kSetupLivePeriod : kRepeat);
    if (!due || age < mowbite_api::kSetupLivePeriod) return;
    state_due_ = false;
    state_sent_ = now;
    mowbite_msgs::msg::MqttPublish msg;
    msg.topic = kTopic;
    msg.payload = State(now).dump(-1, ' ', false, json::error_handler_t::replace);
    msg.retain = true;
    publish_pub_->publish(msg);
  }

  // How often the start would start an ended driver again from now on, by the note of its last end: none, the
  // restarts of the platform; down, none; older than its stable_s, all again.
  int RestartsLeft(double now) const {
    std::string text, error;
    const auto read = mowbite_hold::ReadSmallFile(data_dir_ + "/" + kDriverExitFile, 64 * 1024, &text, &error);
    if (read == mowbite_hold::FileRead::kMissing) return driver_restarts_;
    const json note = read == mowbite_hold::FileRead::kText ? json::parse(text, nullptr, false) : json();
    if (!note.is_object()) return 0;
    const auto number = [&note](const char* key) {
      return note.contains(key) && note[key].is_number() ? note[key].get<double>() : -1.0;
    };
    const double max = number("max_restarts");
    // A note without its times may be of a driver that is down already.
    if (note.value("down", false) || max < 0 || number("mono") < 0 || number("stable_s") < 0) return 0;
    if (now - number("mono") > number("stable_s") + kStableMargin) return static_cast<int>(max);
    return std::max(0, static_cast<int>(max - number("restart")));
  }

  // A step that moves the wheels or the blade: setup/motion at its rate, at once when the blade changes, and once with
  // active false at its end, its command with every tick, hw/silence and hw/end when it asks for them. Called with the
  // mutex held.
  void Drive(double now) {
    EndMotion();
    if (const auto motion = program_->MotionNow()) {
      if (motion_sent_ < 0 || now - motion_sent_ >= kMotionPeriod || motion->blade != motion_blade_) {
        motion_sent_ = now;
        motion_blade_ = motion->blade;
        mowbite_msgs::msg::SetupMotion msg;
        msg.stamp = get_clock()->now();
        msg.active = true;
        msg.step = motion->step;
        msg.raised = motion->raised;
        msg.max_linear = static_cast<float>(motion->max_linear);
        msg.max_angular = static_cast<float>(motion->max_angular);
        msg.blade = static_cast<uint8_t>(motion->blade);
        msg.blade_percent = static_cast<uint8_t>(motion->blade_percent);
        msg.blade_height_mm = static_cast<uint16_t>(motion->blade_height_mm);
        msg.blade_lease_s = static_cast<float>(motion->blade_lease_s);
        msg.blade_input_hold_s = static_cast<float>(motion->blade_input_hold_s);
        motion_pub_->publish(msg);
      }
      if (const auto command = program_->CommandNow()) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = command->linear;
        twist.angular.z = command->angular;
        cmd_pub_->publish(twist);
      }
    }
    if (const auto seconds = program_->TakeSilence()) {
      if (!silence_client_->service_is_ready()) {
        program_->OnSilenceAnswer(false, "NO_SERVICE", now, WallSeconds());
      } else {
        auto request = std::make_shared<SilenceDriver::Request>();
        request->seconds = static_cast<float>(*seconds);
        request->blade = program_->SilenceWithBlade();
        request->last_setpoint = program_->SilenceLastSetpoint();
        silence_client_->async_send_request(request, [this](rclcpp::Client<SilenceDriver>::SharedFuture future) {
          const auto& response = future.get();
          std::lock_guard<std::mutex> lock(mutex_);
          const double from = rclcpp::Time(response->silent_from).seconds();
          program_->OnSilenceAnswer(response->success, response->code, MonotonicSeconds(), WallSeconds(),
                                    from > 0 ? from : -1);
        });
      }
    }
    if (program_->TakeEnd()) {
      if (!end_client_->service_is_ready()) {
        program_->OnEndAnswer(false, "NO_SERVICE", now, WallSeconds());
      } else {
        end_client_->async_send_request(
            std::make_shared<EndDriver::Request>(), [this](rclcpp::Client<EndDriver>::SharedFuture future) {
              const auto& response = future.get();
              std::lock_guard<std::mutex> lock(mutex_);
              program_->OnEndAnswer(response->success, response->code, MonotonicSeconds(), WallSeconds());
            });
      }
    }
  }

  // setup/firmware_measure: at its rate while a step with firmware runs and at once for a new clear, once with active
  // false at its end. Called with the mutex held.
  void SendMeasure(double now) {
    mowbite_msgs::msg::FirmwareMeasure msg;
    if (const auto ended = program_->TakeMeasureEnd()) {
      msg.stamp = get_clock()->now();
      msg.active = false;
      msg.step = *ended;
      measure_pub_->publish(msg);
      measure_sent_ = -1;
    }
    const auto signal = program_->MeasureNow();
    if (!signal) return;
    if (measure_sent_ >= 0 && now - measure_sent_ < kMeasurePeriod && signal->clear_seq == measure_clear_) return;
    measure_sent_ = now;
    measure_clear_ = signal->clear_seq;
    msg.stamp = get_clock()->now();
    msg.active = true;
    msg.step = signal->step;
    for (const auto& [board, version] : signal->firmware) {
      diagnostic_msgs::msg::KeyValue entry;
      entry.key = board;
      entry.value = version;
      msg.firmware.push_back(std::move(entry));
    }
    msg.device_hash = signal->device_hash;
    msg.clear_seq = signal->clear_seq;
    msg.blade_removed = signal->blade_removed;
    measure_pub_->publish(msg);
  }

  // A step that ended: a zero on setup/cmd_vel, then setup/motion with active false. Called with the mutex held.
  void EndMotion() {
    const auto step = program_->TakeMotionEnd();
    if (!step) return;
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    mowbite_msgs::msg::SetupMotion msg;
    msg.stamp = get_clock()->now();
    msg.active = false;
    msg.step = *step;
    motion_pub_->publish(msg);
    motion_sent_ = -1;
  }

  // The program waits for the answer; without the map it fails the step after its wait.
  void SendDatum(const DatumRequest& datum) {
    if (!datum_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "map/set_datum is not available");
      return;
    }
    auto request = std::make_shared<mowbite_msgs::srv::SetDatum::Request>();
    request->latitude = datum.lat;
    request->longitude = datum.lon;
    request->height = datum.height;
    datum_client_->async_send_request(
        request, [this](rclcpp::Client<mowbite_msgs::srv::SetDatum>::SharedFuture future) {
          const auto& response = future.get();
          RCLCPP_INFO(get_logger(), "map/set_datum: %s %s", response->success ? response->state.c_str() : "refused",
                      response->message.c_str());
          std::lock_guard<std::mutex> lock(mutex_);
          program_->DatumAnswered(response->success, response->message, MonotonicSeconds(), WallSeconds());
        });
  }

  // The answer is only logged: whether the emergency ended shows in hw/status alone.
  void SendRelease(const ReleaseRequest& release) {
    if (!release_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "safety/release_emergency is not available");
      return;
    }
    release_client_->prune_pending_requests();
    auto request = std::make_shared<SetEmergency::Request>();
    request->latch = false;
    request->reason = release.reason;
    request->latch_count = release.latch_count;
    release_client_->async_send_request(request, [this](rclcpp::Client<SetEmergency>::SharedFuture future) {
      const auto& response = future.get();
      if (!response->success) {
        RCLCPP_INFO(get_logger(), "The emergency of the checked input stays (%s): %s", response->code.c_str(),
                    response->message.c_str());
      }
    });
  }

  void Reply(const std::string& id, const json& result) {
    mowbite_bridge::PublishOutcome(id, mowbite_bridge::Ok(result), *response_pub_, *error_pub_);
  }

  void ReplyError(const std::string& id, int code, const std::string& message, const json& data) {
    mowbite_bridge::PublishOutcome(id, mowbite_bridge::Error(code, message, data), *response_pub_, *error_pub_);
  }

  void ReplyRefusal(const std::string& id, const Refusal& refusal) {
    if (!refusal.field.empty()) {
      ReplyError(id, RpcError::ERROR_INVALID_PARAMS, refusal.field + ": " + refusal.message,
                 {{"field", refusal.field}, {"reason", "INVALID"}});
      return;
    }
    const mowbite_bridge::RpcOutcome outcome =
        mowbite_bridge::Refusal(kRefused, refusal.reason, refusal.message, refusal.data);
    mowbite_bridge::PublishOutcome(id, outcome, *response_pub_, *error_pub_);
  }

  // setup.image: a piece of an image, base64.
  void OnImage(const std::string& id, const json& params) {
    const auto bad = [this, &id](const std::string& field, const std::string& message) {
      ReplyError(id, RpcError::ERROR_INVALID_PARAMS, field + ": " + message,
                 {{"field", field}, {"reason", "INVALID"}});
    };
    if (!params.is_object() || !params.contains("name") || !params["name"].is_string()) {
      return bad("name", "the name of an image is missing");
    }
    const auto found = images_.find(params["name"].get<std::string>());
    if (found == images_.end()) return bad("name", "no such image");
    const std::string& bytes = found->second.bytes;
    int64_t offset = 0;
    int64_t size = mowbite_api::kSetupImageBytes;
    for (const char* key : {"offset", "size"}) {
      if (!params.contains(key)) continue;
      if (!params[key].is_number_integer()) return bad(key, "no whole number");
      (std::string(key) == "offset" ? offset : size) = params[key].get<int64_t>();
    }
    if (offset < 0 || offset > static_cast<int64_t>(bytes.size())) return bad("offset", "outside of the image");
    if (size < 1 || size > mowbite_api::kSetupImageBytes) return bad("size", "outside of 1 to the largest piece");
    Reply(id, {{"size", bytes.size()},
               {"offset", offset},
               {"data", mowbite_ntrip::Base64(bytes.substr(static_cast<size_t>(offset), static_cast<size_t>(size)))},
               {"sha256", found->second.sha256},
               {"type", "image/svg+xml"}});
  }

  // The mower rests: in the choice of the mower, or in SETUP or IDLE without a running step. Called with the mutex.
  bool Resting() const {
    return choice_ || (!program_->running() && (world_.state == "IDLE" || world_.state == "SETUP"));
  }

  // The ports as setup.ports shows them; reads /sys and /proc outside of the mutex.
  PortsView Ports() {
    PortsView view;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      view.resting = Resting();
      view.listening = listening_;
    }
    view.driver_ports = driver_ports_;
    view.holders = mowbite_serial::HoldersOf;
    view.ports = ListedPorts(ports_scan_, driver_ports_, ports_extra_);
    return view;
  }

  // setup.ports.listen: one listen at a time in a thread of its own, answered when it ends.
  void OnListen(const std::string& id, const json& params) {
    PortsView view = Ports();
    ListenRequest request;
    std::lock_guard<std::mutex> lock(mutex_);
    // Another listen may have begun since Ports() read it.
    view.listening = listening_;
    if (const auto refusal = CheckListen(params, view, &request)) return ReplyRefusal(id, *refusal);
    if (listen_thread_.joinable()) listen_thread_.join();
    listening_ = request.port;
    listen_stop_ = false;
    listen_thread_ = std::thread([this, id, request] {
      const mowbite_serial::Listened listened =
          mowbite_serial::Listen(request.port, request.bauds, request.seconds, listen_stop_);
      json answer;
      if (const auto refused = ListenAnswer(request.port, listened, &answer)) {
        ReplyRefusal(id, *refused);
      } else {
        Reply(id, answer);
      }
      std::lock_guard<std::mutex> done(mutex_);
      listening_.clear();
    });
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    if (request.method.rfind("setup.", 0) != 0) return;
    json params;
    if (!request.params.empty()) {
      params = json::parse(request.params, nullptr, false);
      if (params.is_discarded()) {
        ReplyError(request.id, RpcError::ERROR_INVALID_PARAMS, "The parameters are not valid JSON", json::object());
        return;
      }
    }
    if (request.method == "setup.image") {
      OnImage(request.id, params);
      return;
    }
    if (request.method == "setup.ports") {
      Reply(request.id, PortsAnswer(Ports()));
      return;
    }
    if (request.method == "setup.ports.listen") {
      OnListen(request.id, params);
      return;
    }
    const Caller by{request.client, request.account};
    if (request.method == "setup.keep") {
      json result;
      std::optional<Refusal> refused;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        refused = program_->Keep(params, MonotonicSeconds(), &result, by);
      }
      if (refused) {
        ReplyRefusal(request.id, *refused);
      } else {
        Reply(request.id, result);
      }
      return;
    }
    std::optional<Refusal> refusal;
    json state;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = MonotonicSeconds();
      const double wall = WallSeconds();
      if (request.method == "setup.start") {
        refusal = program_->Start(params, now, wall, by);
      } else if (request.method == "setup.answer") {
        refusal = program_->Answer(params, now, wall, by);
      } else if (request.method == "setup.skip") {
        refusal = program_->Skip(params, wall);
      } else if (request.method == "setup.abort") {
        refusal = program_->Abort(params, now, wall);
      } else if (request.method == "setup.reset") {
        refusal = program_->Reset(params, WallSeconds());
      } else if (request.method == "setup.platforms") {
        state = program_->Platforms(image_infos_);
      } else if (request.method == "setup.firmware.export") {
        state = program_->Export();
      } else if (request.method == "setup.export") {
        state = program_->Report(wall);
      } else if (request.method == "setup.platform.set") {
        refusal = program_->ChoosePlatform(params, wall, &state);
      } else if (request.method != "setup.get") {
        return;
      }
      if (!refusal && state.is_null()) {
        // A step that moves ends before any file is written.
        EndMotion();
        Flush(now);
        state = State(now);
      } else if (!refusal && request.method == "setup.platform.set") {
        // platform.json and the restart follow with the next tick, after this answer went out.
        Flush(now);
      }
    }
    if (refusal) {
      ReplyRefusal(request.id, *refusal);
    } else {
      Reply(request.id, state);
    }
  }

  std::mutex mutex_;
  std::map<std::string, std::string> driver_ports_;
  bool ports_scan_ = true;
  std::vector<std::string> ports_extra_;
  // The port of the listen that runs, empty for none; its thread ends early once listen_stop_ is set.
  std::string listening_;
  std::atomic<bool> listen_stop_{false};
  std::thread listen_thread_;
  std::string data_dir_;
  std::string layer_path_;
  std::optional<Program> program_;
  // The platform package the OS runs as; empty in the stage of the choice, which runs without a driver and logic.
  std::string chosen_;
  bool choice_ = false;
  std::map<std::string, Image> images_;
  std::map<std::string, std::pair<std::string, int>> image_infos_;
  World world_;
  // The last calibration/result and the params of the geometry, for world_.calibration.
  json calibration_result_;
  json geometry_params_;
  double write_tried_ = 0;
  bool save_pending_ = false;
  std::unique_ptr<mowbite_hold::FirmwareHoldWatch> firmware_watch_;
  double firmware_polled_ = -kFirmwarePoll;
  bool proof_pending_ = false;
  double proof_failed_ = -kWriteRetry;
  // 50 ms ticks; one after a stall of more than 0.2 s does not judge.
  mowbite_watch::TickGap tick_gap_{0.2};
  double lock_tried_ = 0;
  bool state_due_ = true;
  std::string blocked_;
  double state_sent_ = -1;
  int driver_restarts_ = 0;
  double restarts_read_ = -1;
  double track_ = 0;
  double motion_sent_ = -1;
  double measure_sent_ = -1;
  uint32_t measure_clear_ = 0;
  int motion_blade_ = 0;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<RpcError>::SharedPtr error_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Subscription<HardwareStatus>::SharedPtr hw_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareInputs>::SharedPtr inputs_sub_;
  rclcpp::Client<SetEmergency>::SharedPtr release_client_;
  rclcpp::Client<mowbite_msgs::srv::SetDatum>::SharedPtr datum_client_;
  rclcpp::Subscription<mowbite_msgs::msg::GnssQuality>::SharedPtr quality_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gnss_firmware_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr caps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_in_;
  rclcpp::Subscription<mowbite_msgs::msg::GnssFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr wheels_sub_;
  rclcpp::Publisher<mowbite_msgs::msg::SetupMotion>::SharedPtr motion_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::FirmwareMeasure>::SharedPtr measure_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::LinkStats>::SharedPtr link_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Client<SilenceDriver>::SharedPtr silence_client_;
  rclcpp::Client<EndDriver>::SharedPtr end_client_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MapStatus>::SharedPtr map_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::NtripStatus>::SharedPtr ntrip_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ClockStatus>::SharedPtr clock_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr params_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr calibration_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr updated_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr choice_timer_;
  rclcpp::TimerBase::SharedPtr camera_timer_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr schedule_ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_unwritten_pub_;
  std::optional<bool> schedule_ready_;
  rclcpp::Publisher<mowbite_msgs::msg::RobotState>::SharedPtr robot_state_pub_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
  // Last, so it ends first and writes what is queued while the node is whole.
  std::unique_ptr<mowbite_hold::FileWriter> writer_;
};

}  // namespace mowbite_setup

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_setup::SetupNode)
