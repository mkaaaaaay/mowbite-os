#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <limits>
#include <map>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/button_event.hpp>
#include <mowbite_msgs/msg/firmware_measure.hpp>
#include <mowbite_msgs/msg/link_stats.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/hardware_inputs.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/setup_motion.hpp>
#include <mowbite_msgs/srv/set_blade.hpp>
#include <mowbite_msgs/srv/set_charge.hpp>
#include <mowbite_msgs/srv/end_driver.hpp>
#include <mowbite_msgs/srv/set_emergency.hpp>
#include <mowbite_msgs/srv/silence_driver.hpp>
#include <mowbite_hold/hold.h>
#include <mowbite_journal/node_options.h>
#include <mowbite_serial/serial_port.h>
#include <mowbite_watch/attach.h>
#include <mowbite_watch/watch.h>
#include <mutex>
#include <openssl/evp.h>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "tron_mcu/mcu_codec.h"
#include "tron_mcu/mcu_control.h"
#include "tron_mcu/mcu_journal.h"
#include "tron_mcu/stop_clear_mark.h"

namespace tron_mcu {

namespace {

using mowbite_msgs::msg::HardwareStatus;
using tron::Module;
using C = tron::McuControl;
using MarkJob = tron::StopClearMarkThread::Job;

// The core numbers its reasons like the contract.
static_assert(tron::kReasonLatch == HardwareStatus::REASON_LATCH);
static_assert(tron::kReasonTimeoutInputs == HardwareStatus::REASON_TIMEOUT_INPUTS);
static_assert(tron::kReasonStop == HardwareStatus::REASON_STOP);
static_assert(tron::kReasonLift == HardwareStatus::REASON_LIFT);
static_assert(tron::kReasonCollision == HardwareStatus::REASON_COLLISION);
static_assert(tron::kReasonHighLevel == HardwareStatus::REASON_HIGH_LEVEL);
static_assert(tron::kReasonFirmwareIncompatible == HardwareStatus::REASON_FIRMWARE_INCOMPATIBLE);
static_assert(tron::kReasonTilt == HardwareStatus::REASON_TILT);
static_assert(tron::kReasonFence == HardwareStatus::REASON_FENCE);
static_assert(tron::kReasonStuck == HardwareStatus::REASON_STUCK);
static_assert(mowbite_hold::kReasonUnexpectedRestart == HardwareStatus::REASON_UNEXPECTED_RESTART);
static_assert(tron::kReasonImuTimeout == HardwareStatus::REASON_IMU_TIMEOUT);
static_assert(tron::kReasonMowerNotStopped == HardwareStatus::REASON_MOWER_NOT_STOPPED);
static_assert(tron::kReasonBoardNotHeard == HardwareStatus::REASON_BOARD_NOT_HEARD);
static_assert(static_cast<uint8_t>(tron::StopPress::kHeld) == mowbite_msgs::msg::ButtonEvent::PRESS_HELD);
static_assert(static_cast<uint8_t>(tron::StopPress::kLong) == mowbite_msgs::msg::ButtonEvent::PRESS_LONG);
static_assert(static_cast<uint8_t>(tron::StopPress::kCanceled) == mowbite_msgs::msg::ButtonEvent::PRESS_CANCELED);
static_assert(static_cast<uint8_t>(tron::BladeOffReason::kLeaseExpired) == HardwareStatus::BLADE_OFF_LEASE_EXPIRED);
static_assert(static_cast<uint8_t>(tron::BladeOffReason::kReconnect) == HardwareStatus::BLADE_OFF_RECONNECT);
static_assert(static_cast<uint8_t>(tron::BladeOffReason::kMotorFault) == HardwareStatus::BLADE_OFF_MOTOR_FAULT);

// Fault codes of the motor boards as the MCU reports them in the motors frame.
const char* MotorFaultText(int status) {
  switch (status) {
    case -1: return "error";
    case -2: return "over-current";
    case -3: return "over-voltage";
    case -4: return "under-voltage";
    case -5: return "over-heat";
    case -6: return "stall";
    case -7: return "overload";
  }
  return "unknown";
}

const char* BladeOffText(tron::BladeOffReason reason) {
  switch (reason) {
    case tron::BladeOffReason::kNone: return "none";
    case tron::BladeOffReason::kRequest: return "request";
    case tron::BladeOffReason::kLeaseExpired: return "lease expired";
    case tron::BladeOffReason::kBlocked: return "blocked";
    case tron::BladeOffReason::kDock: return "dock contact";
    case tron::BladeOffReason::kReconnect: return "port reopened";
    case tron::BladeOffReason::kMotorFault: return "blade motor fault";
  }
  return "unknown";
}

rclcpp::QoS LatchedQos() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

// Battery and motor reports not refreshed within this time are treated as absent.
constexpr double kReportMaxAge = 3.0;
// hold.json is looked at this often.
constexpr double kHoldPollS = 0.5;
// Wait after a failed write or removal of the STOP clear mark, and how often the mark thread looks.
constexpr double kMarkRetryS = 1.0;
constexpr std::chrono::milliseconds kMarkLook{20};
// How long the end of the node waits for a write or removal of the mark that is under way.
constexpr double kMarkEndWaitS = 1.0;
// hw/end: the exit code, and the wait for the answer to go out besides the last flush of the journal.
constexpr int kEndExitCode = 3;
constexpr double kEndAnswerS = 0.2;
// Executor and I/O thread each sign within this or the watch ends the process; the launch starts a latched one.
constexpr double kWatchLimitS = 2.0;
// F1: the guard writes the stop and the blade off once the I/O thread has not come round for this long.
constexpr double kGuardAfterS = 0.25;
constexpr std::chrono::milliseconds kGuardLook{20};

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// The part of hw/status that goes out at once when it changes: emergency, latch, reason bits and the hold.
uint64_t BlockOf(const tron::McuControlStatus& state) {
  return state.emergency_reason | (uint64_t{state.blocked} << 32) | (uint64_t{state.latched} << 33) |
         (uint64_t{state.held} << 34);
}

int64_t WallSeconds() {
  using namespace std::chrono;
  return duration_cast<seconds>(system_clock::now().time_since_epoch()).count();
}

tron::WallClock LocalWallClock() {
  using namespace std::chrono;
  auto now = system_clock::now();
  std::time_t seconds = system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&seconds, &local);
  tron::WallClock wall;
  wall.year = static_cast<uint16_t>(local.tm_year + 1900);
  wall.month = static_cast<uint8_t>(local.tm_mon + 1);
  wall.day = static_cast<uint8_t>(local.tm_mday);
  wall.hour = static_cast<uint8_t>(local.tm_hour);
  wall.minute = static_cast<uint8_t>(local.tm_min);
  wall.second = static_cast<uint8_t>(local.tm_sec);
  wall.millisecond = static_cast<uint16_t>(duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000);
  return wall;
}

// Frames of these modules come from the MCU; hw/link_stats counts them by these names.
const char* McuModuleName(uint8_t module) {
  switch (static_cast<Module>(module)) {
    case Module::kSensor: return "sensor_info";
    case Module::kSpeed: return "speed";
    case Module::kVersion: return "version";
    case Module::kBattery: return "battery";
    case Module::kBmsVersion: return "bms";
    case Module::kMotors: return "motors";
    case Module::kUptime: return "uptime";
    case Module::kCalibration: return "calibration";
    case Module::kLog: return "log";
    default: return nullptr;
  }
}

// At most this many ids of unknown modules in hw/link_stats.
constexpr size_t kUnknownIdsMax = 16;
constexpr double kLinkStatsPeriodS = 1.0;

// sha256 of the content of a file that names this device (an id the vendor wrote, never changed by the OS), trailing
// NUL bytes and white space left out; empty when the file is unreadable or empty.
std::string DeviceHash(const std::string& path, std::string& error) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    error = "cannot open " + path;
    return "";
  }
  std::string id(256, '\0');
  file.read(id.data(), static_cast<std::streamsize>(id.size()));
  id.resize(static_cast<size_t>(file.gcount()));
  while (!id.empty() && (id.back() == '\0' || std::isspace(static_cast<unsigned char>(id.back())))) id.pop_back();
  if (id.empty()) {
    error = path + " is empty";
    return "";
  }
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (EVP_Digest(id.data(), id.size(), digest, &length, EVP_sha256(), nullptr) != 1) {
    error = "sha256 failed";
    return "";
  }
  static const char* const kHex = "0123456789abcdef";
  std::string hex;
  for (unsigned int i = 0; i < length; ++i) {
    hex += kHex[digest[i] >> 4];
    hex += kHex[digest[i] & 0xf];
  }
  return hex;
}

// "0.6.34 0.6.36", "any" for an empty list.
std::string FirmwareText(const std::vector<std::string>& listed) {
  std::string text;
  for (const std::string& version : listed) text += (text.empty() ? "" : " ") + version;
  return text.empty() ? "any" : text;
}

}  // namespace

// Driver of the Tron behind the hardware contract hw/* of MowBite OS.
class McuNode : public rclcpp::Node {
 public:
  explicit McuNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("tron_mcu", mowbite_component::StartupOnly(options)),
        journal_(mowbite_journal::OpenFromParameters(*this)),
        control_(journal_, LoadConfig()),
        journal_watch_(journal_) {
    // The bytes on the port as they were read and written, beside the calls of the core.
    if (journal_) {
      rx_stream_ = journal_->Define({{"name", "mcu.rx"}, {"kind", "raw"}});
      tx_stream_ = journal_->Define({{"name", "mcu.tx"}, {"kind", "raw"}});
    }
    port_name_ = declare_parameter("port", "/dev/ttyS9");
    read_only_ = get_parameter("read_only").as_bool();
    const std::string speed_heartbeat = get_parameter("speed_heartbeat").as_string();
    one_write_ = !speed_heartbeat.empty();
    speed_frame_heartbeat_ = speed_heartbeat == "frame";
    if (read_only_) {
      RCLCPP_WARN(get_logger(), "read_only: %s is only read, no byte goes to the MCU: no motion, blade or charging",
                  port_name_.c_str());
    }
    listed_text_ = "cutter " + FirmwareText(get_parameter("cutter_firmware").as_string_array()) + ", chassis " +
                   FirmwareText(get_parameter("chassis_firmware").as_string_array());
    device_hash_ = control_.View().Config().device_hash;
    silence_last_setpoint_max_s_ = control_.View().Config().silence_last_setpoint_max_s;
    blade_lease_max_s_ = get_parameter("blade_lease_max").as_double();
    mow_height_mm_ = static_cast<uint16_t>(std::clamp<int64_t>(get_parameter("mow_height_mm").as_int(),
                                                               tron::kMinCutterHeightMm, tron::kMaxCutterHeightMm));
    stop_release_ = get_parameter("stop_release").as_bool() && !read_only_;
    silence_max_s_ = control_.View().Config().silence_max_s;
    blade_allowed_ = get_parameter("allow_blade").as_bool() && !read_only_;
    imu_timeout_s_ = get_parameter("imu_timeout").as_double();
    measured_linear_scale_ = declare_parameter("measured_linear_scale", 1.0);
    measured_angular_scale_ = declare_parameter("measured_angular_scale", 1.0);
    drive_current_scale_ = declare_parameter("drive_current_scale", 0.001);
    imu_roll_offset_deg_ = declare_parameter("imu_roll_offset_deg", 0.0);
    imu_pitch_offset_deg_ = declare_parameter("imu_pitch_offset_deg", 0.0);
    failsafe_without_host_s_ = declare_parameter("failsafe_without_host", -1.0);
    // HELD of the other buttons on top, read by tron_buttons from the same value; 0: none, and none in read_only.
    button_hold_s_ = read_only_ ? 0.0 : std::max(0.0, declare_parameter("button_hold_s", 0.0));
    // The sensors that send hw/obstacles, as their ids there; empty while none does.
    obstacle_sources_ = declare_parameter("obstacle_sources", std::vector<std::string>{});
    // Those that look only while asked on hw/rear_watch_request; never among obstacle_sources.
    obstacle_watch_sources_ = declare_parameter("obstacle_watch_sources", std::vector<std::string>{});
    // A camera process of the platform offers hw/camera_shot.
    camera_shots_ = declare_parameter("camera_shots", false);
    // It answers hw/standby_request on hw/standby.
    standby_ = declare_parameter("standby", false);
    // The highest obstacle_mode they are proven for here (1 show, 2 stop, 3 avoid).
    obstacle_mode_max_ = declare_parameter("obstacle_mode_max", 1);
    // The levels of hw/obstacle_sensitivity the obstacle sensors have measured scores for.
    obstacle_sensitivities_ = declare_parameter("obstacle_sensitivities", std::vector<std::string>{});
    safety_measurement_date_ = read_only_ ? "" : declare_parameter("safety_measurement_date", "");
    if (safety_measurement_date_.empty()) {
      RCLCPP_WARN(get_logger(), "No safety measurement of this Tron yet: remote control only");
    }
    // <data_dir>/hold.json of the logic; empty: no hold.
    hold_watch_.emplace(declare_parameter("hold_file", ""));
    if (hold_watch_->path().empty()) RCLCPP_WARN(get_logger(), "No hold_file: an update cannot hold this driver");
    PollHold();
    CheckStopClearMark(get_parameter("stop_clear_mark").as_string());

    twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("hw/wheel_odom", 10);
    status_pub_ = create_publisher<HardwareStatus>("hw/status", 10);
    capabilities_pub_ = create_publisher<mowbite_msgs::msg::HardwareCapabilities>("hw/capabilities", LatchedQos());
    link_stats_pub_ = create_publisher<mowbite_msgs::msg::LinkStats>("hw/link_stats", 10);
    // Never latched: a late subscriber must not act on an old press.
    button_pub_ = create_publisher<mowbite_msgs::msg::ButtonEvent>("hw/button", rclcpp::QoS(10).reliable());
    inputs_pub_ = create_publisher<mowbite_msgs::msg::HardwareInputs>("hw/inputs", LatchedQos());
    PublishCapabilities();

    if (!read_only_) {
      cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
          "hw/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) { OnCmdVel(*msg); });
    }
    if (get_parameter("send_imu").as_bool() && !read_only_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          "imu/data", rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { OnImu(*msg); });
    }
    // hw/silence is taken only while a step of the setup program runs.
    setup_motion_sub_ = create_subscription<mowbite_msgs::msg::SetupMotion>(
        "setup/motion", 10, [this](const mowbite_msgs::msg::SetupMotion::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          control_.Call<&C::OnSetupMotion>(msg->active, MonotonicSeconds());
        });
    // A step of the setup program that measures unlisted firmware (FP55).
    if (!read_only_) {
      firmware_measure_sub_ = create_subscription<mowbite_msgs::msg::FirmwareMeasure>(
          "setup/firmware_measure", 10,
          [this](const mowbite_msgs::msg::FirmwareMeasure::ConstSharedPtr& msg) { OnFirmwareMeasure(*msg); });
    }
    emergency_srv_ = create_service<mowbite_msgs::srv::SetEmergency>(
        "hw/emergency", [this](const mowbite_msgs::srv::SetEmergency::Request::SharedPtr& req,
                               const mowbite_msgs::srv::SetEmergency::Response::SharedPtr& res) {
          OnEmergency(*req, *res);
        });
    blade_srv_ = create_service<mowbite_msgs::srv::SetBlade>(
        "hw/blade", [this](const mowbite_msgs::srv::SetBlade::Request::SharedPtr& req,
                           const mowbite_msgs::srv::SetBlade::Response::SharedPtr& res) { OnBlade(*req, *res); });
    charge_srv_ = create_service<mowbite_msgs::srv::SetCharge>(
        "hw/charge", [this](const mowbite_msgs::srv::SetCharge::Request::SharedPtr& req,
                            const mowbite_msgs::srv::SetCharge::Response::SharedPtr& res) { OnCharge(*req, *res); });
    // The answer waits for the begin of the silence: with last_setpoint it begins at the next setpoint.
    silence_srv_ = create_service<mowbite_msgs::srv::SilenceDriver>(
        "hw/silence", [this](const std::shared_ptr<rmw_request_id_t>& header,
                             const mowbite_msgs::srv::SilenceDriver::Request::SharedPtr& req) {
          OnSilence(header, *req);
        });
    end_srv_ = create_service<mowbite_msgs::srv::EndDriver>(
        "hw/end", [this](const mowbite_msgs::srv::EndDriver::Request::SharedPtr&,
                         const mowbite_msgs::srv::EndDriver::Response::SharedPtr& res) { OnEnd(*res); });
    status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { PublishStatus(); });
    journal_timer_ = create_wall_timer(std::chrono::seconds(10), [this] { journal_watch_.Check(get_logger()); });
    link_stats_timer_ = create_wall_timer(std::chrono::duration<double>(kLinkStatsPeriodS), [this] { PublishLinkStats(); });
    LogTimeZone();

    watch_ = mowbite_watch::Attach(*this, kWatchLimitS);
    io_thread_ = std::thread([this] { IoLoop(); });
    if (!read_only_) guard_thread_ = std::thread([this] { GuardLoop(); });
    if (stop_clear_mark_) {
      mark_thread_.emplace(
          *stop_clear_mark_, kMarkLook, [this] { return MarkWanted(); },
          [this](MarkJob job, bool ok, const std::string& error) { MarkDone(job, ok, error); });
    }
  }

  ~McuNode() override {
    running_ = false;
    if (io_thread_.joinable()) io_thread_.join();
    if (guard_thread_.joinable()) guard_thread_.join();
    // A write that hangs on the disk must not keep the process from ending: the farewell frames went out already.
    if (mark_thread_ && !mark_thread_->Stop(kMarkEndWaitS)) {
      RCLCPP_ERROR(get_logger(), "The STOP clear mark hangs on the disk: ending without it");
    }
  }

 private:
  tron::McuControlConfig LoadConfig() {
    tron::McuControlConfig config;
    // Only listens on the port: the core runs, its frames are dropped.
    const bool read_only = declare_parameter("read_only", false);
    config.cmd_vel_timeout_s = declare_parameter("cmd_vel_timeout", config.cmd_vel_timeout_s);
    config.speed_repeat_window_s = declare_parameter("speed_repeat_window", config.speed_repeat_window_s);
    config.telemetry_timeout_s = declare_parameter("telemetry_timeout", config.telemetry_timeout_s);
    config.allow_blade = declare_parameter("allow_blade", false) && !read_only;
    // Out of range stays out of range for the check of the configuration instead of wrapping into it.
    config.blade_speed_percent = static_cast<uint16_t>(std::clamp<int64_t>(
        declare_parameter<int64_t>("blade_speed_percent", 100), 0, std::numeric_limits<uint16_t>::max()));
    config.mow_height_mm = static_cast<uint16_t>(std::clamp<int64_t>(declare_parameter("mow_height_mm", 60),
                                                                      tron::kMinCutterHeightMm,
                                                                      tron::kMaxCutterHeightMm));
    config.blade_off_height_mm = static_cast<uint16_t>(
        std::clamp<int64_t>(declare_parameter("blade_off_height_mm", int64_t{config.blade_off_height_mm}),
                            tron::kMinCutterHeightMm, tron::kMaxCutterHeightMm));
    config.blade_lease_max_s = declare_parameter("blade_lease_max", config.blade_lease_max_s);
    config.bumper_latches_emergency = declare_parameter("bumper_latches_emergency", true);
    const bool send_imu = declare_parameter("send_imu", true) && !read_only;
    const double imu_timeout = declare_parameter("imu_timeout", 0.5);
    const double imu_start_timeout = declare_parameter("imu_start_timeout", 2.0);
    // 0 would switch the check of the forwarded IMU off.
    if (send_imu && !(imu_timeout > 0.0)) throw std::invalid_argument("imu_timeout must be above 0 with send_imu");
    // Without forwarding the MCU gets no IMU from here, so there is nothing to wait for.
    config.imu_timeout_s = send_imu ? imu_timeout : 0.0;
    config.imu_start_timeout_s = send_imu ? imu_start_timeout : 0.0;
    // Read only another program commands the blade and the wheels: the off and the stops of this core never go out.
    config.blade_stop_time_s = read_only ? 0.0 : declare_parameter("blade_stop_time", config.blade_stop_time_s);
    config.blade_still_rpm = static_cast<int>(std::clamp<int64_t>(
        declare_parameter<int64_t>("blade_still_rpm", config.blade_still_rpm), 0, std::numeric_limits<int>::max()));
    config.blade_restart_s = declare_parameter("blade_restart", config.blade_restart_s);
    config.wheel_stop_time_s = read_only ? 0.0 : declare_parameter("wheel_stop_time", config.wheel_stop_time_s);
    config.wheel_still_mps = declare_parameter("wheel_still_speed", config.wheel_still_mps);
    // Read only another program owns the MCU: no frame for a drive board that keeps current.
    config.drive_hold_current_raw =
        read_only ? 0
                  : static_cast<int>(std::clamp<int64_t>(declare_parameter<int64_t>("drive_hold_current_raw", 0), -1,
                                                         std::numeric_limits<int>::max()));
    config.drive_hold_s = declare_parameter("drive_hold_time", config.drive_hold_s);
    config.drive_hold_retry_s = declare_parameter("drive_hold_retry", config.drive_hold_retry_s);
    config.drive_hold_tries = static_cast<int>(std::clamp<int64_t>(
        declare_parameter<int64_t>("drive_hold_tries", config.drive_hold_tries), 0, std::numeric_limits<int>::max()));
    config.cutter_firmware = declare_parameter("cutter_firmware", std::vector<std::string>{});
    config.chassis_firmware = declare_parameter("chassis_firmware", std::vector<std::string>{});
    config.stop_release = declare_parameter("stop_release", false) && !read_only;
    config.stop_clear_period_s = declare_parameter("stop_clear_period", config.stop_clear_period_s);
    config.stop_clear_delay_s = declare_parameter("stop_clear_delay", config.stop_clear_delay_s);
    // <data_dir>/stop-clear-mark; without it STOP is never cleared during an emergency.
    if (declare_parameter("stop_clear_mark", "").empty() && config.stop_clear_period_s > 0) {
      RCLCPP_WARN(get_logger(), "stop_clear_period without stop_clear_mark: STOP is not cleared during an emergency");
      config.stop_clear_period_s = 0;
    }
    if (!config.stop_release) config.stop_clear_period_s = 0;
    config.silence_max_s = declare_parameter("silence_max", 0.0);
    if (read_only) config.silence_max_s = 0;
    // Longest hw/silence with last_setpoint (0 offers none), up to 5 s: the MCU keeps that setpoint by its own limit.
    config.silence_last_setpoint_max_s = declare_parameter("silence_last_setpoint_max", 0.0);
    if (read_only) config.silence_last_setpoint_max_s = 0;
    LoadMeasuredFirmware(config, read_only);
    // Heartbeat after each SpeedData ("after" in the same write, "frame" in its frame, "later" after
    // heartbeat_after_speed s: the setting of the Tron, T9). Measurement only: hw/silence after the next "speed" or
    // "cutter" tick, stop frames after a silence delayed by silence_stop_delay s.
    const std::string speed_heartbeat = declare_parameter("speed_heartbeat", "");
    const std::string silence_after = declare_parameter("silence_after", "");
    using SH = tron::McuControlConfig::SpeedHeartbeat;
    using SA = tron::McuControlConfig::SilenceAfter;
    if (speed_heartbeat == "after" || speed_heartbeat == "frame") {
      config.speed_heartbeat = SH::kAfter;
    } else if (speed_heartbeat == "later") {
      config.speed_heartbeat = SH::kLater;
    } else if (!speed_heartbeat.empty()) {
      throw std::invalid_argument("speed_heartbeat must be empty, after, frame or later");
    }
    if (silence_after == "speed") {
      config.silence_after = SA::kSpeed;
    } else if (silence_after == "cutter") {
      config.silence_after = SA::kCutter;
    } else if (!silence_after.empty()) {
      throw std::invalid_argument("silence_after must be empty, speed or cutter");
    }
    config.heartbeat_after_speed_s = declare_parameter("heartbeat_after_speed", config.heartbeat_after_speed_s);
    config.silence_stop_delay_s = declare_parameter("silence_stop_delay", 0.0);
    RCLCPP_INFO(get_logger(), "speed_heartbeat '%s' (%.3f s)", speed_heartbeat.c_str(), config.heartbeat_after_speed_s);
    if (!silence_after.empty() || config.silence_stop_delay_s > 0) {
      RCLCPP_WARN(get_logger(), "Measurement settings: silence_after '%s', silence_stop_delay %.2f s",
                  silence_after.c_str(), config.silence_stop_delay_s);
    }
    // Set by the launch when it starts the driver again after the last one ended.
    config.start_latched = declare_parameter("start_latched", false) && !read_only;
    if (config.start_latched) {
      RCLCPP_WARN(get_logger(), "Started again after the last driver ended: emergency latched from the first frame on, "
                  "motion and blade wait for a release");
    }
    if (config.stop_release) {
      RCLCPP_INFO(get_logger(), "stop_release: STOP free %.1f s, then pressed %.1f to %.1f s, reports a release on "
                  "hw/button; STOP cleared during the emergency every %.2f s from %.1f s on (0: never)",
                  tron::kStopReleaseFreeS, tron::kStopReleaseHoldS, tron::kStopReleaseMaxHoldS,
                  config.stop_clear_period_s, config.stop_clear_delay_s);
    }
    RCLCPP_INFO(get_logger(), "allow_blade: %d, cmd_vel_timeout: %.2f s, speed_repeat_window: %.2f s, mow_height: %u "
                "mm", config.allow_blade, config.cmd_vel_timeout_s, config.speed_repeat_window_s, config.mow_height_mm);
    if (config.cutter_firmware.empty() && config.chassis_firmware.empty()) {
      RCLCPP_WARN(get_logger(), "Firmware check is off: cutter_firmware and chassis_firmware are empty");
    } else {
      RCLCPP_INFO(get_logger(), "Measured MCU firmware: cutter %s, chassis %s; blocked until the MCU reports one",
                  FirmwareText(config.cutter_firmware).c_str(), FirmwareText(config.chassis_firmware).c_str());
    }
    // Measurement only (T2 of mowbite-measure, heartbeat alone): cmd_vel_timeout up to 10 s.
    const bool heartbeat_only = declare_parameter("heartbeat_only_measurement", false);
    if (heartbeat_only) RCLCPP_WARN(get_logger(), "Measurement: heartbeat_only, cmd_vel_timeout up to 10 s allowed");
    tron::CheckConfig(config, heartbeat_only);
    return config;
  }

  // FP55: the id of this device and the firmware an owner measured on it, read once at the start.
  void LoadMeasuredFirmware(tron::McuControlConfig& config, bool read_only) {
    const std::string id_file = declare_parameter("device_id_file", "");
    const std::vector<std::string> entries = declare_parameter("measured_firmware", std::vector<std::string>{});
    const std::vector<std::string> older = declare_parameter("measurable_firmware", std::vector<std::string>{});
    if (read_only) return;
    std::vector<std::string> not_pairs;
    config.measurable_firmware = tron::MeasurableFirmware(older, &not_pairs);
    for (const std::string& entry : not_pairs) {
      RCLCPP_ERROR(get_logger(), "measurable_firmware entry '%s' is not <cutter>/<chassis>: ignored", entry.c_str());
    }
    std::string error;
    if (!id_file.empty()) config.device_hash = DeviceHash(id_file, error);
    if (config.device_hash.empty()) {
      RCLCPP_WARN(get_logger(), "No device id (%s): no firmware measurement on this device",
                  id_file.empty() ? "device_id_file not set" : error.c_str());
    }
    std::vector<std::string> malformed;
    int other_devices = 0;
    config.measured_firmware = tron::MeasuredFirmware(entries, config.device_hash, &malformed, &other_devices);
    for (const std::string& entry : malformed) {
      RCLCPP_ERROR(get_logger(), "measured_firmware entry '%s' is not <cutter>/<chassis>/<sha256>: ignored",
                   entry.c_str());
    }
    if (other_devices > 0) {
      RCLCPP_WARN(get_logger(), "%d measured_firmware entries are for another device: ignored", other_devices);
    }
    for (const auto& pair : config.measured_firmware) {
      RCLCPP_INFO(get_logger(), "Measured on this device: cutter %s, chassis %s", pair.cutter.c_str(),
                  pair.chassis.c_str());
    }
  }

  // The heartbeat carries local time; without TZ that is UTC in a container.
  void LogTimeZone() {
    const char* tz = std::getenv("TZ");  // NOLINT(concurrency-mt-unsafe): read once at start, nothing sets it
    std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char text[64];
    std::strftime(text, sizeof(text), "%H:%M %Z (UTC%z)", &local);
    if (tz == nullptr || *tz == '\0') {
      RCLCPP_WARN(get_logger(), "TZ is not set, the heartbeat sends %s", text);
    } else {
      RCLCPP_INFO(get_logger(), "Heartbeat in local time, TZ=%s: %s", tz, text);
    }
  }

  // Owns the port: reads telemetry, runs the control tick every 10 ms and writes all frames.
  void IoLoop() {
    mowbite_watch::Watch watch("tron_mcu_io", kWatchLimitS);
    uint8_t buffer[512];
    // The longest gap between two rounds since the last tick, for the log of a guard that fired.
    double stalled_s = 0;
    double next_tick = 0;
    double next_open = 0;
    double next_hold = 0;
    while (running_ && rclcpp::ok()) {
      watch.Sign();
      double now = MonotonicSeconds();
      stalled_s = std::max(stalled_s, now - io_alive_s_.load());
      io_alive_s_ = now;
      if (now >= next_hold) {
        next_hold = now + kHoldPollS;
        watch.Mark("hold file");
        PollHold();
      }
      watch.Mark("port");
      if (!port_.IsOpen() && now >= next_open) {
        next_open = now + 1.0;
        TryOpen();
      }
      if (port_.IsOpen()) {
        int wait_ms = std::clamp(static_cast<int>((next_tick - now) * 1000.0), 0, 5);
        ssize_t n = port_.Read(buffer, sizeof(buffer), wait_ms);
        if (n < 0) {
          RCLCPP_ERROR(get_logger(), "Read error on %s, closing", port_name_.c_str());
          Disconnect();
        } else if (n > 0) {
          HandleBytes(buffer, static_cast<size_t>(n));
        }
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }

      now = MonotonicSeconds();
      // Also while the port is closed: leases, the end of a silence and hw/end do not wait for the port.
      if (now >= next_tick) {
        next_tick = now + 0.01;
        stalled_s = std::max(stalled_s, now - io_alive_s_.load());
        // From here to the write a stall is short of the guard's time again.
        io_alive_s_ = now;
        std::vector<tron::SubPacket> packets;
        bool guarded;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          // Looked at right before the tick: what this round took in before a stall must not go out after the stop of
          // the guard.
          guarded = guard_fired_.exchange(false);
          if (guarded) control_.Call<&C::OnGuard>(now);
          packets = control_.Call<&C::Tick>(now, LocalWallClock());
          StoreGuardFrames();
        }
        if (guarded) {
          RCLCPP_ERROR(get_logger(), "I/O thread stalled %.2f s: the guard sent the stop and the blade off; the MCU "
                       "is treated as after a reopen", stalled_s);
        }
        stalled_s = 0;
        if (!read_only_ && port_.IsOpen()) Send(packets);
        EndIfDue(now);
        PublishButton();
        // The clear a measurement asked for, at once: its step times the board from it.
        if (ClearSeqChanged()) PublishLinkStats();
      }
      // So that the logic learns of a block before a blade request it refuses, not only at the next status tick.
      if (BlockChanged()) PublishStatus();
      PublishInputs();
    }
    SendShutdownFrames();
  }

  // The hold of an update and the firmware hold, from their files: they stand without the logic and right after a
  // restart.
  void PollHold() {
    if (!hold_watch_) return;
    const mowbite_hold::HoldView view = hold_watch_->Poll(MonotonicSeconds(), WallSeconds());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      control_.Call<&C::SetHold>(view.held);
    }
    if (view.SameAs(hold_logged_)) return;
    if (!view.firmware.empty()) {
      RCLCPP_WARN(get_logger(), "Held: %s; motion and blade blocked until it is", view.firmware.c_str());
    } else if (view.unreadable) {
      RCLCPP_ERROR(get_logger(), "Held: %s; motion and blade stay blocked until it is readable or gone",
                   view.error.c_str());
    } else if (view.held) {
      RCLCPP_INFO(get_logger(), "Held for an update until %lld (unix s): motion and blade blocked, charging goes on",
                  static_cast<long long>(view.until));
    } else if (hold_logged_.held) {
      RCLCPP_INFO(get_logger(), "Hold ended: motion and blade allowed again");
    }
    hold_logged_ = view;
  }

  // A mark from before this start: STOP was cleared during an emergency the driver no longer knows of.
  void CheckStopClearMark(const std::string& path) {
    if (path.empty() || read_only_) return;
    stop_clear_mark_.emplace(path);
    std::string error;
    switch (stop_clear_mark_->Check(error)) {
      case tron::StopClearMark::State::kAbsent: return;
      case tron::StopClearMark::State::kPresent:
        // Perhaps only in the page cache of a driver killed while writing it: written again before a clear frame.
        mark_present_ = true;
        RCLCPP_ERROR(get_logger(), "STOP was cleared on the MCU during an emergency before this start (%s): latched "
                     "until released", path.c_str());
        break;
      case tron::StopClearMark::State::kUnknown:
        RCLCPP_ERROR(get_logger(), "Cannot tell whether STOP was cleared during an emergency before this start (%s: "
                     "%s): latched until released", path.c_str(), error.c_str());
        break;
    }
    control_.Call<&C::LatchEmergency>(tron::kReasonHighLevel);
  }

  // The mark is written and synced by this driver before its first clear frame of STOP in an emergency, and goes
  // once it is released; on the mark thread, so that the frames wait for the disk and the I/O thread does not: the
  // core sends no such clear frame before SetStopClearMark(true).
  MarkJob MarkWanted() {
    const double now = MonotonicSeconds();
    if (now < next_mark_try_s_) return MarkJob::kNone;
    std::lock_guard<std::mutex> lock(mutex_);
    const tron::McuControlStatus status = control_.View().Status(now);
    if (status.stop_clear_mark_wanted) {
      // A failed write may leave the file as well.
      mark_present_ = true;
      return MarkJob::kWrite;
    }
    if (status.latched || !mark_present_) return MarkJob::kNone;
    // The core forgets the mark before the file goes: STOP of an emergency that begins meanwhile waits for a new one.
    control_.Call<&C::SetStopClearMark>(false);
    return MarkJob::kRemove;
  }

  void MarkDone(MarkJob job, bool ok, const std::string& error) {
    const bool write = job == MarkJob::kWrite;
    if (!ok) {
      next_mark_try_s_ = MonotonicSeconds() + kMarkRetryS;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "Cannot %s %s: %s", write ? "write" : "remove",
                            stop_clear_mark_->path().c_str(), error.c_str());
      return;
    }
    mark_present_ = write;
    if (!write) {
      RCLCPP_INFO(get_logger(), "Emergency released: mark %s removed", stop_clear_mark_->path().c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "STOP is cleared on the MCU during this emergency (mark %s)",
                stop_clear_mark_->path().c_str());
    std::lock_guard<std::mutex> lock(mutex_);
    control_.Call<&C::SetStopClearMark>(true);
  }

  bool BlockChanged() {
    std::lock_guard<std::mutex> lock(mutex_);
    return BlockOf(control_.View().Status(MonotonicSeconds())) != published_block_;
  }

  void TryOpen() {
    auto users = mowbite_serial::ProcessesUsing(port_name_);
    if (!users.empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "%s is open in another process (pid %d), not opening it",
                            port_name_.c_str(), users.front());
      return;
    }
    std::string error;
    bool opened;
    {
      std::lock_guard<std::mutex> lock(port_mutex_);
      opened = port_.Open(port_name_, 115200, error, read_only_);
    }
    if (!opened) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "Cannot open %s: %s", port_name_.c_str(), error.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      control_.Call<&C::OnConnected>(MonotonicSeconds());
      PublishCapabilities();
    }
    RCLCPP_INFO(get_logger(), "Opened %s", port_name_.c_str());
  }

  void Send(const std::vector<tron::SubPacket>& packets) {
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i < packets.size(); ++i) {
      std::vector<tron::SubPacket> parts{packets[i]};
      // A heartbeat right after a SpeedData goes in its frame (speed_heartbeat "frame").
      if (speed_frame_heartbeat_ && packets[i].module == static_cast<uint8_t>(tron::Module::kSpeed) &&
          i + 1 < packets.size() && packets[i + 1].type == static_cast<uint8_t>(tron::PacketType::kHeartbeat)) {
        parts.push_back(packets[++i]);
      }
      const std::vector<uint8_t> frame = tron::EncodeFrame(parts);
      if (journal_) journal_->Append(tx_stream_, mowbite_journal::kRawBytes, frame.data(), frame.size());
      if (one_write_) {
        bytes.insert(bytes.end(), frame.begin(), frame.end());
      } else if (!Write(frame)) {
        return;
      }
    }
    if (one_write_ && !bytes.empty()) Write(bytes);
  }

  bool Write(const std::vector<uint8_t>& bytes) {
    bool written;
    {
      std::lock_guard<std::mutex> lock(port_mutex_);
      // The guard wrote its stop since the tick these frames are from: they are dropped, the next tick takes it up.
      if (guard_fired_.load()) return false;
      written = port_.Write(bytes);
    }
    if (written) return true;
    RCLCPP_ERROR(get_logger(), "Write error on %s, closing", port_name_.c_str());
    Disconnect();
    return false;
  }

  void ClosePort() {
    std::lock_guard<std::mutex> lock(port_mutex_);
    port_.Close();
  }

  // The port is gone while the driver runs: the core blocks until it is back and the board heard.
  void Disconnect() {
    ClosePort();
    std::lock_guard<std::mutex> lock(mutex_);
    control_.Call<&C::OnDisconnected>();
    StoreGuardFrames();
  }

  // Under mutex_, so that a silence or the end empties them before the guard could write them.
  void StoreGuardFrames() {
    std::vector<uint8_t> bytes;
    for (const auto& packet : control_.View().GuardFrames()) {
      const std::vector<uint8_t> frame = tron::EncodeFrame({packet});
      bytes.insert(bytes.end(), frame.begin(), frame.end());
    }
    std::lock_guard<std::mutex> lock(guard_mutex_);
    guard_bytes_.swap(bytes);
  }

  // F1: without it a stalled I/O thread sends nothing, and the MCU keeps the last setpoint until the watch ends the
  // process and the next driver opens the port. Writes the guard frames repeat_count times, nothing else; the I/O
  // thread reports it and resets the control when it comes round again.
  void GuardLoop() {
    const tron::McuControlConfig config;
    int sent = 0;
    double next_s = 0;
    while (running_) {
      std::this_thread::sleep_for(kGuardLook);
      const double now = MonotonicSeconds();
      if (now - io_alive_s_.load() < kGuardAfterS) {
        sent = 0;
        continue;
      }
      if (sent >= config.repeat_count || now < next_s) continue;
      // A write that hangs keeps the port: then no frame gets through anyway.
      std::unique_lock<std::mutex> port_lock(port_mutex_, std::try_to_lock);
      if (!port_lock.owns_lock() || !port_.IsOpen()) continue;
      std::vector<uint8_t> bytes;
      {
        std::lock_guard<std::mutex> lock(guard_mutex_);
        bytes = guard_bytes_;
      }
      ++sent;
      next_s = now + config.repeat_interval_s;
      if (bytes.empty()) continue;
      // Set under the port lock before the write: a frame of the stalled tick cannot follow it (Write).
      guard_fired_ = true;
      port_.Write(bytes);
    }
  }

  void SendShutdownFrames() {
    if (!port_.IsOpen()) return;
    bool ended;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ended = control_.View().Status(MonotonicSeconds()).ended;
    }
    // After hw/end no byte goes out, as after a crash.
    if (read_only_ || ended) {
      ClosePort();
      return;
    }
    // The stop and the blade off, several times: after them no host is left. Also after the guard wrote them.
    guard_fired_ = false;
    std::vector<tron::SubPacket> packets;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      packets = control_.View().Farewell();
    }
    const tron::McuControlConfig config;
    for (int i = 0; i < config.repeat_count && port_.IsOpen(); ++i) {
      if (i > 0) std::this_thread::sleep_for(std::chrono::duration<double>(config.repeat_interval_s));
      Send(packets);
    }
    ClosePort();
  }

  void HandleBytes(const uint8_t* data, size_t length) {
    if (journal_) journal_->Append(rx_stream_, mowbite_journal::kRawBytes, data, length);
    std::vector<tron::MeasuredSpeed> speeds;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      double now = MonotonicSeconds();
      for (const auto& frame : parser_.Push(data, length)) {
        control_.Call<&C::OnFrame>();
        for (const auto& packet : frame) {
          CountPacket(packet);
          if (packet.type != static_cast<uint8_t>(tron::PacketType::kMcuToHost)) continue;
          if (packet.module == static_cast<uint8_t>(Module::kSpeed)) {
            if (auto speed = tron::DecodeSpeed(packet.payload)) {
              control_.Call<&C::OnWheelSpeed>(speed->linear, speed->angular, now);
              speeds.push_back(*speed);
            } else {
              ++decode_errors_;
            }
          } else {
            HandleTelemetry(packet, now);
          }
        }
      }
    }
    for (const auto& speed : speeds) PublishTwist(speed);
  }

  // Called with mutex_ held. Frames from the MCU of a module it sends, others by their id (type << 8 | module for
  // another type than MCU to host).
  void CountPacket(const tron::SubPacket& packet) {
    const bool from_mcu = packet.type == static_cast<uint8_t>(tron::PacketType::kMcuToHost);
    if (const char* name = from_mcu ? McuModuleName(packet.module) : nullptr) {
      ++module_frames_[name];
      return;
    }
    ++unknown_frames_;
    const uint16_t id = from_mcu ? packet.module : static_cast<uint16_t>(packet.type << 8 | packet.module);
    if (unknown_ids_.count(id) || unknown_ids_.size() < kUnknownIdsMax) ++unknown_ids_[id];
  }

  // Called with mutex_ held.
  void HandleTelemetry(const tron::SubPacket& packet, double now) {
    switch (static_cast<Module>(packet.module)) {
      case Module::kSensor:
        if (auto info = tron::DecodeSensorInfo(packet.payload)) {
          control_.Call<&C::OnSensorInfo>(*info, now);
          if (info->cutter_size != sensor_.cutter_size) {
            RCLCPP_INFO(get_logger(), "Mowing deck: %u (1 small, 2 large)", info->cutter_size);
          }
          sensor_ = *info;
        } else {
          ++decode_errors_;
        }
        break;
      case Module::kBattery:
        if (auto battery = tron::DecodeBattery(packet.payload)) {
          control_.Call<&C::OnDockContactSample>(battery->dock_ok == 1);
          battery_ = *battery;
          battery_s_ = now;
        } else {
          ++decode_errors_;
        }
        break;
      case Module::kMotors:
        if (auto motors = tron::DecodeMotors(packet.payload)) {
          if (motors->cutter.status < 0 && motors_.cutter.status >= 0) {
            RCLCPP_ERROR(get_logger(), "Blade motor fault: %s (%d), blade off and refused until the fault clears",
                         MotorFaultText(motors->cutter.status), motors->cutter.status);
          }
          motors_ = *motors;
          motors_s_ = now;
          control_.Call<&C::OnBladeRpm>(motors->cutter.rpm, now);
          control_.Call<&C::OnBladeMotorStatus>(motors->cutter.status);
          control_.Call<&C::OnDriveMotors>(motors->left, motors->right, now);
        } else {
          ++decode_errors_;
        }
        break;
      case Module::kVersion:
        if (auto versions = tron::DecodeVersionInfo(packet.payload)) {
          CheckVersions(*versions);
        } else {
          ++decode_errors_;
        }
        break;
      case Module::kBmsVersion:
        if (auto bms = tron::DecodeBmsVersion(packet.payload)) {
          std::string version = VersionString(*bms);
          if (version != bms_version_) {
            bms_version_ = version;
            PublishCapabilities();
          }
        } else {
          ++decode_errors_;
        }
        break;
      case Module::kLog: RCLCPP_INFO(get_logger(), "MCU log: %s", tron::DecodeLog(packet.payload).c_str()); break;
      case Module::kUptime:
      case Module::kCalibration: break;
      default:
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 10000, "Unhandled MCU module %d with %zu bytes",
                              packet.module, packet.payload.size());
    }
  }

  // Called with mutex_ held.
  void CheckVersions(const tron::VersionInfo& versions) {
    std::string cutter = tron::VersionString(versions.cutter_board);
    std::string chassis = tron::VersionString(versions.chassis_board);
    const bool changed = cutter != cutter_version_ || chassis != chassis_version_;
    if (changed) {
      RCLCPP_INFO(get_logger(), "MCU versions: cutter %s, chassis %s", cutter.c_str(), chassis.c_str());
      cutter_version_ = cutter;
      chassis_version_ = chassis;
    }
    const bool ok = control_.Call<&C::OnVersions>(versions);
    const tron::FirmwareSource source = control_.View().Status(MonotonicSeconds()).firmware_source;
    if (changed || source != published_source_) PublishCapabilities();
    if (!ok) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000,
                            "MCU firmware %s: cutter %s, chassis %s (listed: %s); motion and blade stay blocked",
                            source == tron::FirmwareSource::kOlder ? "older than listed, update it first"
                                                                    : "neither listed nor measured on this device",
                            cutter.c_str(), chassis.c_str(), listed_text_.c_str());
    }
  }

  void PublishTwist(const tron::MeasuredSpeed& speed) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = speed.linear * measured_linear_scale_;
    msg.twist.angular.z = speed.angular * measured_angular_scale_;
    twist_pub_->publish(msg);
  }

  // The STOP gesture the last tick reported, once.
  void PublishButton() {
    tron::StopEvent event;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      event = control_.View().Status(MonotonicSeconds()).stop_event;
    }
    if (event.seq == published_stop_seq_) return;
    published_stop_seq_ = event.seq;
    mowbite_msgs::msg::ButtonEvent msg;
    msg.stamp = now();
    msg.button = mowbite_msgs::msg::ButtonEvent::BUTTON_STOP;
    msg.press = static_cast<uint8_t>(event.press);
    msg.latch_count = event.latch_count;
    switch (event.press) {
      case tron::StopPress::kHeld: RCLCPP_INFO(get_logger(), "STOP held: let go to release"); break;
      case tron::StopPress::kLong: RCLCPP_INFO(get_logger(), "STOP let go: release (latch_count %u)", msg.latch_count); break;
      case tron::StopPress::kCanceled: RCLCPP_INFO(get_logger(), "STOP press canceled, no release"); break;
      case tron::StopPress::kNone: return;
    }
    button_pub_->publish(msg);
  }

  // Called with mutex_ held, or before the I/O thread starts.
  void PublishCapabilities() {
    mowbite_msgs::msg::HardwareCapabilities msg;
    msg.platform = "airseekers_tron";
    auto add_firmware = [&msg](const char* board, const std::string& version) {
      diagnostic_msgs::msg::KeyValue entry;
      entry.key = board;
      entry.value = version;
      msg.firmware.push_back(entry);
    };
    add_firmware("cutter", cutter_version_);
    add_firmware("chassis", chassis_version_);
    add_firmware("bms", bms_version_);
    // The MCU holds about 3000 rpm whatever percent the cutter frame names (30 and 100 measured).
    msg.blade_speed_control = false;
    msg.blade_height_control = true;
    msg.blade_height_min_mm = tron::kMinCutterHeightMm;
    msg.blade_height_max_mm = tron::kMaxCutterHeightMm;
    msg.blade_height_default_mm = mow_height_mm_;
    msg.blade_lease_max_s = static_cast<float>(blade_lease_max_s_);
    // The driver sends Charge itself after a debounced dock contact.
    msg.host_charge_control = false;
    msg.charge_stop = !read_only_;
    msg.rain_sensor = true;
    msg.separate_bumpers = true;
    msg.wheel_ticks = false;
    msg.wheel_ticks_per_m = tron::kMcuTicksPerMeter;
    msg.wheel_distance = tron::kMcuWheelDistance;
    msg.imu_source = "tron_imu";
    msg.gnss_source = "tron_gnss";
    msg.gnss_receiver_time = true;
    // 0 lets nothing move.
    msg.max_linear_speed = read_only_ ? 0.0f : tron::kMaxLinearSpeed;
    msg.max_angular_speed = read_only_ ? 0.0f : tron::kMaxAngularSpeed;
    if (stop_release_) {
      msg.stop_release_free_s = static_cast<float>(tron::kStopReleaseFreeS);
      msg.stop_release_hold_s = static_cast<float>(tron::kStopReleaseHoldS);
      msg.stop_release_max_hold_s = static_cast<float>(tron::kStopReleaseMaxHoldS);
    }
    msg.button_hold_s = static_cast<float>(button_hold_s_);
    msg.blade_allowed = blade_allowed_;
    msg.silence_max_s = static_cast<float>(silence_max_s_);
    msg.driver_end = !read_only_;
    msg.failsafe_without_host_s = static_cast<float>(failsafe_without_host_s_);
    msg.safety_measurement_date = safety_measurement_date_;
    msg.silence_last_setpoint_max_s = static_cast<float>(silence_last_setpoint_max_s_);
    published_source_ = control_.View().Status(MonotonicSeconds()).firmware_source;
    msg.firmware_source = tron::FirmwareSourceText(published_source_);
    msg.device_hash = device_hash_;
    msg.obstacle_sources = obstacle_sources_;
    msg.obstacle_watch_sources = obstacle_watch_sources_;
    msg.camera_shots = camera_shots_;
    msg.standby = standby_;
    msg.obstacle_mode_max =
        obstacle_sources_.empty() ? 0 : static_cast<uint8_t>(std::clamp<int64_t>(obstacle_mode_max_, 0, 3));
    if (!obstacle_sources_.empty()) msg.obstacle_sensitivities = obstacle_sensitivities_;
    capabilities_pub_->publish(msg);
  }

  mowbite_msgs::msg::MotorState MotorMessage(const tron::MotorInfo& motor, bool fresh, double current_scale) const {
    mowbite_msgs::msg::MotorState msg;
    msg.ok = fresh;
    if (!fresh) return msg;
    msg.rpm = motor.rpm;
    msg.current = static_cast<float>(motor.current_raw * current_scale);
    msg.temperature = motor.temperature_c;
    msg.status = motor.status;
    return msg;
  }

  // hw/inputs at the start and with every change of an input; only the I/O thread calls it.
  void PublishInputs() {
    std::array<tron::McuInput, 4> inputs;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      inputs = control_.View().Inputs(MonotonicSeconds());
    }
    uint8_t active = 0;
    for (size_t i = 0; i < inputs.size(); i++) active |= static_cast<uint8_t>(inputs[i].active << i);
    if (published_inputs_ == active) return;
    published_inputs_ = active;
    mowbite_msgs::msg::HardwareInputs msg;
    msg.stamp = now();
    for (const auto& input : inputs) {
      mowbite_msgs::msg::HardwareInput line;
      line.name = input.name;
      line.role = input.name;
      line.reason = input.reason;
      line.active = input.active;
      line.assigned = true;
      line.held = input.held;
      line.active_high = true;
      msg.inputs.push_back(line);
    }
    inputs_pub_->publish(msg);
  }

  // Called by the timer and by the I/O thread, one at a time, so that the messages go out in the order they were made.
  void PublishStatus() {
    std::lock_guard<std::mutex> publish_lock(publish_mutex_);
    HardwareStatus msg;
    msg.stamp = now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      double now_s = MonotonicSeconds();
      const auto state = control_.View().Status(now_s);
      published_block_ = BlockOf(state);
      msg.emergency = state.blocked;
      msg.emergency_latched = state.latched;
      msg.emergency_reason = state.emergency_reason;
      msg.latch_count = state.latch_count;
      const uint32_t added = state.emergency_reason & ~logged_reason_;
      logged_reason_ = state.emergency_reason;
      // Before its first sample the IMU only blocks, that is no gap.
      if ((added & tron::kReasonImuTimeout) && imu_seen_) {
        RCLCPP_ERROR(get_logger(), "No IMU sample for %.1f s: motion and blade blocked until released", imu_timeout_s_);
      }
      if (added & tron::kReasonBoardNotHeard) {
        RCLCPP_ERROR(get_logger(), "No valid frame on %s since it opened: nothing sent, motion and blade blocked",
                     port_name_.c_str());
      }
      if (state.measuring != measuring_logged_) {
        measuring_logged_ = state.measuring;
        if (state.measuring) {
          RCLCPP_WARN(get_logger(), "Firmware measurement: cutter %s, chassis %s may drive, each wheel up to %.2f m/s",
                      cutter_version_.c_str(), chassis_version_.c_str(), tron::kMeasureMaxWheelSpeed);
        } else {
          RCLCPP_WARN(get_logger(), "Firmware measurement ended: stop, blade off, latched");
        }
      }
      if (added & tron::kReasonMowerNotStopped) {
        if (state.blade_turning) {
          RCLCPP_ERROR(get_logger(), "Blade still at %d rpm after it was switched off%s: blocked, off sent again",
                       motors_.cutter.rpm, state.blade_silent ? " by its last report, none comes any more" : "");
        }
        if (state.wheels_turning) {
          RCLCPP_ERROR(get_logger(), "Wheels %s after the stop: blocked, stop sent again",
                       state.wheels_silent ? "not reported" : "still turning");
        }
        if (!state.blade_turning && !state.wheels_turning) {
          RCLCPP_ERROR(get_logger(), "Blade or wheels still turned after they were stopped: blocked");
        }
      }
      msg.telemetry_ok = !state.telemetry_stale;
      msg.hold = state.held;
      msg.lift = state.lift;
      msg.stop = state.stop;
      msg.bumper = state.bumper;
      msg.bumper_left = msg.telemetry_ok && sensor_.bumper_left;
      msg.bumper_right = msg.telemetry_ok && sensor_.bumper_right;
      msg.rain = msg.telemetry_ok && sensor_.rain;
      msg.dock_contact = state.dock_contact;
      if (state.dock_contact_unknown != dock_unknown_logged_) {
        dock_unknown_logged_ = state.dock_contact_unknown;
        if (state.dock_contact_unknown) {
          RCLCPP_ERROR(get_logger(), "No battery report for %.0f s: the dock contact is unknown, the blade is refused "
                       "and nothing is charged until one comes", tron::kDockSampleMaxAgeS);
        } else {
          RCLCPP_INFO(get_logger(), "Battery reports are back: the dock contact is known again");
        }
      }
      msg.moving = state.moving;
      msg.blade_on = state.blade_on;
      msg.blade_off_reason = static_cast<uint8_t>(state.blade_off_reason);
      msg.wheels_at_rest = state.wheels_at_rest;
      msg.blade_at_rest = state.blade_at_rest;
      msg.blade_runs_down = state.blade_runs_down;
      if (state.drive_held != drive_held_logged_) {
        drive_held_logged_ = state.drive_held;
        if (state.drive_held) {
          RCLCPP_WARN(get_logger(), "Drive board keeps current at rest: left %d, right %d raw, %d and %d C",
                      motors_.left.current_raw, motors_.right.current_raw, motors_.left.temperature_c,
                      motors_.right.temperature_c);
        }
      }
      if (state.drive_hold_clears != drive_hold_clears_logged_) {
        drive_hold_clears_logged_ = state.drive_hold_clears;
        RCLCPP_WARN(get_logger(), "Drive current at rest: stop and clear sent (%u since the start)",
                    state.drive_hold_clears);
      }
      if (state.blade_on != blade_on_logged_) {
        blade_on_logged_ = state.blade_on;
        if (state.blade_on) {
          RCLCPP_INFO(get_logger(), "Blade on");
        } else if (state.blade_off_reason == tron::BladeOffReason::kLeaseExpired) {
          RCLCPP_WARN(get_logger(), "Blade off: lease expired without renewal");
        } else {
          RCLCPP_INFO(get_logger(), "Blade off: %s", BladeOffText(state.blade_off_reason));
        }
      }

      if (battery_s_ && now_s - *battery_s_ < kReportMaxAge) {
        // The battery report carries the contact.
        msg.dock_contact_raw = state.dock_contact_raw;
        msg.battery_source = HardwareStatus::BATTERY_SOURCE_BMS;
        msg.battery_voltage = static_cast<float>(battery_.voltage_v);
        msg.battery_current = static_cast<float>(battery_.current_a);
        msg.battery_percentage = battery_.percentage;
        msg.battery_temperature = battery_.temperature_c;
        msg.battery_error_bits = battery_.error_bits;
      }

      bool motors_ok = motors_s_ && now_s - *motors_s_ < kReportMaxAge;
      // Cutter current comes in 10 mA steps.
      msg.blade_motor = MotorMessage(motors_.cutter, motors_ok, 0.01);
      msg.left_motor = MotorMessage(motors_.left, motors_ok, drive_current_scale_);
      msg.right_motor = MotorMessage(motors_.right, motors_ok, drive_current_scale_);

      const auto& stats = parser_.Stats();
      msg.link_messages_ok = stats.frames;
      msg.link_errors = stats.checksum_errors + stats.length_errors + stats.escape_errors + stats.overflows;
    }
    status_pub_->publish(msg);
  }

  void OnFirmwareMeasure(const mowbite_msgs::msg::FirmwareMeasure& msg) {
    std::string cutter, chassis;
    for (const auto& entry : msg.firmware) {
      if (entry.key == "cutter") cutter = entry.value;
      if (entry.key == "chassis") chassis = entry.value;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    control_.Call<&C::OnFirmwareMeasure>(msg.active, cutter, chassis, msg.device_hash, msg.clear_seq,
                                         msg.blade_removed, MonotonicSeconds());
  }

  bool ClearSeqChanged() {
    std::lock_guard<std::mutex> lock(mutex_);
    return control_.View().Status(MonotonicSeconds()).clear_seq != published_clear_seq_;
  }

  // hw/link_stats: by the timer and by the I/O thread after a clear.
  void PublishLinkStats() {
    std::lock_guard<std::mutex> publish_lock(link_stats_mutex_);
    mowbite_msgs::msg::LinkStats msg;
    const rclcpp::Time stamp = now();
    msg.stamp = stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto& stats = parser_.Stats();
      // A frame that failed its check on the wire: checksum, escape or an overlong frame.
      msg.checksum_errors = stats.checksum_errors + stats.escape_errors + stats.overflows;
      msg.length_errors = stats.length_errors + decode_errors_;
      msg.unknown_frames = unknown_frames_;
      for (const auto& [name, count] : module_frames_) {
        msg.modules.push_back(name);
        msg.frames.push_back(count);
      }
      for (const auto& [id, count] : unknown_ids_) {
        msg.unknown_ids.push_back(id);
        msg.unknown_counts.push_back(count);
      }
      const double now_s = MonotonicSeconds();
      const auto state = control_.View().Status(now_s);
      msg.clear_seq = state.clear_seq;
      published_clear_seq_ = state.clear_seq;
      if (state.clear_s) msg.clear_stamp = stamp - rclcpp::Duration::from_seconds(now_s - *state.clear_s);
    }
    link_stats_pub_->publish(msg);
  }

  void OnCmdVel(const geometry_msgs::msg::Twist& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    control_.Call<&C::OnCmdVel>(static_cast<float>(msg.linear.x), static_cast<float>(msg.angular.z),
                                MonotonicSeconds());
  }

  void OnImu(const sensor_msgs::msg::Imu& msg) {
    const auto& q = msg.orientation;
    const auto& a = msg.linear_acceleration;
    std::optional<std::array<double, 4>> orientation;
    if (msg.orientation_covariance[0] >= 0) orientation = {q.x, q.y, q.z, q.w};
    const auto counts =
        tron::ImuCountsFromSample(orientation, {a.x, a.y, a.z}, imu_pitch_offset_deg_, imu_roll_offset_deg_);
    if (!counts) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000,
                            "IMU sample with a value that is not finite: not forwarded, it does not count as a sample");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    control_.Call<&C::OnImu>(*counts, MonotonicSeconds());
    imu_seen_ = true;
  }

  void OnEmergency(const mowbite_msgs::srv::SetEmergency::Request& req,
                   mowbite_msgs::srv::SetEmergency::Response& res) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (req.latch) {
      const uint32_t bits = req.bits ? req.bits : tron::kReasonHighLevel;
      if (bits & ~tron::kHostLatchReasons) {
        RCLCPP_ERROR(get_logger(), "Refused to latch with reason bits 0x%x: %s", bits,
                     mowbite_hold::kHostLatchRefusal);
        res.success = false;
        res.message = mowbite_hold::kHostLatchRefusal;
        return;
      }
      RCLCPP_WARN(get_logger(), "Emergency latched by request (bits 0x%x): %s", bits, req.reason.c_str());
      control_.Call<&C::LatchEmergency>(bits);
      res.message = "latched";
    } else {
      if (!control_.Call<&C::ReleaseEmergency>(MonotonicSeconds(), req.latch_count)) {
        const auto state = control_.View().Status(MonotonicSeconds());
        const bool silent = state.silent || state.ended;
        RCLCPP_WARN(get_logger(), "Emergency release refused (%s): %s", req.reason.c_str(),
                    silent ? "hw/silence or hw/end, the latch changes" : "another reason latched since");
        res.success = false;
        res.message = silent ? "the driver is silent and latches again at its end"
                             : "another reason latched since the press";
        res.code = silent ? "SILENT" : "LATCH_CHANGED";
        return;
      }
      RCLCPP_INFO(get_logger(), "Emergency release requested: %s", req.reason.c_str());
      res.message = "release requested";
    }
    res.success = true;
  }

  void OnBlade(const mowbite_msgs::srv::SetBlade::Request& req, mowbite_msgs::srv::SetBlade::Response& res) {
    tron::BladeRequest request;
    request.on = req.on;
    request.speed_percent = req.speed_percent;
    request.height_mm = req.height_mm;
    request.lease_s = req.lease_s;
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = control_.Call<&C::SetBlade>(request, MonotonicSeconds(), &res.emergency_reason);
    res.success = result == tron::BladeResult::kOk;
    res.message = tron::BladeResultText(result);
    if (result == tron::BladeResult::kMotorFault) {
      const int status = motors_.cutter.status;
      res.message += std::string(": ") + MotorFaultText(status) + " (" + std::to_string(status) + ")";
    }
    if (!res.success) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Blade request refused: %s", res.message.c_str());
    }
  }

  // Charging follows the contact; the host only stops it, before leaving the station, or allows it again.
  void OnCharge(const mowbite_msgs::srv::SetCharge::Request& req, mowbite_msgs::srv::SetCharge::Response& res) {
    if (read_only_) {
      res.success = false;
      res.message = "read only: nothing goes to the MCU";
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      control_.Call<&C::SetCharging>(req.on, MonotonicSeconds());
    }
    if (req.on) {
      RCLCPP_INFO(get_logger(), "Charging allowed again: Charge 1 while there is dock contact");
      res.message = "charging follows the dock contact";
    } else {
      RCLCPP_INFO(get_logger(), "Charging off on request: Charge 0, no Charge 1 until the contact ends");
      res.message = "charging off";
    }
    res.success = true;
  }

  void OnSilence(const std::shared_ptr<rmw_request_id_t>& header,
                 const mowbite_msgs::srv::SilenceDriver::Request& req) {
    mowbite_msgs::srv::SilenceDriver::Response res;
    if (read_only_) {
      res.message = "read only: nothing goes to the MCU";
      res.code = "READ_ONLY";
      silence_srv_->send_response(*header, res);
      return;
    }
    tron::HostTestRefusal refusal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double seconds = static_cast<double>(req.seconds);
      if (req.last_setpoint) {
        // The blade may not be on with it: the silence starts after a setpoint, not after a blade on frame.
        refusal = req.blade ? tron::HostTestRefusal::kLastSetpoint
                            : control_.Call<&C::SilenceLastSetpoint>(seconds, MonotonicSeconds());
      } else if (req.blade) {
        refusal = control_.Call<&C::SilenceWithBlade>(seconds, MonotonicSeconds());
      } else {
        refusal = control_.Call<&C::Silence>(seconds, MonotonicSeconds());
      }
      StoreGuardFrames();
    }
    if (refusal != tron::HostTestRefusal::kNone) {
      res.code = tron::HostTestRefusalCode(refusal);
      res.message = "silence refused: " + res.code;
      RCLCPP_WARN(get_logger(), "hw/silence %.2f s refused: %s", req.seconds, res.code.c_str());
      silence_srv_->send_response(*header, res);
      return;
    }
    RCLCPP_WARN(get_logger(), "hw/silence%s: no frame to the MCU for %.2f s, then latched with blade off and stop",
                req.last_setpoint ? " after a setpoint" : req.blade ? " with the blade" : "", req.seconds);
    silence_answer_ = header;
    if (!AnswerSilence()) {
      silence_answer_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {
        if (AnswerSilence()) silence_answer_timer_->cancel();
      });
    }
  }

  // Sends the waiting hw/silence answer once its silence began or its arming ran out; false while it waits.
  bool AnswerSilence() {
    if (!silence_answer_) return true;
    tron::McuControlStatus state;
    double mono;
    rclcpp::Time stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mono = MonotonicSeconds();
      stamp = now();
      state = control_.View().Status(mono);
    }
    mowbite_msgs::srv::SilenceDriver::Response res;
    if (state.silent_from_s) {
      res.success = true;
      res.message = "silent";
      res.silent_from = stamp - rclcpp::Duration::from_seconds(mono - *state.silent_from_s);
    } else if (state.silent) {
      res.success = true;
      res.message = "silent";
    } else if (state.silence_armed) {
      return false;
    } else {
      res.code = "NOT_STARTED";
      res.message = "silence refused: no setpoint to go silent after";
      RCLCPP_WARN(get_logger(), "hw/silence did not start: no setpoint within the arming time");
    }
    silence_srv_->send_response(*silence_answer_, res);
    silence_answer_.reset();
    return true;
  }

  void OnEnd(mowbite_msgs::srv::EndDriver::Response& res) {
    if (read_only_) {
      res.message = "read only: nothing goes to the MCU";
      res.code = "READ_ONLY";
      return;
    }
    const double wait_s = kEndAnswerS + (journal_ ? journal_->options().flush_s : 0.0);
    tron::HostTestRefusal refusal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      refusal = control_.Call<&C::End>();
      StoreGuardFrames();
      // A second call does not put the end off.
      if (refusal == tron::HostTestRefusal::kNone && !end_at_s_) end_at_s_ = MonotonicSeconds() + wait_s;
    }
    if (refusal != tron::HostTestRefusal::kNone) {
      res.code = tron::HostTestRefusalCode(refusal);
      res.message = "end refused: " + res.code;
      RCLCPP_WARN(get_logger(), "hw/end refused: %s", res.code.c_str());
      return;
    }
    RCLCPP_ERROR(get_logger(), "hw/end: no frame to the MCU from now on, exit code %d in %.1f s", kEndExitCode, wait_s);
    res.success = true;
    res.message = "ending";
  }

  // After hw/end, once its answer and the journal are out: ends like a crash, without destructors or frames.
  void EndIfDue(double now) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!end_at_s_ || now < *end_at_s_) return;
    }
    RCLCPP_ERROR(get_logger(), "hw/end: exit %d", kEndExitCode);
    std::fflush(stdout);
    std::fflush(stderr);
    std::_Exit(kEndExitCode);
  }

  // One PublishStatus at a time; taken before mutex_, never while mutex_ is held.
  std::mutex publish_mutex_;
  std::mutex mutex_;
  // Null without journal_dir.
  mowbite_journal::Journal* journal_;
  uint16_t rx_stream_ = 0;
  uint16_t tx_stream_ = 0;
  mowbite_journal::Journaled<tron::McuControl> control_;
  mowbite_journal::JournalWatch journal_watch_;
  tron::FrameParser parser_;
  tron::SensorInfo sensor_;
  tron::BatteryInfo battery_;
  std::optional<double> battery_s_;
  tron::MotorsInfo motors_;
  std::optional<double> motors_s_;
  std::string cutter_version_;
  std::string chassis_version_;
  // The firmware lists of the configuration as text, for the log.
  std::string listed_text_;
  std::string device_hash_;
  tron::FirmwareSource published_source_ = tron::FirmwareSource::kUnknown;
  bool measuring_logged_ = false;
  // hw/link_stats, under mutex_: frames per module, decode failures, unknown modules.
  std::map<std::string, uint64_t> module_frames_;
  uint64_t decode_errors_ = 0;
  uint64_t unknown_frames_ = 0;
  std::map<uint16_t, uint64_t> unknown_ids_;
  uint32_t published_clear_seq_ = 0;
  std::mutex link_stats_mutex_;
  std::string bms_version_;

  std::optional<mowbite_hold::HoldWatch> hold_watch_;
  // Empty without stop_clear_mark or read only.
  std::optional<tron::StopClearMark> stop_clear_mark_;
  // The file may be there: removed after the release. With next_mark_try_s_ only for the mark thread after the start.
  bool mark_present_ = false;
  double next_mark_try_s_ = 0;
  // What PollHold logged last, only for the I/O thread after the start.
  mowbite_hold::HoldView hold_logged_;

  mowbite_serial::SerialPort port_;
  std::string port_name_;
  std::atomic<bool> running_{true};
  std::thread io_thread_;
  // F1: the guard thread, the last time the I/O thread came round, the frames it writes and whether it did.
  std::thread guard_thread_;
  // Writes and removes the STOP clear mark.
  std::optional<tron::StopClearMarkThread> mark_thread_;
  std::atomic<double> io_alive_s_{0.0};
  std::mutex guard_mutex_;
  std::vector<uint8_t> guard_bytes_;
  std::atomic<bool> guard_fired_{false};
  // Open, write and close of the port, so that the guard never writes into a frame or a closed port.
  std::mutex port_mutex_;
  std::unique_ptr<mowbite_watch::Attached> watch_;

  bool read_only_;
  // With speed_heartbeat all frames of a tick in one write; "frame" (measurement): a heartbeat in its SpeedData's.
  bool one_write_ = false;
  bool speed_frame_heartbeat_ = false;
  bool stop_release_;
  // seq of the last StopEvent published, only for the I/O thread.
  uint32_t published_stop_seq_ = 0;
  double blade_lease_max_s_;
  // mow_height_mm as the codec sends it.
  uint16_t mow_height_mm_;
  double failsafe_without_host_s_;
  double silence_max_s_;
  double silence_last_setpoint_max_s_;
  double button_hold_s_;
  bool blade_allowed_;
  // When the process ends after hw/end, under mutex_.
  std::optional<double> end_at_s_;
  std::string safety_measurement_date_;
  std::vector<std::string> obstacle_sources_;
  std::vector<std::string> obstacle_watch_sources_;
  bool camera_shots_ = false;
  bool standby_ = false;
  int64_t obstacle_mode_max_ = 1;
  std::vector<std::string> obstacle_sensitivities_;
  bool blade_on_logged_ = false;
  bool dock_unknown_logged_ = false;
  bool drive_held_logged_ = false;
  uint32_t drive_hold_clears_logged_ = 0;
  uint32_t logged_reason_ = 0;
  // BlockOf the last hw/status, under mutex_.
  uint64_t published_block_ = 0;
  // One bit per input of the last hw/inputs, none before the first; only for the I/O thread.
  std::optional<uint8_t> published_inputs_;
  double imu_timeout_s_;
  bool imu_seen_ = false;
  double measured_linear_scale_;
  double measured_angular_scale_;
  double drive_current_scale_;
  double imu_roll_offset_deg_;
  double imu_pitch_offset_deg_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<HardwareStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr capabilities_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::LinkStats>::SharedPtr link_stats_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::FirmwareMeasure>::SharedPtr firmware_measure_sub_;
  rclcpp::Publisher<mowbite_msgs::msg::ButtonEvent>::SharedPtr button_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::HardwareInputs>::SharedPtr inputs_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Service<mowbite_msgs::srv::SetEmergency>::SharedPtr emergency_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetBlade>::SharedPtr blade_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetCharge>::SharedPtr charge_srv_;
  rclcpp::Service<mowbite_msgs::srv::SilenceDriver>::SharedPtr silence_srv_;
  // The request whose answer waits for the begin of its silence; only the executor touches it.
  std::shared_ptr<rmw_request_id_t> silence_answer_;
  rclcpp::TimerBase::SharedPtr silence_answer_timer_;
  rclcpp::Subscription<mowbite_msgs::msg::SetupMotion>::SharedPtr setup_motion_sub_;
  rclcpp::Service<mowbite_msgs::srv::EndDriver>::SharedPtr end_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr journal_timer_;
  rclcpp::TimerBase::SharedPtr link_stats_timer_;
};

}  // namespace tron_mcu

RCLCPP_COMPONENTS_REGISTER_NODE(tron_mcu::McuNode)
