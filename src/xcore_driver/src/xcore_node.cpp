#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>

#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/gnss_fix.hpp>
#include <mowbite_msgs/msg/gnss_quality.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/hardware_inputs.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/rtcm.hpp>
#include <mowbite_msgs/msg/sensor_spec.hpp>
#include <mowbite_msgs/msg/sensor_value.hpp>
#include <mowbite_msgs/msg/setup_motion.hpp>
#include <mowbite_msgs/msg/sound_play.hpp>
#include <mowbite_msgs/msg/sound_state.hpp>
#include <mowbite_msgs/msg/sound_tone.hpp>
#include <mowbite_msgs/srv/end_driver.hpp>
#include <mowbite_msgs/srv/set_blade.hpp>
#include <mowbite_msgs/srv/set_charge.hpp>
#include <mowbite_msgs/srv/set_emergency.hpp>
#include <mowbite_msgs/srv/silence_driver.hpp>
#include <mowbite_msgs/srv/sound_file.hpp>
#include <mowbite_hold/hold.h>
#include <mowbite_watch/attach.h>
#include <mowbite_watch/watch.h>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <thread>

#include "mowbite_gnss/geodesy.h"
#include "mowbite_gnss/gga.h"
#include "xcore_driver/gnss.h"
#include "xcore_driver/input_config.h"
#include "xcore_driver/link.h"
#include "xcore_driver/services.h"
#include "xcore_driver/udp.h"
#include "xcore_driver/xcore_control.h"
#include "xcore_driver/xcore_io.h"

#ifndef XCORE_MEASUREMENT_BUILD
#define XCORE_MEASUREMENT_BUILD 0
#endif

namespace xcore_driver {

namespace {

using mowbite_msgs::msg::GnssFix;
using mowbite_msgs::msg::GnssQuality;
using mowbite_msgs::msg::HardwareStatus;
using xcore::Bytes;
using xcore::Section;

// The core numbers its reasons like the contract.
static_assert(xcore::kReasonLatch == HardwareStatus::REASON_LATCH);
static_assert(xcore::kReasonTimeoutInputs == HardwareStatus::REASON_TIMEOUT_INPUTS);
static_assert(xcore::kReasonStop == HardwareStatus::REASON_STOP);
static_assert(xcore::kReasonLift == HardwareStatus::REASON_LIFT);
static_assert(xcore::kReasonCollision == HardwareStatus::REASON_COLLISION);
static_assert(xcore::kReasonHighLevel == HardwareStatus::REASON_HIGH_LEVEL);
static_assert(xcore::kReasonFirmwareIncompatible == HardwareStatus::REASON_FIRMWARE_INCOMPATIBLE);
static_assert(xcore::kReasonTilt == HardwareStatus::REASON_TILT);
static_assert(xcore::kReasonFence == HardwareStatus::REASON_FENCE);
static_assert(xcore::kReasonStuck == HardwareStatus::REASON_STUCK);
static_assert(mowbite_hold::kReasonUnexpectedRestart == HardwareStatus::REASON_UNEXPECTED_RESTART);
static_assert(xcore::kReasonMowerNotStopped == HardwareStatus::REASON_MOWER_NOT_STOPPED);
static_assert(xcore::kReasonWheelRunaway == HardwareStatus::REASON_WHEEL_RUNAWAY);
static_assert(xcore::kReasonForeignHost == HardwareStatus::REASON_FOREIGN_HOST);
static_assert(xcore::kReasonDriverStall == HardwareStatus::REASON_DRIVER_STALL);
static_assert(xcore::kReasonInputsLearning == HardwareStatus::REASON_INPUTS_LEARNING);
static_assert(xcore::kReasonBoardNotHeard == HardwareStatus::REASON_BOARD_NOT_HEARD);
static_assert(static_cast<uint8_t>(xcore::BladeOffReason::kLeaseExpired) == HardwareStatus::BLADE_OFF_LEASE_EXPIRED);
static_assert(static_cast<uint8_t>(xcore::BladeOffReason::kReconnect) == HardwareStatus::BLADE_OFF_RECONNECT);
static_assert(static_cast<uint8_t>(mowbite_gnss::Solution::kSingle) == GnssFix::SINGLE);
static_assert(static_cast<uint8_t>(mowbite_gnss::Solution::kRtkFloat) == GnssFix::RTK_FLOAT);
static_assert(static_cast<uint8_t>(mowbite_gnss::Solution::kRtkFixed) == GnssFix::RTK_FIXED);

// Built for the safety measurement only (CMake option XCORE_MEASUREMENT_BUILD): takes measurement_speed_limit.
constexpr bool kMeasurementBuild = XCORE_MEASUREMENT_BUILD != 0;
// While the board is claimed, the output thread checks the sockets of other programs this often.
constexpr double kForeignCheckS = 5.0;
// hold.json is looked at this often.
constexpr double kHoldPollS = 0.5;
// hw/status goes out at least this often, at once when a block changes.
constexpr double kStatusPeriodS = 0.1;
// Executor, I/O thread and output thread each sign within this or the watch ends the process; the launch starts a
// latched driver.
constexpr double kWatchLimitS = 2.0;
// Counts of frequent events become one line per this long at most.
constexpr double kCountLogS = 10.0;
const char kAgeSensor[] = "os_correction_age";

rclcpp::QoS LatchedQos() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

using xcore::MonotonicSeconds;

int64_t WallSeconds() {
  using namespace std::chrono;
  return duration_cast<seconds>(system_clock::now().time_since_epoch()).count();
}

double UtcSecondsOfDay(int64_t wall_ns) {
  return std::fmod(static_cast<double>(wall_ns) * 1e-9, 86400.0);
}

builtin_interfaces::msg::Time Stamp(int64_t wall_ns) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(wall_ns / 1000000000);
  stamp.nanosec = static_cast<uint32_t>(wall_ns % 1000000000);
  return stamp;
}

const char* BladeOffText(xcore::BladeOffReason reason) {
  switch (reason) {
    case xcore::BladeOffReason::kNone: return "none";
    case xcore::BladeOffReason::kRequest: return "request";
    case xcore::BladeOffReason::kLeaseExpired: return "lease expired";
    case xcore::BladeOffReason::kBlocked: return "blocked";
    case xcore::BladeOffReason::kDock: return "dock contact";
    case xcore::BladeOffReason::kReconnect: return "service restarted";
  }
  return "unknown";
}

Bytes F32(double value) {
  xcore::Writer w;
  w.F32(static_cast<float>(value));
  return w.Take();
}

Bytes F64(double value) {
  xcore::Writer w;
  w.F64(value);
  return w.Take();
}

}  // namespace

// Driver of an OpenMower v2 mower with xCore board behind the hardware contract hw/* of MowBite OS: claims the
// services of the board over UDP, configures them from the platform parameters and passes their values on. The I/O
// thread (xcore::XcoreIo) keeps the board's period and only fills the outbox; the output thread of this node
// publishes, logs and makes the slow checks, and may block without holding up the board.
class XcoreNode : public rclcpp::Node {
 public:
  explicit XcoreNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("xcore_driver", mowbite_component::StartupOnly(options)), inputs_(LoadInputs()) {
    const xcore::ControlConfig control = LoadControl();
    blade_lease_max_s_ = get_parameter("blade_lease_max").as_double();
    max_linear_speed_ = control.max_linear_speed;
    max_angular_speed_ = control.max_angular_speed;
    platform_ = declare_parameter("platform", "openmower_v2");
    // The sensors that send hw/obstacles, as their ids there; empty while none does.
    obstacle_sources_ = declare_parameter("obstacle_sources", std::vector<std::string>{});
    // The highest obstacle_mode they are proven for here (1 show, 2 stop, 3 avoid).
    obstacle_mode_max_ = declare_parameter("obstacle_mode_max", 1);
    xcore::IoConfig io;
    io.interface = declare_parameter("interface", "eth0");
    const std::string bind_ip = declare_parameter("bind_ip", "172.16.78.1");
    io.group = declare_parameter("announcement_group", std::string(xcore::kAnnouncementGroup));
    io.group_port = static_cast<uint16_t>(declare_parameter("announcement_port", int{xcore::kAnnouncementPort}));
    io.expected_major = static_cast<uint16_t>(declare_parameter("expected_major_version", 1));
    imu_frame_id_ = declare_parameter("imu_frame_id", "base_link");
    gnss_source_ = declare_parameter("gnss_source", "xcore_driver");
    io.contest_losses = static_cast<int>(declare_parameter("contest_losses", int64_t{2}));
    io.contest_window_s = declare_parameter("contest_window", 10.0);
    if (io.contest_losses < 2 || !(io.contest_window_s > 0)) {
      throw std::invalid_argument("contest parameters out of range");
    }
    failsafe_without_host_s_ = declare_parameter("failsafe_without_host", -1.0);
    safety_measurement_date_ = declare_parameter("safety_measurement_date", "");
    if (!xcore::ParseIpv4(bind_ip, io.bind_ip)) throw std::invalid_argument("bind_ip is no IPv4 address");
    bind_ip_ = io.bind_ip;
    group_port_ = io.group_port;
    io.services = LoadServices();
    // The file and the sound service of the board behind hw/sound, where its firmware has them. With
    // sound_quiet_firmware the board follows hw/sound/firmware_sounds: quiet, the firmware plays nothing of its own
    // but its ping before a host is there; own, it has its sounds back.
    io.sound = declare_parameter("sound", true);
    io.quiet_firmware_sounds = declare_parameter("sound_quiet_firmware", true);
    // A configuration longer than one datagram would go out empty and the service would wait for it for ever.
    for (const auto& [id, sections] : io.services) {
      if (xcore::EncodeSections(sections).size() > xcore::kMaxPayload) {
        throw std::invalid_argument("the configuration of service " + std::to_string(id) + " does not fit one datagram");
      }
    }
    if (safety_measurement_date_.empty()) {
      RCLCPP_WARN(get_logger(), "No safety measurement of this mower yet: remote control only");
    }

    twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("hw/wheel_odom", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<HardwareStatus>("hw/status", 10);
    capabilities_pub_ = create_publisher<mowbite_msgs::msg::HardwareCapabilities>("hw/capabilities", LatchedQos());
    PublishCapabilities("");
    inputs_pub_ = create_publisher<mowbite_msgs::msg::HardwareInputs>("hw/inputs", LatchedQos());
    PublishInputs(std::nullopt);
    if (inputs_.learning) {
      RCLCPP_WARN(get_logger(), "inputs.learn: watching %zu candidate lines, none of them stops anything; motion and "
                  "blade stay blocked until a start without it", inputs_.gpio.size());
    }
    if (gnss_source_ == get_name()) {
      SetUpGnss();
    } else {
      RCLCPP_INFO(get_logger(), "GNSS from %s, the board's GPS service is not passed on", gnss_source_.c_str());
    }
    io.gnss = gnss_.has_value();
    io.watch.sign = [this] { io_watch_->Sign(); };
    io.watch.mark = [this](const char* where) { io_watch_->Mark(where); };
    io_.emplace(io, control, xcore::InputMapOf(inputs_));
    if (io.sound) SetUpSound();
    // Started again by the launch after the last driver ended: it took the board without a latch (M4), so this one
    // holds it from the first frame until a release by the app or a key.
    if (declare_parameter("start_latched", false)) {
      Io().LatchEmergency(xcore::kReasonHighLevel);
      RCLCPP_WARN(get_logger(), "Started again after the last driver ended: emergency latched from the first frame on, "
                  "motion and blade wait for a release");
    }

    // <data_dir>/hold.json of the logic; empty: no hold.
    hold_watch_.emplace(declare_parameter("hold_file", ""));
    if (hold_watch_->path().empty()) RCLCPP_WARN(get_logger(), "No hold_file: an update cannot hold this driver");
    PollHold();

    // Only the newest command counts: after a stall of the executor no old ones come in a row.
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "hw/cmd_vel", 1, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
          Io().OnCmdVel(msg->linear.x, msg->angular.z);
        });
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
    // hw/silence is taken only while a step of the setup program runs.
    setup_motion_sub_ = create_subscription<mowbite_msgs::msg::SetupMotion>(
        "setup/motion", 10, [this](const mowbite_msgs::msg::SetupMotion::ConstSharedPtr& msg) {
          Io().OnSetupMotion(msg->active);
        });
    silence_srv_ = create_service<mowbite_msgs::srv::SilenceDriver>(
        "hw/silence", [this](const mowbite_msgs::srv::SilenceDriver::Request::SharedPtr& req,
                             const mowbite_msgs::srv::SilenceDriver::Response::SharedPtr& res) {
          OnSilence(*req, *res);
        });
    end_srv_ = create_service<mowbite_msgs::srv::EndDriver>(
        "hw/end", [this](const mowbite_msgs::srv::EndDriver::Request::SharedPtr&,
                         const mowbite_msgs::srv::EndDriver::Response::SharedPtr& res) { OnEnd(*res); });

    // At the end of the process the loop sends its stop inputs before the node goes away.
    context_ = get_node_base_interface()->get_context();
    on_shutdown_ = context_->add_on_shutdown_callback([this] { Io().RequestStop(); });
    io_watch_ = std::make_unique<mowbite_watch::Watch>("xcore_io", kWatchLimitS);
    Io().Start();
    output_thread_ = std::thread([this] { OutputLoop(); });
    watch_ = mowbite_watch::Attach(*this, kWatchLimitS);
  }

  ~XcoreNode() override {
    context_->remove_on_shutdown_callback(on_shutdown_);
    Io().Stop();
    Io().outbox().wakeup.Stop();
    if (output_thread_.joinable()) output_thread_.join();
  }

 private:
  // Poses from the board's GPS service in the frame of the datum, RTCM from gnss/rtcm to it, and a GGA for the caster.
  void SetUpGnss() {
    const double none = std::numeric_limits<double>::quiet_NaN();
    const double lat = declare_parameter("datum_lat", none);
    const double lon = declare_parameter("datum_long", none);
    const double height = declare_parameter("datum_height", none);
    xcore::GnssConfig config;
    config.accuracy_rtk_fixed_m = declare_parameter("accuracy_rtk_fixed", config.accuracy_rtk_fixed_m);
    config.accuracy_rtk_float_m = declare_parameter("accuracy_rtk_float", config.accuracy_rtk_float_m);
    config.accuracy_single_m = declare_parameter("accuracy_single", config.accuracy_single_m);
    config.min_accuracy_m = declare_parameter("min_accuracy", config.min_accuracy_m);
    config.max_correction_age_s = declare_parameter("max_correction_age", config.max_correction_age_s);
    max_correction_age_s_ = config.max_correction_age_s;
    gnss_frame_id_ = declare_parameter("gnss_frame_id", gnss_frame_id_);

    gga_pub_ = create_publisher<std_msgs::msg::String>("gnss/gga", 10);
    rtcm_sub_ = create_subscription<mowbite_msgs::msg::Rtcm>(
        "gnss/rtcm", rclcpp::QoS(50).reliable(),
        [this](const mowbite_msgs::msg::Rtcm::ConstSharedPtr& msg) { OnRtcm(*msg); });
    sensor_info_pub_ = create_publisher<mowbite_msgs::msg::SensorSpec>(
        "bridge/sensor_info", rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local());
    sensor_value_pub_ = create_publisher<mowbite_msgs::msg::SensorValue>("bridge/sensor_value", 100);
    mowbite_msgs::msg::SensorSpec spec;
    spec.id = kAgeSensor;
    spec.name = "RTK Correction Age";
    spec.kind = mowbite_msgs::msg::SensorSpec::KIND_NUMBER;
    spec.meaning = mowbite_msgs::msg::SensorSpec::MEANING_UNKNOWN;
    spec.unit = "s";
    spec.min = none;
    spec.max = none;
    spec.critical_low = none;
    spec.critical_high = max_correction_age_s_;
    sensor_info_pub_->publish(spec);

    pose_pub_ = create_publisher<GnssFix>("gps/absolute_pose", 10);
    quality_pub_ = create_publisher<GnssQuality>("gps/quality", 10);
    datum_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("gps/datum", LatchedQos());
    params_pub_ = create_publisher<std_msgs::msg::String>(
        "bridge/params", rclcpp::QoS(rclcpp::KeepLast(50)).reliable().transient_local());
    gnss_.emplace(config, std::nullopt);
    const mowbite_gnss::Datum start{lat, lon, height};
    if (mowbite_gnss::IsValid(start)) {
      UseDatum(start);
    } else {
      RCLCPP_WARN(get_logger(), "No datum of the garden yet: gps/quality only, no pose");
    }
    // A datum the setup measured later, from mowbite_map; the output thread takes it before the next solution.
    garden_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "map/datum", LatchedQos(), [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(garden_mutex_);
          garden_ = mowbite_gnss::Datum{msg->latitude, msg->longitude, msg->altitude};
        });
  }

  // The frame of the poses; its origin on gps/datum (not a measured fix) and for the app in params/json.
  void UseDatum(const mowbite_gnss::Datum& datum) {
    gnss_->SetFrame(mowbite_gnss::LocalFrame(datum));
    datum_ = datum;
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = now();
    msg.header.frame_id = gnss_frame_id_;
    msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    msg.latitude = datum.lat;
    msg.longitude = datum.lon;
    msg.altitude = datum.height;
    msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    datum_pub_->publish(msg);
    char text[192];
    std::snprintf(text, sizeof(text), "{\"node\":\"%s\",\"params\":{\"datum_lat\":%.15g,\"datum_long\":%.15g}}",
                  get_fully_qualified_name(), datum.lat, datum.lon);
    std_msgs::msg::String params;
    params.data = text;
    params_pub_->publish(params);
  }

  // In the output thread: a datum from map/datum that differs from the one in use becomes the frame.
  void TakeGardenDatum() {
    std::optional<mowbite_gnss::Datum> garden;
    {
      std::lock_guard<std::mutex> lock(garden_mutex_);
      garden.swap(garden_);
    }
    if (!garden) return;
    if (!mowbite_gnss::IsValid(*garden)) {
      RCLCPP_ERROR(get_logger(), "Ignoring an invalid datum on map/datum");
      return;
    }
    if (datum_ && *datum_ == *garden) return;
    RCLCPP_INFO(get_logger(), "Poses now in the datum %.7f, %.7f of map/datum", garden->lat, garden->lon);
    UseDatum(*garden);
  }

  xcore::InputConfig LoadInputs() {
    auto lines = declare_parameter("inputs.gpio_lines", std::vector<std::string>{});
    auto active_high = declare_parameter("inputs.gpio_active_high", std::vector<bool>{});
    auto reasons = declare_parameter("inputs.gpio_reasons", std::vector<std::string>{});
    auto delays = declare_parameter("inputs.gpio_delays_ms", std::vector<int64_t>{});
    auto roles = declare_parameter("inputs.gpio_roles", std::vector<std::string>{});
    auto cover = declare_parameter("inputs.cover", std::vector<std::string>{});
    auto named = declare_parameter("inputs.named", std::vector<std::string>{});
    auto named_reasons = declare_parameter("inputs.named_reasons", std::vector<std::string>{});
    auto named_delays = declare_parameter("inputs.named_delays_ms", std::vector<int64_t>{});
    auto named_roles = declare_parameter("inputs.named_roles", std::vector<std::string>{});
    const std::string variant = declare_parameter("robot_firmware", "YardForce");
    // The lines a sensor can be on, and whether this start watches them instead of the table.
    const auto candidates = declare_parameter("inputs.candidates", std::vector<std::string>{});
    const bool learn = declare_parameter("inputs.learn", false);
    const size_t n = lines.size();
    if (active_high.size() != n || reasons.size() != n || delays.size() != n || roles.size() != n) {
      throw std::invalid_argument("inputs.gpio_* need one entry per line");
    }
    const size_t m = named.size();
    if (named_reasons.size() != m || named_delays.size() != m || named_roles.size() != m) {
      throw std::invalid_argument("inputs.named_* need one entry per named input");
    }
    // "none" stands for an input without emergency reason or role, as a list cannot hold empty strings everywhere.
    auto none = [](const std::string& text) { return text == "none" ? std::string() : text; };
    auto delay = [](int64_t ms) {
      if (ms < 0 || ms > 65535) throw std::invalid_argument("inputs: a delay is out of 0 to 65535 ms");
      return static_cast<uint16_t>(ms);
    };
    xcore::InputConfig config;
    for (size_t i = 0; i < n; i++) {
      config.gpio.push_back(xcore::GpioInput{lines[i], active_high[i], none(reasons[i]), delay(delays[i]),
                                             none(roles[i])});
    }
    for (size_t i = 0; i < m; i++) {
      // driver:id, e.g. yf_cover_ui:stop1 or sabo:sensor/lift_fl.
      const auto colon = named[i].find(':');
      if (colon == std::string::npos) throw std::invalid_argument("inputs.named entries are driver:id");
      config.named.push_back(xcore::NamedInput{named[i].substr(0, colon), named[i].substr(colon + 1),
                                               none(named_reasons[i]), delay(named_delays[i]), none(named_roles[i])});
    }
    for (const auto& entry : cover) {
      auto equals = entry.find('=');
      if (equals == std::string::npos) throw std::invalid_argument("inputs.cover entries are id=value");
      config.cover.push_back(xcore::CoverSetting{entry.substr(0, equals), entry.substr(equals + 1)});
    }
    if (learn) {
      if (candidates.empty()) throw std::invalid_argument("inputs.learn needs inputs.candidates");
      config.gpio = xcore::CandidateInputs(candidates);
      config.learning = true;
    }
    auto problem = xcore::CheckInputConfig(config, variant);
    if (!problem && !learn) problem = xcore::CheckSafetyInputs(config);
    if (problem) throw std::invalid_argument("inputs: " + *problem);
    return config;
  }

  // The cap for driving: 0.3 m/s; only the measurement build takes measurement_speed_limit, read-only, up to 0.6 m/s.
  // Any other build does not start with it: the raised start of the measurement would otherwise run half raised.
  double LinearCap() {
    const char* name = "measurement_speed_limit";
    if (!kMeasurementBuild) {
      if (get_node_parameters_interface()->get_parameter_overrides().count(name)) {
        throw std::invalid_argument(std::string(name) + " is for the measurement image only: this build drives at "
                                    "most 0.3 m/s and does not start with it");
      }
      return xcore::kLinearSpeedCap;
    }
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    fixed.description = "cap for driving in m/s (0 to 0.6), only for the fast runs of M8";
    const double cap = xcore::MeasurementSpeedCap(declare_parameter(name, xcore::kLinearSpeedCap, fixed));
    if (cap > xcore::kLinearSpeedCap) {
      RCLCPP_WARN(get_logger(), "Measurement build: driving capped at %.2f m/s by %s, only for the fast runs of M8",
                  cap, name);
    } else {
      RCLCPP_INFO(get_logger(), "Measurement build: driving capped at %.2f m/s", cap);
    }
    return cap;
  }

  xcore::ControlConfig LoadControl() {
    xcore::ControlConfig c;
    c.learn_inputs = inputs_.learning;
    c.cmd_vel_timeout_s = declare_parameter("cmd_vel_timeout", c.cmd_vel_timeout_s);
    c.max_linear_speed =
        xcore::CappedLimit("max_linear_speed", declare_parameter("max_linear_speed", c.max_linear_speed), LinearCap());
    c.max_angular_speed = xcore::CappedLimit(
        "max_angular_speed", declare_parameter("max_angular_speed", c.max_angular_speed), xcore::kAngularSpeedCap);
    c.allow_blade = declare_parameter("allow_blade", false);
    c.blade_speed_percent = static_cast<uint16_t>(std::clamp<int64_t>(declare_parameter("blade_speed_percent", 100), 1, 100));
    c.blade_lease_max_s = declare_parameter("blade_lease_max", c.blade_lease_max_s);
    c.blade_stop_time_s = declare_parameter("blade_stop_time", c.blade_stop_time_s);
    c.blade_still_rpm = declare_parameter("blade_still_rpm", c.blade_still_rpm);
    c.dock_voltage = declare_parameter("dock_voltage", c.dock_voltage);
    c.tilt_limit_deg = declare_parameter("tilt_limit", c.tilt_limit_deg);
    c.tilt_time_s = declare_parameter("tilt_time", c.tilt_time_s);
    c.tilt_release_deg = std::min(declare_parameter("tilt_release", c.tilt_release_deg), c.tilt_limit_deg);
    c.imu_fresh_s = declare_parameter("imu_fresh", c.imu_fresh_s);
    c.imu_timeout_s = declare_parameter("imu_timeout", c.imu_timeout_s);
    c.ticks_timeout_s = declare_parameter("ticks_timeout", c.ticks_timeout_s);
    c.inputs_timeout_s = declare_parameter("inputs_timeout", c.inputs_timeout_s);
    c.uncommanded_speed = declare_parameter("uncommanded_speed", c.uncommanded_speed);
    c.uncommanded_after_s = declare_parameter("uncommanded_after", c.uncommanded_after_s);
    c.uncommanded_window_s = declare_parameter("uncommanded_window", c.uncommanded_window_s);
    c.uncommanded_time_s = declare_parameter("uncommanded_time", c.uncommanded_time_s);
    c.overspeed_factor = declare_parameter("overspeed_factor", c.overspeed_factor);
    c.overspeed_time_s = declare_parameter("overspeed_time", c.overspeed_time_s);
    c.io_stall_s = declare_parameter("io_stall", c.io_stall_s);
    // hw/silence of the setup program, 0 without; at most 5 s.
    c.silence_max_s = declare_parameter("silence_max", c.silence_max_s);
    if (!(c.silence_max_s == 0 || (c.silence_max_s >= xcore::kSilenceMinS && c.silence_max_s <= 5.0))) {
      throw std::invalid_argument("silence_max must be 0 or from 0.2 to 5 s");
    }
    silence_max_s_ = c.silence_max_s;
    allow_blade_ = c.allow_blade;
    xcore::CheckControlConfig(c);
    c.odometry.ticks_per_meter = declare_parameter("ticks_per_meter", c.odometry.ticks_per_meter);
    c.odometry.wheel_distance = declare_parameter("wheel_distance", c.odometry.wheel_distance);
    c.odometry.left_sign = declare_parameter("left_ticks_sign", c.odometry.left_sign) < 0 ? -1 : 1;
    c.odometry.right_sign = declare_parameter("right_ticks_sign", c.odometry.right_sign) < 0 ? -1 : 1;
    c.regulator.wheel_distance = c.odometry.wheel_distance;
    // A file of the old speed model would otherwise drive with the defaults of the new one.
    if (get_node_parameters_interface()->get_parameter_overrides().count("full_duty_speed")) {
      throw std::invalid_argument("full_duty_speed is gone: give duty_slope and duty_deadband instead");
    }
    c.regulator.duty_slope = declare_parameter("duty_slope", c.regulator.duty_slope);
    c.regulator.duty_deadband = declare_parameter("duty_deadband", c.regulator.duty_deadband);
    c.regulator.max_duty = xcore::CappedLimit("max_duty", declare_parameter("max_duty", c.regulator.max_duty), 1.0);
    c.regulator.feedback = declare_parameter("regulator_feedback", c.regulator.feedback);
    if (!(c.odometry.ticks_per_meter > 0) || !(c.odometry.wheel_distance > 0)) {
      throw std::invalid_argument("ticks_per_meter and wheel_distance must be positive");
    }
    if (auto problem = xcore::CheckSpeedModel(c.regulator)) throw std::invalid_argument(*problem);
    const double parameter_linear = c.max_linear_speed;
    const double parameter_angular = c.max_angular_speed;
    xcore::ApplyReachableSpeeds(c);
    if (c.max_linear_speed < parameter_linear || c.max_angular_speed < parameter_angular) {
      RCLCPP_INFO(get_logger(), "max_duty %.2f reaches %.3f m/s per wheel: driving at most %.3f m/s instead of %.2f, "
                  "turning at most %.3f rad/s instead of %.2f", c.regulator.max_duty,
                  xcore::ReachableWheelSpeed(c.regulator), c.max_linear_speed, parameter_linear, c.max_angular_speed,
                  parameter_angular);
    }
    RCLCPP_INFO(get_logger(), "allow_blade: %d, cmd_vel_timeout: %.2f s, at most %.3f m/s and %.3f rad/s, duty = v / "
                "%.3f + %.3f up to max_duty %.2f, feedback: %d", c.allow_blade, c.cmd_vel_timeout_s,
                c.max_linear_speed, c.max_angular_speed, c.regulator.duty_slope, c.regulator.duty_deadband,
                c.regulator.max_duty, c.regulator.feedback);
    RCLCPP_INFO(get_logger(), "tilt %.0f deg for %.1f s, release below %.0f deg; wheels %.2f m/s %.1f-%.1f s after a "
                "setpoint, %.1fx the fastest wheel; I/O stall %.2f s", c.tilt_limit_deg, c.tilt_time_s,
                c.tilt_release_deg, c.uncommanded_speed, c.uncommanded_after_s, c.uncommanded_window_s,
                c.overspeed_factor, c.io_stall_s);
    return c;
  }

  // The registers of every service the driver claims, in the order of the announced descriptions.
  std::map<uint16_t, std::vector<Section>> LoadServices() {
    std::map<uint16_t, std::vector<Section>> services;
    using namespace xcore;

    // Declared and checked with the inputs, which depend on it.
    const std::string firmware = get_parameter("robot_firmware").as_string();
    // Without a null byte: the board compares the name with exactly the bytes it gets.
    services[kMetaService] = {{meta::kRegRobotFirmware, Bytes(firmware.begin(), firmware.end())}};
    robot_variant_ = firmware;

    services[kEmergencyService] = {};
    services[kMowerService] = {};
    services[kDiffDriveService] = {{diff_drive::kRegTicksPerMeter, F64(get_parameter("ticks_per_meter").as_double())},
                                   {diff_drive::kRegWheelDistance, F64(get_parameter("wheel_distance").as_double())}};

    auto remap = declare_parameter("imu_axis_remap", std::vector<int64_t>{1, -2, -3});
    if (remap.size() != 3) throw std::invalid_argument("imu_axis_remap takes three axes");
    Bytes axes;
    for (int64_t axis : remap) {
      if (axis == 0 || axis < -3 || axis > 3) throw std::invalid_argument("imu_axis_remap takes ±1, ±2 or ±3");
      axes.push_back(static_cast<uint8_t>(static_cast<int8_t>(axis)));
    }
    services[kImuService] = {{imu::kRegAxisRemap, axes}};

    battery_empty_voltage_ = declare_parameter("battery_empty_voltage", 0.0);
    battery_full_voltage_ = declare_parameter("battery_full_voltage", 0.0);
    const double empty = battery_empty_voltage_;
    const double full = battery_full_voltage_;
    // The first three as the logic has them (the start hands them over), the last the board's alone.
    const double low = declare_parameter("battery_critical_voltage", 0.0);
    const double high = declare_parameter("battery_critical_high_voltage", 0.0);
    if (!(low > 0) || !(empty > low) || !(full > empty) || !(high > full)) {
      throw std::invalid_argument(
          "battery voltages need 0 < battery_critical_voltage < battery_empty_voltage < battery_full_voltage < "
          "battery_critical_high_voltage");
    }
    std::vector<Section> power = {{power::kRegEmptyVoltage, F32(empty)},
                                  {power::kRegFullVoltage, F32(full)},
                                  {power::kRegCriticalLowVoltage, F32(low)},
                                  {power::kRegCriticalHighVoltage, F32(high)}};
    // Optional; left out at 0 so that the board keeps its own value.
    const double charge_voltage = declare_parameter("charge_voltage", 0.0);
    const double termination_current = declare_parameter("charge_termination_current", 0.0);
    if (!(charge_voltage == 0 || (charge_voltage > full && charge_voltage < high))) {
      throw std::invalid_argument("charge_voltage must be 0 or above battery_full_voltage and below "
                                  "battery_critical_high_voltage");
    }
    if (!(termination_current >= 0 && termination_current <= 10)) {
      throw std::invalid_argument("charge_termination_current must be a number from 0 to 10 A");
    }
    if (charge_voltage > 0) power.push_back({power::kRegChargeVoltage, F32(charge_voltage)});
    if (termination_current > 0) power.push_back({power::kRegTerminationCurrent, F32(termination_current)});
    services[kPowerService] = power;

    // A value other than the one the board started with restarts it: these must be what the mower always had.
    const int64_t uart = declare_parameter("gps_uart", int64_t{-1});
    const int64_t baudrate = declare_parameter("gps_baudrate", int64_t{0});
    const std::string protocol = declare_parameter("gps_protocol", "");
    if (uart < 0 || uart > 255 || baudrate <= 0 || baudrate > 4000000 || (protocol != "nmea" && protocol != "ubx")) {
      throw std::invalid_argument("gps_uart, gps_baudrate and gps_protocol (nmea or ubx) must be set");
    }
    Writer baud;
    baud.U32(static_cast<uint32_t>(baudrate));
    services[kGpsService] = {{gps::kRegBaudrate, baud.Take()},
                             {gps::kRegProtocol, Bytes{static_cast<uint8_t>(protocol == "nmea" ? 1 : 0)}},
                             {gps::kRegUart, Bytes{static_cast<uint8_t>(uart)}}};

    services[kInputService] = {{input::kRegConfigs, HeatshrinkLiterals(InputConfigJson(inputs_))}};
    RCLCPP_INFO(get_logger(), "Robot '%s', GPS on UART %ld at %ld baud (%s), inputs %s", firmware.c_str(), uart,
                baudrate, protocol.c_str(), InputConfigJson(inputs_).c_str());
    return services;
  }

  void SetUpSound() {
    sound_state_pub_ = create_publisher<mowbite_msgs::msg::SoundState>("hw/sound/state", LatchedQos());
    PublishSoundState();
    sound_put_srv_ = create_service<mowbite_msgs::srv::SoundFile>(
        "hw/sound/put", [this](const mowbite_msgs::srv::SoundFile::Request::SharedPtr& req,
                               const mowbite_msgs::srv::SoundFile::Response::SharedPtr& res) {
          res->code = Io().SoundPut(req->name, req->data);
        });
    sound_remove_srv_ = create_service<mowbite_msgs::srv::SoundFile>(
        "hw/sound/remove", [this](const mowbite_msgs::srv::SoundFile::Request::SharedPtr& req,
                                  const mowbite_msgs::srv::SoundFile::Response::SharedPtr& res) {
          res->code = Io().SoundRemove(req->name);
        });
    sound_play_sub_ = create_subscription<mowbite_msgs::msg::SoundPlay>(
        "hw/sound/play", 4, [this](const mowbite_msgs::msg::SoundPlay::ConstSharedPtr& msg) {
          SoundRefused("play", Io().SoundPlay(msg->name, msg->volume, msg->preempt));
        });
    sound_tone_sub_ = create_subscription<mowbite_msgs::msg::SoundTone>(
        "hw/sound/tone", 4, [this](const mowbite_msgs::msg::SoundTone::ConstSharedPtr& msg) {
          std::vector<xcore::SoundNote> notes;
          for (size_t i = 0; i < msg->hz.size() && i < msg->ms.size(); i++) notes.push_back({msg->hz[i], msg->ms[i]});
          const bool even = msg->hz.size() == msg->ms.size();
          SoundRefused("tone", even ? Io().SoundTone(notes, msg->volume, msg->preempt) : xcore::sound_code::kInvalid);
        });
    sound_stop_sub_ = create_subscription<std_msgs::msg::Empty>(
        "hw/sound/stop", 1, [this](const std_msgs::msg::Empty::ConstSharedPtr&) { Io().SoundStop(); });
    firmware_sounds_sub_ = create_subscription<std_msgs::msg::String>(
        "hw/sound/firmware_sounds", LatchedQos(), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
          using Want = xcore::FirmwareQuiet::Want;
          Io().SetFirmwareSounds(msg->data == "quiet" ? Want::kQuiet : msg->data == "own" ? Want::kOwn : Want::kLeave);
        });
  }

  void SoundRefused(const char* what, const std::string& code) {
    if (code.empty()) return;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "hw/sound/%s refused: %s", what, code.c_str());
  }

  // hw/sound/state, and hw/capabilities when the sound came or went.
  void PublishSoundState() {
    const xcore::BoardSoundState state = Io().SoundState();
    mowbite_msgs::msg::SoundState msg;
    msg.available = state.available;
    msg.listed = state.listed;
    msg.files = state.files;
    msg.free_bytes = state.free_bytes;
    msg.total_bytes = state.total_bytes;
    msg.transfer = state.transfer;
    msg.transfer_done = state.transfer_done;
    msg.transfer_bytes = state.transfer_bytes;
    msg.last_name = state.last_name;
    msg.last_code = state.last_code;
    msg.firmware_sounds = state.firmware_sounds;
    sound_state_pub_->publish(msg);
    if (sound_available_.exchange(state.available) != state.available) {
      PublishCapabilities(Io().Snapshot().firmware_version);
    }
  }

  // Publishes, logs and makes the slow checks, in this order of each round: a changed block first, then the
  // capabilities, the readings in their order, the log lines, the counts, hold.json and the sockets of other programs.
  void OutputLoop() {
    mowbite_watch::Watch watch("xcore_output", kWatchLimitS);
    auto& out = Io().outbox();
    double now = MonotonicSeconds();
    double next_status = now;
    double next_hold = now + kHoldPollS;
    double next_foreign = now + kForeignCheckS;
    while (!out.wakeup.stopped()) {
      const double wait = std::max(0.0, std::min(next_status, next_hold) - MonotonicSeconds());
      out.wakeup.WaitFor(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(wait)));
      watch.Sign();
      watch.Mark("publish");
      now = MonotonicSeconds();
      if (out.status_due.exchange(false) || now >= next_status) {
        next_status = now + kStatusPeriodS;
        PublishStatus(Io().Snapshot());
      }
      if (out.capabilities_due.exchange(false)) PublishCapabilities(Io().Snapshot().firmware_version);
      if (out.sound_due.exchange(false)) PublishSoundState();
      for (const auto& reading : out.twists.TakeAll()) PublishTwist(reading);
      for (const auto& reading : out.imu.TakeAll()) PublishImu(reading);
      for (const auto& reading : out.gps.TakeAll()) OnGnss(reading);
      for (const auto& line : out.log.TakeAll()) Log(line);
      ReportCounts(now);
      if (now >= next_hold) {
        next_hold = now + kHoldPollS;
        watch.Mark("hold file");
        PollHold();
      }
      // While the board is claimed, a second host beside this driver latches (FOREIGN_HOST).
      if (!Io().open()) {
        next_foreign = now + kForeignCheckS;
      } else if (now >= next_foreign) {
        next_foreign = now + kForeignCheckS;
        watch.Mark("foreign hosts");
        if (auto foreign = xcore::ForeignHosts(bind_ip_, group_port_)) Io().LatchForeignHost(*foreign);
      }
    }
  }

  void Log(const mowbite_outbox::LogLine& line) {
    using Level = mowbite_outbox::LogLine::Level;
    switch (line.level) {
      case Level::kDebug: RCLCPP_DEBUG(get_logger(), "%s", line.text.c_str()); break;
      case Level::kInfo: RCLCPP_INFO(get_logger(), "%s", line.text.c_str()); break;
      case Level::kWarn: RCLCPP_WARN(get_logger(), "%s", line.text.c_str()); break;
      case Level::kError: RCLCPP_ERROR(get_logger(), "%s", line.text.c_str()); break;
    }
  }

  // Counts of the I/O thread and of what the outbox gave up, as throttled lines.
  void ReportCounts(double now) {
    auto& out = Io().outbox();
    send_failed_ += out.send_failed.Take();
    if (send_failed_ > 0 && send_failed_log_.Allow(now)) {
      RCLCPP_ERROR(get_logger(), "Cannot send to the board: %lu datagrams not sent",
                   static_cast<unsigned long>(std::exchange(send_failed_, 0)));
    }
    const auto late = out.late_ticks.Take();
    late_ticks_ += late.count;
    late_max_s_ = std::max(late_max_s_, late.max);
    if (late_ticks_ > 0 && late_tick_log_.Allow(now)) {
      RCLCPP_WARN(get_logger(), "I/O thread: %lu ticks more than %.0f ms late, the latest %.3f s",
                  static_cast<unsigned long>(std::exchange(late_ticks_, 0)), xcore::XcoreIo::kLateTickS * 1000,
                  std::exchange(late_max_s_, 0.0));
    }
    const uint64_t rtcm_closed = out.rtcm_dropped_closed.Take();
    rtcm_closed_total_ += rtcm_closed;
    if (rtcm_closed > 0) rtcm_closed_pending_ = true;
    if (rtcm_closed_pending_ && rtcm_closed_log_.Allow(now)) {
      rtcm_closed_pending_ = false;
      RCLCPP_WARN(get_logger(), "RTCM dropped while the GPS service does not run, %lu bytes so far",
                  static_cast<unsigned long>(rtcm_closed_total_));
    }
    if (rtcm_full_.exchange(false)) rtcm_full_pending_ = true;
    if (rtcm_full_pending_ && rtcm_full_log_.Allow(now)) {
      rtcm_full_pending_ = false;
      RCLCPP_WARN(get_logger(), "RTCM queue full, %lu bytes dropped so far",
                  static_cast<unsigned long>(Io().rtcm_dropped_bytes()));
    }
    // Only after a hang of this thread: the I/O thread went on, what did not fit is gone.
    dropped_twists_ += out.twists.TakeDropped();
    dropped_imu_ += out.imu.TakeDropped();
    dropped_gps_ += out.gps.TakeDropped();
    dropped_lines_ += out.log.TakeDropped();
    if (dropped_twists_ + dropped_imu_ + dropped_gps_ + dropped_lines_ > 0 && dropped_log_.Allow(now)) {
      RCLCPP_WARN(get_logger(), "Output fell behind: %lu odometry, %lu IMU and %lu GPS readings and %lu log lines "
                  "dropped", static_cast<unsigned long>(std::exchange(dropped_twists_, 0)),
                  static_cast<unsigned long>(std::exchange(dropped_imu_, 0)),
                  static_cast<unsigned long>(std::exchange(dropped_gps_, 0)),
                  static_cast<unsigned long>(std::exchange(dropped_lines_, 0)));
    }
  }

  // The hold of an update and the firmware hold, from their files: they stand without the logic and right after a
  // restart.
  void PollHold() {
    if (!hold_watch_) return;
    const mowbite_hold::HoldView view = hold_watch_->Poll(MonotonicSeconds(), WallSeconds());
    Io().SetHold(view.held);
    if (view.SameAs(hold_logged_)) return;
    if (!view.firmware.empty()) {
      RCLCPP_WARN(get_logger(), "Held: %s; motion and blade blocked until it is", view.firmware.c_str());
    } else if (view.unreadable) {
      RCLCPP_ERROR(get_logger(), "Held: %s; motion and blade stay blocked until it is readable or gone",
                   view.error.c_str());
    } else if (view.held) {
      RCLCPP_INFO(get_logger(), "Held for an update until %lld (unix s): motion and blade blocked",
                  static_cast<long long>(view.until));
    } else if (hold_logged_.held) {
      RCLCPP_INFO(get_logger(), "Hold ended: motion and blade allowed again");
    }
    hold_logged_ = view;
  }

  // In the output thread, which alone uses the converter.
  void OnGnss(const xcore::GpsReading& reading) {
    auto solution = xcore::DecodeGnss(reading.outputs);
    if (!solution) return;
    const double now = MonotonicSeconds();
    if (now - last_gga_s_ >= 1.0) {
      last_gga_s_ = now;
      std_msgs::msg::String gga;
      gga.data = mowbite_gnss::BuildGga(xcore::GgaOf(*solution, UtcSecondsOfDay(reading.stamp_ns)));
      gga_pub_->publish(gga);
      if (reading.correction_age_s) {
        mowbite_msgs::msg::SensorValue value;
        value.sensor_id = kAgeSensor;
        value.value = *reading.correction_age_s;
        sensor_value_pub_->publish(value);
      }
    }
    if (!gnss_) return;
    TakeGardenDatum();
    auto pose = gnss_->Convert(*solution, reading.correction_age_s);
    if (gnss_->fixed_without_corrections() != reported_downgrades_) {
      reported_downgrades_ = gnss_->fixed_without_corrections();
      if (auto age = gnss_->last_downgrade_age()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "RTK fixed on corrections passed %.1f s ago (limit %.0f s): counted as float", *age,
                             max_correction_age_s_);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "RTK fixed before the host passed any corrections to the board: counted as float");
      }
    }
    if (gnss_->repeated() != reported_repeats_) {
      reported_repeats_ = gnss_->repeated();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "GPS solution with the board time of the one before, "
                           "%lu dropped so far", static_cast<unsigned long>(reported_repeats_));
    }
    if (pose) PublishPose(*pose, reading.stamp_ns);
  }

  void PublishPose(const xcore::GnssPose& pose, int64_t stamp_ns) {
    GnssQuality quality;
    quality.header.stamp = Stamp(stamp_ns);
    quality.header.frame_id = gnss_frame_id_;
    quality.receiver_time_ms = pose.sensor_stamp_ms;
    quality.solution = static_cast<uint8_t>(pose.solution);
    quality.accuracy = static_cast<float>(pose.accuracy_m);
    quality.latitude = pose.lat_deg;
    quality.longitude = pose.lon_deg;
    quality.height = pose.height_m;
    quality_pub_->publish(quality);
    if (!pose.has_position) return;
    GnssFix msg;
    msg.header.stamp = Stamp(stamp_ns);
    msg.header.frame_id = gnss_frame_id_;
    msg.receiver_time_ms = pose.sensor_stamp_ms;
    msg.solution = static_cast<uint8_t>(pose.solution);
    msg.x = pose.position.east;
    msg.y = pose.position.north;
    msg.z = pose.position.up;
    msg.accuracy = static_cast<float>(pose.accuracy_m);
    msg.velocity_valid = pose.motion_valid;
    msg.velocity_east = pose.motion_east_mps;
    msg.velocity_north = pose.motion_north_mps;
    pose_pub_->publish(msg);
  }

  void PublishTwist(const xcore::TwistReading& reading) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = Stamp(reading.stamp_ns);
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = reading.twist.linear;
    msg.twist.angular.z = reading.twist.angular;
    twist_pub_->publish(msg);
  }

  void PublishImu(const xcore::ImuReading& reading) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = Stamp(reading.stamp_ns);
    msg.header.frame_id = imu_frame_id_;
    // No orientation: the board has no fusion, users take the tilt from gravity.
    msg.orientation_covariance[0] = -1.0;
    msg.linear_acceleration.x = reading.axes[0];
    msg.linear_acceleration.y = reading.axes[1];
    msg.linear_acceleration.z = reading.axes[2];
    msg.angular_velocity.x = reading.axes[3];
    msg.angular_velocity.y = reading.axes[4];
    msg.angular_velocity.z = reading.axes[5];
    imu_pub_->publish(msg);
  }

  // Before the threads start, then only in the output thread.
  void PublishCapabilities(const std::string& firmware_version) {
    mowbite_msgs::msg::HardwareCapabilities msg;
    msg.platform = platform_;
    msg.board = "xcore";
    msg.board_variant = robot_variant_;
    diagnostic_msgs::msg::KeyValue firmware;
    firmware.key = "xcore";
    firmware.value = firmware_version;
    msg.firmware.push_back(firmware);
    msg.blade_speed_control = true;
    msg.blade_height_control = false;
    msg.blade_height_min_mm = 0;
    msg.blade_height_max_mm = 0;
    msg.blade_height_default_mm = 0;
    msg.blade_lease_max_s = static_cast<float>(blade_lease_max_s_);
    // The board charges by itself and ignores the host: there is nothing to start or stop.
    msg.host_charge_control = false;
    msg.charge_stop = false;
    msg.rain_sensor = false;
    msg.separate_bumpers = true;
    msg.wheel_ticks = true;
    msg.wheel_ticks_per_m = get_parameter("ticks_per_meter").as_double();
    msg.wheel_distance = get_parameter("wheel_distance").as_double();
    msg.imu_source = "xcore_driver";
    msg.gnss_source = gnss_source_;
    msg.max_linear_speed = static_cast<float>(max_linear_speed_);
    msg.max_angular_speed = static_cast<float>(max_angular_speed_);
    msg.failsafe_without_host_s = static_cast<float>(failsafe_without_host_s_);
    msg.silence_max_s = static_cast<float>(silence_max_s_);
    msg.driver_end = true;
    msg.sound = sound_available_ ? "files" : "";
    msg.safety_measurement_date = safety_measurement_date_;
    msg.blade_allowed = allow_blade_;
    msg.obstacle_sources = obstacle_sources_;
    msg.obstacle_mode_max =
        obstacle_sources_.empty() ? 0 : static_cast<uint8_t>(std::clamp<int64_t>(obstacle_mode_max_, 0, 3));
    capabilities_pub_->publish(msg);
  }

  static mowbite_msgs::msg::MotorState MotorMessage(const xcore::MotorReport& motor) {
    mowbite_msgs::msg::MotorState msg;
    msg.ok = motor.known && motor.status != xcore::kEscDisconnected && std::isfinite(motor.rpm);
    if (!motor.known) return msg;
    const double rpm = std::isfinite(motor.rpm) ? motor.rpm : 0.0;
    msg.rpm = static_cast<int16_t>(std::clamp<double>(rpm, std::numeric_limits<int16_t>::min(),
                                                      std::numeric_limits<int16_t>::max()));
    msg.current = std::isfinite(motor.current) ? motor.current : 0.0f;
    const double temperature = std::isfinite(motor.temperature) ? motor.temperature : 0.0;
    msg.temperature = static_cast<int8_t>(std::clamp(std::lround(temperature), -128L, 127L));
    msg.status = xcore::MotorStatusCode(motor.status);
    return msg;
  }

  // hw/inputs: every line of the table with bit i of the mask of the board, none switched while the mask is unknown.
  // While learning active is the level of a line, so without the mask no line is told at all.
  void PublishInputs(const std::optional<uint64_t>& mask) {
    mowbite_msgs::msg::HardwareInputs msg;
    msg.stamp = now();
    msg.learning = inputs_.learning;
    if (!inputs_.learning || mask) {
      const auto active = [&mask](int i) { return mask && i >= 0 && i < 64 && ((*mask >> i) & 1u) != 0; };
      for (size_t i = 0; i < inputs_.gpio.size(); i++) {
        const xcore::GpioInput& in = inputs_.gpio[i];
        mowbite_msgs::msg::HardwareInput line;
        line.name = in.line;
        line.role = in.role;
        line.reason = in.reason;
        line.active = active(static_cast<int>(i));
        line.assigned = !inputs_.learning;
        line.active_high = in.active_high;
        line.delay_ms = in.delay_ms;
        msg.inputs.push_back(line);
      }
      for (size_t i = 0; i < inputs_.named.size(); i++) {
        const xcore::NamedInput& in = inputs_.named[i];
        mowbite_msgs::msg::HardwareInput line;
        line.name = in.driver + ":" + in.id;
        line.role = in.role;
        line.reason = in.reason;
        line.active = active(named_indices_[i]);
        line.assigned = true;
        // The driver of the board knows the level of its fixed inputs.
        line.active_high = true;
        line.delay_ms = in.delay_ms;
        msg.inputs.push_back(line);
      }
    }
    inputs_pub_->publish(msg);
    inputs_sent_ = mask;
  }

  // Only in the output thread, so that the messages go out in the order they were made.
  void PublishStatus(const xcore::IoSnapshot& snapshot) {
    const auto& s = snapshot.status;
    HardwareStatus msg;
    msg.stamp = now();
    msg.emergency = s.blocked;
    msg.emergency_latched = s.latched;
    msg.emergency_reason = s.emergency_reason;
    msg.latch_count = s.latch_count;
    msg.telemetry_ok = s.telemetry_ok;
    msg.hold = s.held;
    msg.lift = s.lift;
    msg.stop = s.stop;
    msg.bumper_left = s.bumper_left;
    msg.bumper_right = s.bumper_right;
    msg.bumper = s.bumper_left || s.bumper_right;
    msg.rain = s.rain;
    msg.dock_contact = s.dock_contact;
    msg.dock_contact_raw = s.dock_contact_raw;
    msg.moving = s.moving;
    msg.blade_on = s.blade_on;
    msg.blade_runs_down = s.blade_runs_down;
    msg.blade_off_reason = static_cast<uint8_t>(s.blade_off_reason);
    if (s.battery.known) {
      msg.battery_source = HardwareStatus::BATTERY_SOURCE_ESTIMATE;
      msg.battery_voltage = static_cast<float>(s.battery.voltage);
      // Only the charge current is known: negative while charging, 0 otherwise.
      msg.battery_current = s.battery.charge_current > 0 ? static_cast<float>(-s.battery.charge_current) : 0.0f;
      const double level = xcore::BatteryFraction(s.battery.voltage, battery_empty_voltage_, battery_full_voltage_);
      msg.battery_percentage = static_cast<uint8_t>(std::lround(level * 100.0));
    }
    msg.blade_motor = MotorMessage(s.blade_motor);
    msg.left_motor = MotorMessage(s.left_motor);
    msg.right_motor = MotorMessage(s.right_motor);
    if (snapshot.linked) {
      msg.link_messages_ok = snapshot.link_received;
      msg.link_errors = snapshot.link_dropped;
    }
    status_pub_->publish(msg);
    if (s.inputs != inputs_sent_) PublishInputs(s.inputs);
    if (s.blade_on != blade_on_logged_) {
      blade_on_logged_ = s.blade_on;
      if (s.blade_on) {
        RCLCPP_INFO(get_logger(), "Blade on");
      } else {
        RCLCPP_INFO(get_logger(), "Blade off: %s", BladeOffText(s.blade_off_reason));
      }
    }
    if (s.emergency_reason != logged_reason_) {
      logged_reason_ = s.emergency_reason;
      RCLCPP_INFO(get_logger(), "Emergency reason 0x%x", s.emergency_reason);
    }
  }

  // Executor callbacks: computing under the lock of the I/O core, their lines through the outbox.
  void OnEmergency(const mowbite_msgs::srv::SetEmergency::Request& req,
                   mowbite_msgs::srv::SetEmergency::Response& res) {
    auto& log = Io().outbox().log;
    if (req.latch) {
      const uint32_t bits = req.bits ? req.bits : xcore::kReasonHighLevel;
      if (!Io().LatchEmergency(bits)) {
        log.Error(mowbite_outbox::Format("Refused to latch with reason bits 0x%x: %s", bits,
                                         mowbite_hold::kHostLatchRefusal));
        res.success = false;
        res.message = mowbite_hold::kHostLatchRefusal;
        return;
      }
      log.Warn(mowbite_outbox::Format("Emergency latched by request (bits 0x%x): %s", bits, req.reason.c_str()));
      res.message = "latched";
    } else {
      log.Info("Emergency release requested: " + req.reason);
      std::optional<xcore::ReleaseRefusal> refused;
      // /proc before the lock: the I/O thread does not wait for it.
      if (auto foreign = xcore::ForeignHosts(bind_ip_, group_port_)) {
        refused = xcore::ReleaseRefusal{"FOREIGN_HOST", *foreign};
      } else {
        refused = Io().ReleaseEmergency(req.latch_count);
      }
      if (refused) {
        log.Error("Emergency release refused: " + refused->message);
        res.success = false;
        res.message = "release refused: " + refused->message;
        res.code = refused->code;
        res.value = static_cast<float>(refused->value);
        res.limit = static_cast<float>(refused->limit);
        return;
      }
      res.message = "release requested";
    }
    res.success = true;
  }

  void OnBlade(const mowbite_msgs::srv::SetBlade::Request& req, mowbite_msgs::srv::SetBlade::Response& res) {
    xcore::BladeRequest request;
    request.on = req.on;
    request.speed_percent = req.speed_percent;
    request.height_mm = req.height_mm;
    request.lease_s = req.lease_s;
    auto result = Io().SetBlade(request, &res.emergency_reason);
    res.success = result == xcore::BladeResult::kOk;
    res.message = xcore::BladeResultText(result);
    if (!res.success && blade_refused_log_.Allow(MonotonicSeconds())) {
      Io().outbox().log.Warn("Blade request refused: " + res.message);
    }
  }

  // The board charges whenever the station delivers and has no input to stop it (charge_stop false).
  void OnCharge(const mowbite_msgs::srv::SetCharge::Request& req, mowbite_msgs::srv::SetCharge::Response& res) {
    Io().outbox().log.Warn(std::string("hw/charge ") + (req.on ? "on" : "off") +
                           " refused: the board controls charging");
    res.success = false;
    res.message = "charging is controlled by the board";
  }

  void OnSilence(const mowbite_msgs::srv::SilenceDriver::Request& req,
                 mowbite_msgs::srv::SilenceDriver::Response& res) {
    res.code = silence_max_s_ > 0 ? Io().Silence(req.seconds, req.blade) : "OUT_OF_RANGE";
    res.success = res.code.empty();
    char text[120];
    std::snprintf(text, sizeof(text), res.success ? "silent for %.2f s" : "silence of %.2f s refused", req.seconds);
    res.message = text;
    if (res.success) {
      Io().outbox().log.Warn(std::string("hw/silence: ") + text + ", then HIGH_LEVEL");
    } else {
      Io().outbox().log.Warn(std::string("hw/silence: ") + text + ": " + res.code);
    }
  }

  // After the answer the process ends with exit code 3 and nothing more to the board, as if it had crashed.
  void OnEnd(mowbite_msgs::srv::EndDriver::Response& res) {
    res.code = Io().Mute();
    res.success = res.code.empty();
    res.message = res.success ? "ending with exit code 3" : "end refused";
    if (!res.success) {
      Io().outbox().log.Warn("hw/end refused: " + res.code);
      return;
    }
    RCLCPP_WARN(get_logger(), "hw/end: nothing more to the board, ending with exit code 3");
    end_timer_ = create_wall_timer(std::chrono::milliseconds(200), [] { std::_Exit(3); });
  }

  void OnRtcm(const mowbite_msgs::msg::Rtcm& msg) {
    if (!Io().PushRtcm(msg.data.data(), msg.data.size())) {
      rtcm_full_ = true;
      Io().outbox().wakeup.Notify();
    }
  }

  // Emplaced in the constructor before any callback or thread starts.
  xcore::XcoreIo& Io() {
    return *io_;  // NOLINT(bugprone-unchecked-optional-access)
  }

  std::optional<mowbite_hold::HoldWatch> hold_watch_;
  // What PollHold logged last, only for the output thread after the start.
  mowbite_hold::HoldView hold_logged_;
  xcore::InputConfig inputs_;
  // Where each named input stands in the mask of the board.
  const std::vector<int> named_indices_ = xcore::NamedIndices(inputs_);
  std::optional<xcore::XcoreIo> io_;
  // Made before the I/O thread starts, which alone signs it.
  std::unique_ptr<mowbite_watch::Watch> io_watch_;
  std::thread output_thread_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::OnShutdownCallbackHandle on_shutdown_;

  std::string platform_;
  // robot_firmware: the variant of the firmware the board runs as.
  std::string robot_variant_;
  uint32_t bind_ip_ = 0;
  uint16_t group_port_ = 0;
  std::string imu_frame_id_;
  std::string gnss_source_;
  std::string gnss_frame_id_ = "map";
  // GNSS: the converter and what was reported of it belong to the output thread.
  std::optional<xcore::GnssConverter> gnss_;
  double max_correction_age_s_ = 0;
  double last_gga_s_ = -1e9;
  uint64_t reported_downgrades_ = 0;
  uint64_t reported_repeats_ = 0;
  double blade_lease_max_s_ = 0;
  double max_linear_speed_ = 0;
  double max_angular_speed_ = 0;
  double battery_empty_voltage_ = 0;
  double battery_full_voltage_ = 0;
  double failsafe_without_host_s_ = -1;
  double silence_max_s_ = 0;
  std::string safety_measurement_date_;
  std::vector<std::string> obstacle_sources_;
  int64_t obstacle_mode_max_ = 1;
  bool allow_blade_ = false;
  // Only the output thread.
  bool blade_on_logged_ = false;
  uint32_t logged_reason_ = 0;
  // The mask hw/inputs went out with the last time.
  std::optional<uint64_t> inputs_sent_;
  uint64_t send_failed_ = 0;
  uint64_t late_ticks_ = 0;
  double late_max_s_ = 0;
  uint64_t rtcm_closed_total_ = 0;
  bool rtcm_closed_pending_ = false;
  bool rtcm_full_pending_ = false;
  uint64_t dropped_twists_ = 0;
  uint64_t dropped_imu_ = 0;
  uint64_t dropped_gps_ = 0;
  uint64_t dropped_lines_ = 0;
  mowbite_outbox::Throttle send_failed_log_{kCountLogS};
  mowbite_outbox::Throttle late_tick_log_{kCountLogS};
  mowbite_outbox::Throttle rtcm_closed_log_{kCountLogS};
  mowbite_outbox::Throttle rtcm_full_log_{kCountLogS};
  mowbite_outbox::Throttle dropped_log_{kCountLogS};
  // Set by the executor, read by the output thread.
  std::atomic<bool> rtcm_full_{false};
  // Only the executor, whose callbacks run one at a time.
  mowbite_outbox::Throttle blade_refused_log_{5.0};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<HardwareStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::HardwareInputs>::SharedPtr inputs_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr capabilities_pub_;
  rclcpp::Publisher<GnssFix>::SharedPtr pose_pub_;
  rclcpp::Publisher<GnssQuality>::SharedPtr quality_pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr garden_sub_;
  std::mutex garden_mutex_;
  std::optional<mowbite_gnss::Datum> garden_;
  // The datum of the poses, used by the output thread only.
  std::optional<mowbite_gnss::Datum> datum_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr datum_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr params_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gga_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorSpec>::SharedPtr sensor_info_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorValue>::SharedPtr sensor_value_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::Rtcm>::SharedPtr rtcm_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Service<mowbite_msgs::srv::SetEmergency>::SharedPtr emergency_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetBlade>::SharedPtr blade_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetCharge>::SharedPtr charge_srv_;
  rclcpp::Subscription<mowbite_msgs::msg::SetupMotion>::SharedPtr setup_motion_sub_;
  rclcpp::Service<mowbite_msgs::srv::SilenceDriver>::SharedPtr silence_srv_;
  rclcpp::Service<mowbite_msgs::srv::EndDriver>::SharedPtr end_srv_;
  // The board takes and plays files now, as hw/capabilities went out last.
  std::atomic<bool> sound_available_{false};
  rclcpp::Publisher<mowbite_msgs::msg::SoundState>::SharedPtr sound_state_pub_;
  rclcpp::Service<mowbite_msgs::srv::SoundFile>::SharedPtr sound_put_srv_;
  rclcpp::Service<mowbite_msgs::srv::SoundFile>::SharedPtr sound_remove_srv_;
  rclcpp::Subscription<mowbite_msgs::msg::SoundPlay>::SharedPtr sound_play_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::SoundTone>::SharedPtr sound_tone_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sound_stop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr firmware_sounds_sub_;
  rclcpp::TimerBase::SharedPtr end_timer_;
};

}  // namespace xcore_driver

RCLCPP_COMPONENTS_REGISTER_NODE(xcore_driver::XcoreNode)
