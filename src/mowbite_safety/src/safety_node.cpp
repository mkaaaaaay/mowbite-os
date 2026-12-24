#include <algorithm>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/drive_command.hpp>
#include <mowbite_msgs/msg/gps_limits.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/align.hpp>
#include <mowbite_msgs/blade.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/map_status.hpp>
#include <mowbite_msgs/msg/safety_status.hpp>
#include <mowbite_msgs/msg/setup_motion.hpp>
#include <mowbite_journal/node_options.h>
#include <mowbite_msgs/srv/remote_stop.hpp>
#include <mowbite_msgs/srv/set_emergency.hpp>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <utility>
#include <vector>

#include "mowbite_hold/firmware.h"
#include "mowbite_hold/lock.h"
#include "mowbite_safety/safety_filter.h"
#include "mowbite_safety/safety_journal.h"
#include "mowbite_watch/attach.h"

namespace mowbite_safety {

namespace {

using mowbite_msgs::msg::DriveCommand;
using mowbite_msgs::msg::HardwareStatus;
using mowbite_msgs::srv::RemoteStop;
using mowbite_msgs::srv::SetEmergency;

// The driver answers a release at once; the logic waits a little longer for this answer.
constexpr double kDriverAnswerS = 2.0;
// A stop without a login is answered once hw/status shows its latch, or after this many s with neither.
constexpr double kStopAnswerS = 3.0;
// Characters of the client id of a stop in the log at most.
constexpr size_t kMaxClientLog = 64;
// The watch of S2 (s): silent for longer, the process ends and the blade stops with it (G22, G39).
constexpr double kWatchLimit = 2.0;
// Beyond about 11 degrees of error in the direction of the marker the station frame is no guide for the dock source.
constexpr double kMaxDockAccuracyPerM = 0.2;

static_assert(kReasonTilt == HardwareStatus::REASON_TILT);
static_assert(kReasonFence == HardwareStatus::REASON_FENCE);
static_assert(kReasonHighLevel == HardwareStatus::REASON_HIGH_LEVEL);
static_assert(kReasonRemoteStop == HardwareStatus::REASON_REMOTE_STOP);
static_assert(static_cast<uint8_t>(Source::kStop) == DriveCommand::SOURCE_STOP);
static_assert(static_cast<uint8_t>(Source::kTeleop) == DriveCommand::SOURCE_TELEOP);
static_assert(static_cast<uint8_t>(Source::kFollower) == DriveCommand::SOURCE_FOLLOWER);
static_assert(static_cast<uint8_t>(Source::kCalibration) == DriveCommand::SOURCE_CALIBRATION);
static_assert(static_cast<uint8_t>(Source::kDock) == DriveCommand::SOURCE_DOCK);
static_assert(static_cast<uint8_t>(Source::kSetup) == DriveCommand::SOURCE_SETUP);
static_assert(static_cast<uint8_t>(Source::kAlign) == DriveCommand::SOURCE_ALIGN);
static_assert(kAlignMaxLinear == DriveCommand::ALIGN_MAX_LINEAR);
static_assert(kAlignDistance == DriveCommand::ALIGN_DISTANCE);
static_assert(kAlignMaxMove == DriveCommand::ALIGN_MAX_MOVE);
static_assert(kAlignMargin == DriveCommand::ALIGN_MARGIN);

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

rclcpp::QoS LatchedQos(size_t depth = 1) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

std::string BitNames(uint32_t bits) {
  std::string names;
  if (bits & kReasonHighLevel) names = "HIGH_LEVEL";
  if (bits & kReasonTilt) names += names.empty() ? "TILT" : ", TILT";
  if (bits & kReasonFence) names += names.empty() ? "FENCE" : ", FENCE";
  if (bits & kReasonUnexpectedRestart) names += names.empty() ? "UNEXPECTED_RESTART" : ", UNEXPECTED_RESTART";
  if (bits & kReasonRemoteStop) names += names.empty() ? "REMOTE_STOP" : ", REMOTE_STOP";
  return names;
}

}  // namespace

// S2, the only writer of hw/cmd_vel: passes the drive commands of the logic (safety/drive) that SafetyFilter allows,
// latches TILT, FENCE, UNEXPECTED_RESTART and HIGH_LEVEL (a safety check failed) over hw/emergency, and lets a release
// of the logic (safety/release_emergency) through to the driver only while the mower is not tilted; the driver's answer
// is the answer to the logic. safety/stop is the stop without a login: REMOTE_STOP unless the mower is proven at rest.
class SafetyNode : public rclcpp::Node {
 public:
  explicit SafetyNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_safety", mowbite_component::StartupOnly(options)),
        journal_(mowbite_journal::OpenFromParameters(*this)),
        filter_(journal_, LoadConfig()),
        journal_watch_(journal_) {
    journal_timer_ = create_wall_timer(std::chrono::seconds(10), [this] { journal_watch_.Check(get_logger()); });
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("hw/cmd_vel", 10);
    status_pub_ = create_publisher<mowbite_msgs::msg::SafetyStatus>("safety/status", 10);
    emergency_client_ = create_client<SetEmergency>("hw/emergency");

    drive_sub_ = create_subscription<DriveCommand>(
        "safety/drive", 10, [this](const DriveCommand::ConstSharedPtr& msg) { OnDrive(*msg); });
    hw_sub_ = create_subscription<HardwareStatus>("hw/status", 10, [this](const HardwareStatus::ConstSharedPtr& msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = MonotonicSeconds();
      // Without telemetry the driver cannot stop the mower either.
      filter_.Call<&SafetyFilter::OnHardware>(msg->emergency || !msg->telemetry_ok, msg->emergency_reason, now);
      filter_.Call<&SafetyFilter::OnRest>(msg->wheels_at_rest, msg->blade_at_rest, mowbite_msgs::BladeMayTurn(*msg),
                                          now);
      filter_.Call<&SafetyFilter::OnBlade>(msg->blade_on);
      if (!pending_stops_.empty() && filter_.View().RemoteStopShown(now)) AnswerStops(true, "");
    });
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](const mowbite_msgs::msg::RobotState::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          const bool idle = msg->current_state == "IDLE" && msg->current_sub_state.empty() && !msg->starting;
          filter_.Call<&SafetyFilter::OnLogicState>(idle, MonotonicSeconds());
        });
    caps_sub_ = create_subscription<mowbite_msgs::msg::HardwareCapabilities>(
        "hw/capabilities", LatchedQos(), [this](const mowbite_msgs::msg::HardwareCapabilities::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::OnCapabilities>(!msg->safety_measurement_date.empty(), msg->max_linear_speed,
                                                      msg->max_angular_speed);
        });
    setup_sub_ = create_subscription<mowbite_msgs::msg::SetupMotion>(
        "setup/motion", 10, [this](const mowbite_msgs::msg::SetupMotion::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::OnSetupMotion>(msg->active, msg->raised, msg->max_linear, msg->max_angular,
                                                     MonotonicSeconds());
        });
    imu_in_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { OnImu(*msg); });
    pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
        "localization/pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (std::exchange(rtk_float_, msg->rtk_float) != msg->rtk_float) {
            filter_.Call<&SafetyFilter::SetRtkFloat>(msg->rtk_float);
          }
          filter_.Call<&SafetyFilter::OnPose>(msg->x, msg->y, msg->position_accuracy, msg->heading_valid,
                                              MonotonicSeconds());
        });
    // Published only on a platform with a dock marker; without it SOURCE_DOCK never passes.
    dock_pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
        "localization/dock_pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::OnDockPose>(msg->x, msg->y, msg->position_accuracy, msg->heading_valid,
                                                  MonotonicSeconds());
        });
    map_sub_ = create_subscription<std_msgs::msg::String>(
        "map/json", LatchedQos(), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::SetMap>(msg->data);
        });
    map_status_sub_ = create_subscription<mowbite_msgs::msg::MapStatus>(
        "map/status", LatchedQos(), [this](const mowbite_msgs::msg::MapStatus::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::SetMapFits>(msg->datum_state == mowbite_msgs::msg::MapStatus::DATUM_MATCH &&
                                                  msg->frame_open.empty());
        });
    // max_position_accuracy of the parameter files holds until the logic tells its own (params.set).
    limits_sub_ = create_subscription<mowbite_msgs::msg::GpsLimits>(
        "logic/gps_limits", LatchedQos(), [this](const mowbite_msgs::msg::GpsLimits::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          filter_.Call<&SafetyFilter::SetMaxPositionAccuracy>(msg->max_position_accuracy);
        });
    // The mounting of the IMU (robot.geometry imu_roll, imu_pitch): the tilt counts from it.
    params_sub_ = create_subscription<std_msgs::msg::String>(
        "bridge/params", LatchedQos(50),
        [this](const std_msgs::msg::String::ConstSharedPtr& msg) { OnParams(msg->data); });
    release_srv_ = create_service<SetEmergency>(
        "safety/release_emergency",
        [this](const std::shared_ptr<rmw_request_id_t>& header, const SetEmergency::Request::SharedPtr& req) {
          OnRelease(header, *req);
        });
    stop_srv_ = create_service<RemoteStop>(
        "safety/stop", [this](const std::shared_ptr<rmw_request_id_t>& header, const RemoteStop::Request::SharedPtr& req) {
          OnStop(header, *req);
        });
    // The restart hold of the logic, the lock of the setup program and the firmware hold, looked at with every tick;
    // empty without data_dir. The last two are read before the first command.
    const std::string data_dir = declare_parameter("data_dir", std::string());
    if (data_dir.empty()) {
      RCLCPP_WARN(get_logger(), "No data_dir: neither the restart hold, the lock of the setup program nor the firmware "
                                "hold counts");
    }
    restart_hold_path_ = data_dir.empty() ? "" : data_dir + "/" + mowbite_hold::kRestartHoldFile;
    lock_watch_ = std::make_unique<mowbite_hold::SafetyLockWatch>(
        data_dir.empty() ? "" : data_dir + "/" + mowbite_hold::kSafetyLockFile);
    firmware_watch_ = std::make_unique<mowbite_hold::FirmwareHoldWatch>(
        data_dir.empty() ? "" : data_dir + "/" + mowbite_hold::kFirmwareHoldFile);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      PollLock();
    }
    lock_unwritten_sub_ = create_subscription<std_msgs::msg::Bool>(
        mowbite_hold::kLockUnwrittenTopic, LatchedQos(), [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          lock_watch_->SetUnwritten(msg->data);
          PollLock();
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { OnTimer(); });
    watch_ = mowbite_watch::Attach(*this, kWatchLimit);
  }

 private:
  SafetyConfig LoadConfig() {
    SafetyConfig config;
    config.tilt_limit = declare_parameter("tilt_limit", config.tilt_limit);
    config.tilt_time = declare_parameter("tilt_time", config.tilt_time);
    config.tilt_release = declare_parameter("tilt_release", config.tilt_release);
    config.fence_margin = declare_parameter("fence_margin", config.fence_margin);
    config.imu_timeout = declare_parameter("imu_timeout", config.imu_timeout);
    config.pose_timeout = declare_parameter("pose_timeout", config.pose_timeout);
    config.hw_timeout = declare_parameter("hw_status_timeout", config.hw_timeout);
    config.max_position_accuracy = declare_parameter("max_position_accuracy", config.max_position_accuracy);
    config.dock_max_position_accuracy =
        declare_parameter("dock_max_position_accuracy", config.dock_max_position_accuracy);
    config.dock_accuracy_per_m = declare_parameter("dock_accuracy_per_m", config.dock_accuracy_per_m);
    config.ramp_linear = declare_parameter("ramp_linear", config.ramp_linear);
    config.ramp_angular = declare_parameter("ramp_angular", config.ramp_angular);
    // Values that would let the filter pass everything or nothing keep it from starting; without it nothing moves.
    if (!(config.tilt_release > 0 && config.tilt_release < config.tilt_limit && config.tilt_limit < 90) ||
        !(config.tilt_time >= 0) || !(config.fence_margin >= 0) || !(config.imu_timeout > 0) ||
        !(config.pose_timeout > 0) || !(config.hw_timeout > 0) || !(config.dock_max_position_accuracy > 0) ||
        !(config.max_position_accuracy > 0 && config.max_position_accuracy <= kMaxPositionAccuracyCeiling) ||
        !(config.dock_accuracy_per_m >= 0 && config.dock_accuracy_per_m <= kMaxDockAccuracyPerM) ||
        !(config.ramp_linear >= 0 && std::isfinite(config.ramp_linear)) ||
        !(config.ramp_angular >= 0 && std::isfinite(config.ramp_angular))) {
      throw std::invalid_argument(
          "mowbite_safety: tilt_release < tilt_limit < 90, timeouts and dock_max_position_accuracy above 0, "
          "max_position_accuracy above 0 and at most 0.3, "
          "dock_accuracy_per_m from 0 to 0.2, ramp_linear and ramp_angular 0 or above needed");
    }
    RCLCPP_INFO(get_logger(), "Tilt limit %.1f deg for %.1f s, release below %.1f deg; fence %.2f m beyond the areas; "
                "commands grow at most %.2f m/s2 and %.2f rad/s2 (0 for no limit)",
                config.tilt_limit, config.tilt_time, config.tilt_release, config.fence_margin, config.ramp_linear,
                config.ramp_angular);
    return config;
  }

  void OnDrive(const DriveCommand& msg) {
    if (msg.source > DriveCommand::SOURCE_ALIGN) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Drive command of unknown source %u: stopped",
                            msg.source);
    }
    // An unknown source stops like the logic.
    const Source source =
        msg.source > DriveCommand::SOURCE_ALIGN ? Source::kStop : static_cast<Source>(msg.source);
    Decision decision;
    std::optional<LatchRequest> latch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = MonotonicSeconds();
      decision = filter_.Call<&SafetyFilter::OnCommand>(source, msg.twist.linear.x, msg.twist.angular.z, now);
      latch = filter_.Call<&SafetyFilter::TakeLatchRequest>(now);
    }
    if (decision.out) Publish(*decision.out);
    if (latch) SendLatch(*latch);
    if (decision.refusal.empty()) return;
    if (decision.conflict) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Refused the %s: %s (one source at a time)",
                            SourceName(source), decision.refusal.c_str());
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Refused the %s: %s", SourceName(source),
                           decision.refusal.c_str());
    }
  }

  void OnParams(const std::string& text) {
    const nlohmann::json json = nlohmann::json::parse(text, nullptr, false);
    if (!json.is_object() || json.value("node", "") != "/mowbite_geometry" || !json.contains("params")) return;
    const nlohmann::json& params = json["params"];
    if (params.is_object()) OnBody(params);
    if (!params.is_object() || !params.contains("imu_roll") || !params.contains("imu_pitch") ||
        !params["imu_roll"].is_number() || !params["imu_pitch"].is_number()) {
      return;
    }
    const double roll = params["imu_roll"].get<double>();
    const double pitch = params["imu_pitch"].get<double>();
    if (!std::isfinite(roll) || !std::isfinite(pitch)) return;
    if (!ImuMountingFits(roll, pitch)) {
      RCLCPP_WARN(get_logger(), "IMU mounting roll %.1f deg, pitch %.1f deg beyond %.0f deg: kept the one before",
                  roll * 180.0 / M_PI, pitch * 180.0 / M_PI, kMaxImuMounting * 180.0 / M_PI);
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (roll == imu_roll_ && pitch == imu_pitch_) return;
      imu_roll_ = roll;
      imu_pitch_ = pitch;
    }
    RCLCPP_INFO(get_logger(), "The tilt counts from the IMU's mounting: roll %.2f deg, pitch %.2f deg",
                roll * 180.0 / M_PI, pitch * 180.0 / M_PI);
  }

  // The body and the antenna of robot.geometry for the circle of the alignment; without their numbers kAlign does not
  // pass.
  void OnBody(const nlohmann::json& params) {
    const auto number = [&params](const char* key) {
      const auto value = params.find(key);
      return value != params.end() && value->is_number() ? value->get<double>() : std::nan("");
    };
    std::vector<Point2> outline;
    const auto points = params.find("robot_outline");
    if (points != params.end() && points->is_array()) {
      for (const auto& point : *points) {
        if (point.is_array() && point.size() == 2 && point[0].is_number() && point[1].is_number()) {
          outline.push_back({point[0].get<double>(), point[1].get<double>()});
        }
      }
    }
    const double radius = BodyRadius(number("robot_front"), number("robot_rear"), number("robot_width"), outline) +
                          mowbite_msgs::AlignBeyond(number("antenna_x"), number("antenna_y"));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (radius == body_radius_ || (std::isnan(radius) && std::isnan(body_radius_))) return;
      body_radius_ = radius;
      filter_.Call<&SafetyFilter::SetBodyRadius>(std::isfinite(radius) ? radius : 0.0);
    }
    RCLCPP_INFO(get_logger(), "The alignment keeps %.3f m for the body and the antenna in its circle", radius);
  }

  void OnImu(const sensor_msgs::msg::Imu& msg) {
    std::optional<Twist2> stop;
    std::optional<LatchRequest> latch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Without an orientation in the message: the tilt from gravity.
      const double tilt =
          msg.orientation_covariance[0] >= 0
              ? TiltFromOrientation(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w,
                                    imu_roll_, imu_pitch_)
              : TiltFromGravity(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
                                imu_roll_, imu_pitch_);
      const double now = MonotonicSeconds();
      filter_.Call<&SafetyFilter::OnTilt>(tilt, now);
      stop = filter_.Call<&SafetyFilter::Tick>(now);
      latch = filter_.Call<&SafetyFilter::TakeLatchRequest>(now);
    }
    if (stop) Publish(*stop);
    if (latch) SendLatch(*latch);
  }

  // Answered once the driver answered, or with the refusal of the filter at once.
  void OnRelease(const std::shared_ptr<rmw_request_id_t>& header, const SetEmergency::Request& req) {
    SetEmergency::Response res;
    res.success = false;
    if (req.latch) {
      res.message = "safety/release_emergency only releases";
      release_srv_->send_response(*header, res);
      return;
    }
    if (!emergency_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "hw/emergency is not available, emergency stays");
      res.message = "hw/emergency is not available";
      res.code = "DRIVER_MISSING";
      release_srv_->send_response(*header, res);
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = MonotonicSeconds();
    const Release release = filter_.Call<&SafetyFilter::OnRelease>(now);
    if (!release.allowed) {
      RCLCPP_WARN(get_logger(), "Emergency stays: %s", release.message.c_str());
      res.message = release.message;
      res.code = release.code;
      res.value = static_cast<float>(release.value);
      res.limit = static_cast<float>(release.limit);
      release_srv_->send_response(*header, res);
      return;
    }
    auto request = std::make_shared<SetEmergency::Request>();
    request->latch = false;
    request->reason = req.reason;
    request->latch_count = req.latch_count;
    auto sent = emergency_client_->async_send_request(
        request, [this, header](rclcpp::Client<SetEmergency>::SharedFuture future) { OnDriverAnswer(header, future); });
    pending_.push_back({header, sent.request_id, now});
  }

  // Answered at once at rest or when hw/status shows REMOTE_STOP already, else by AnswerStops.
  void OnStop(const std::shared_ptr<rmw_request_id_t>& header, const RemoteStop::Request& req) {
    const std::string client = req.client.substr(0, kMaxClientLog);
    std::optional<Twist2> stop;
    std::optional<LatchRequest> latch;
    RemoteStop::Response res;
    bool answer = true;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = MonotonicSeconds();
      const StopDecision decision = filter_.Call<&SafetyFilter::OnStop>(now);
      stop = filter_.Call<&SafetyFilter::Tick>(now);
      latch = filter_.Call<&SafetyFilter::TakeLatchRequest>(now);
      res.at_rest = !decision.latch;
      res.first = decision.first;
      res.message = decision.why;
      if (res.at_rest) ++rest_stops_;
      if (decision.latch && filter_.View().RemoteStopShown(now)) {
        res.stopped = true;
      } else if (decision.latch) {
        pending_stops_.push_back({header, now, decision.first, decision.why});
        answer = false;
      }
    }
    if (stop) Publish(*stop);
    if (latch) SendLatch(*latch);
    if (res.at_rest) {
      RCLCPP_INFO(get_logger(), "Stop without a login from %s: the mower is at rest, nothing latched", client.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Stop without a login from %s: %s", client.c_str(),
                  res.message.empty() ? "REMOTE_STOP is latched already" : res.message.c_str());
    }
    if (answer) stop_srv_->send_response(*header, res);
  }

  // Called with mutex_ held: every open stop gets stopped, or after kStopAnswerS neither.
  void AnswerStops(bool stopped, const std::string& message) {
    for (const PendingStop& pending : pending_stops_) {
      RemoteStop::Response res;
      res.stopped = stopped;
      res.first = pending.first;
      res.message = message.empty() ? pending.why : message;
      stop_srv_->send_response(*pending.header, res);
    }
    pending_stops_.clear();
  }

  // Called with mutex_ held.
  void ExpireStops(double now) {
    if (pending_stops_.empty() || now - pending_stops_.front().since <= kStopAnswerS) return;
    RCLCPP_ERROR(get_logger(), "hw/status does not show the REMOTE_STOP of a stop without a login, the latch stays");
    AnswerStops(false, "hw/status does not show the latch");
  }

  void OnDriverAnswer(const std::shared_ptr<rmw_request_id_t>& header,
                      rclcpp::Client<SetEmergency>::SharedFuture future) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = std::find_if(pending_.begin(), pending_.end(),
                           [&](const PendingRelease& p) { return p.header == header; });
    // Answered already as NO_ANSWER.
    if (it == pending_.end()) return;
    pending_.erase(it);
    const auto& response = future.get();
    if (!response->success) RCLCPP_WARN(get_logger(), "The driver refused the release: %s", response->message.c_str());
    filter_.Call<&SafetyFilter::OnReleaseAnswer>(response->success, MonotonicSeconds());
    release_srv_->send_response(*header, *response);
  }

  // Called with mutex_ held: releases the driver did not answer in time.
  void ExpirePending(double now) {
    for (auto it = pending_.begin(); it != pending_.end();) {
      if (now - it->sent_s <= kDriverAnswerS) {
        ++it;
        continue;
      }
      emergency_client_->remove_pending_request(it->request_id);
      RCLCPP_ERROR(get_logger(), "hw/emergency did not answer the release, emergency stays");
      filter_.Call<&SafetyFilter::OnReleaseAnswer>(false, now);
      SetEmergency::Response res;
      res.success = false;
      res.message = "hw/emergency did not answer";
      res.code = "NO_ANSWER";
      release_srv_->send_response(*it->header, res);
      it = pending_.erase(it);
    }
  }

  void OnTimer() {
    std::optional<Twist2> stop;
    std::optional<LatchRequest> latch;
    mowbite_msgs::msg::SafetyStatus status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = MonotonicSeconds();
      ExpirePending(now);
      ExpireStops(now);
      if (!restart_hold_path_.empty()) {
        filter_.Call<&SafetyFilter::OnRestartHold>(mowbite_hold::RestartHoldPresent(restart_hold_path_));
      }
      PollLock();
      stop = filter_.Call<&SafetyFilter::Tick>(now);
      latch = filter_.Call<&SafetyFilter::TakeLatchRequest>(now);
      status.latched = filter_.View().Latched();
      status.tilt_deg = static_cast<float>(filter_.View().TiltDeg(now));
      status.fence_distance = static_cast<float>(filter_.View().FenceDistance(now));
      status.autonomous_ok = filter_.View().AutonomousOk(now);
      status.dock_ok = filter_.View().DockOk(now);
      status.owner = static_cast<uint8_t>(filter_.View().Owner(now));
      status.refused = filter_.View().Refused();
      status.last_refusal = filter_.View().LastRefusal();
      status.lock_closed = filter_.View().LockClosed();
      status.rest_stops = rest_stops_;
    }
    if (stop) Publish(*stop);
    if (latch) SendLatch(*latch);
    status.stamp = now();
    status_pub_->publish(status);
  }

  // Called with mutex_ held: the lock and the firmware hold go to the filter when they changed.
  void PollLock() {
    const bool was_held = firmware_watch_->last().closed;
    const mowbite_hold::FirmwareHold& firmware = firmware_watch_->Poll();
    if (firmware.closed != was_held) {
      if (firmware.closed) {
        RCLCPP_WARN(get_logger(), "Nothing drives: %s", mowbite_hold::FirmwareHoldText(firmware).c_str());
      } else {
        RCLCPP_INFO(get_logger(), "The firmware of the boards is finished, drives are allowed again");
      }
      filter_.Call<&SafetyFilter::OnFirmwareHold>(firmware.closed);
    }
    const mowbite_hold::SafetyLock& lock = lock_watch_->Poll();
    const LockSeen seen{lock.closed, lock.unreadable, lock.failures};
    if (lock_seen_ && *lock_seen_ == seen) return;
    if (lock.closed) RCLCPP_WARN(get_logger(), "Autonomous drives are locked: %s", lock.text.c_str());
    if (lock_seen_ && !lock.closed) RCLCPP_INFO(get_logger(), "The setup program opened the lock again");
    lock_seen_ = seen;
    filter_.Call<&SafetyFilter::OnSafetyLock>(lock.closed, lock.unreadable, lock.failures);
  }

  void Publish(const Twist2& twist) {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = twist.linear;
    msg.angular.z = twist.angular;
    cmd_pub_->publish(msg);
  }

  void SendLatch(const LatchRequest& latch) {
    if (latch.again) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "hw/status does not show %s yet, latching again",
                           BitNames(latch.bits).c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Emergency %s: %s", BitNames(latch.bits).c_str(), latch.reason.c_str());
    }
    // The filter blocks by its own latch meanwhile and asks again every second.
    if (!emergency_client_->service_is_ready()) return;
    auto request = std::make_shared<SetEmergency::Request>();
    request->latch = true;
    request->bits = latch.bits;
    request->reason = latch.reason;
    emergency_client_->async_send_request(request, [this](rclcpp::Client<SetEmergency>::SharedFuture future) {
      const auto& response = future.get();
      if (!response->success) {
        RCLCPP_ERROR(get_logger(), "hw/emergency refused the latch: %s", response->message.c_str());
      }
    });
  }

  struct LockSeen {
    bool closed;
    bool unreadable;
    uint32_t failures;
    bool operator==(const LockSeen& other) const {
      return closed == other.closed && unreadable == other.unreadable && failures == other.failures;
    }
  };

  struct PendingStop {
    std::shared_ptr<rmw_request_id_t> header;
    double since;
    bool first;
    std::string why;
  };

  struct PendingRelease {
    std::shared_ptr<rmw_request_id_t> header;
    int64_t request_id;
    double sent_s;
  };

  std::mutex mutex_;
  // Null without journal_dir.
  mowbite_journal::Journal* journal_;
  mowbite_journal::Journaled<SafetyFilter> filter_;
  // As the filter has it.
  bool rtk_float_ = false;
  mowbite_journal::JournalWatch journal_watch_;
  rclcpp::TimerBase::SharedPtr journal_timer_;
  // Releases of the logic waiting for the driver's answer.
  std::vector<PendingRelease> pending_;
  // Stops without a login waiting for hw/status to show their latch, oldest first.
  std::vector<PendingStop> pending_stops_;
  uint32_t rest_stops_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Client<SetEmergency>::SharedPtr emergency_client_;
  rclcpp::Subscription<DriveCommand>::SharedPtr drive_sub_;
  rclcpp::Subscription<HardwareStatus>::SharedPtr hw_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr caps_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::SetupMotion>::SharedPtr setup_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_in_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr dock_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MapStatus>::SharedPtr map_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_unwritten_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::GpsLimits>::SharedPtr limits_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr params_sub_;
  rclcpp::Service<SetEmergency>::SharedPtr release_srv_;
  rclcpp::Service<RemoteStop>::SharedPtr stop_srv_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  std::string restart_hold_path_;
  std::unique_ptr<mowbite_hold::SafetyLockWatch> lock_watch_;
  std::unique_ptr<mowbite_hold::FirmwareHoldWatch> firmware_watch_;
  std::optional<LockSeen> lock_seen_;
  // Level until the geometry is there.
  // The last one of bridge/params, NaN before the first.
  double body_radius_ = std::nan("");
  double imu_roll_ = 0.0;
  double imu_pitch_ = 0.0;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_safety

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_safety::SafetyNode)
