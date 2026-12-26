#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <initializer_list>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_hold/lock.h>
#include <mowbite_msgs/action/follow_path.hpp>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/drive_gate.hpp>
#include <mowbite_msgs/msg/gps_limits.hpp>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/spot_turn.hpp>
#include <mowbite_msgs/srv/ways_out.hpp>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <utility>
#include <vector>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "mowbite_follower/guard.h"
#include "mowbite_follower/path_follower.h"
#include "mowbite_watch/attach.h"
#include "mowbite_watch/tick_gap.h"

namespace mowbite_follower {

namespace {

using FollowPath = mowbite_msgs::action::FollowPath;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;
using WaysOut = mowbite_msgs::srv::WaysOut;
// turn_feedback at most: up to 1 the loop of command and turn cannot swing up, whatever the delay of the wheels.
constexpr double kMaxTurnFeedback = 1.0;
// turn_hold_gain at most (1/s): above, the pose that comes a few tenths of a second late lets the hold swing.
constexpr double kMaxTurnHoldGain = 4.0;
// Drives back to the place of a turn on the spot that slid, at most this many in a row.
constexpr int kMaxSlideRetries = 5;
// s between two reports of hw/wheel_odom at most to count the turn in between, and without one until the wheels
// count as not reporting.
constexpr double kWheelGap = 0.2;
// m the pose may move deeper into an obstacle of the map while the mower gets out of it.
constexpr double kLineNoise = 0.02;
// m along a way the follower looks for a place where a refused turn at the start of a path goes, or where a body out
// of its room is in it again (the user 05.12. and 07.12.: up to 0.5 m).
constexpr double kEscapeMax = 0.5;
// m a way to get unstuck may be long at most (WaysOut stuck_m).
constexpr double kStuckMax = 0.5;
// s without logic/drive_gate after which a path with gate ends: the logic that sent it is gone.
constexpr double kGateLost = 5.0;

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double Yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

uint8_t TurnKind(Phase phase) {
  using mowbite_msgs::msg::SpotTurn;
  switch (phase) {
    case Phase::kCornerTurn: return SpotTurn::KIND_CORNER;
    case Phase::kRealign: return SpotTurn::KIND_REALIGN;
    case Phase::kGoalTurn: return SpotTurn::KIND_GOAL;
    default: return SpotTurn::KIND_START;
  }
}

double Degrees(double radians) { return radians * 180.0 / M_PI; }
double Radians(double degrees) { return degrees * M_PI / 180.0; }

Ring ToRing(const geometry_msgs::msg::Polygon& polygon) {
  Ring ring;
  for (const auto& p : polygon.points) ring.push_back({p.x, p.y});
  return ring;
}

}  // namespace

// Follows the paths of the follow_path action on follower/cmd_vel by localization/pose, or in the station frame on
// follower/dock_cmd_vel by localization/dock_pose; the logic passes them on to mowbite_safety. Stops by sending one
// zero and then nothing, the cmd_vel watchdog of the driver does the rest.
class FollowerNode : public rclcpp::Node {
 public:
  explicit FollowerNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_follower", mowbite_component::StartupOnly(options)) {
    FollowerConfig& c = follower_config_;
    SpeedLimits& v = c.speed;
    v.speed_fast = declare_parameter("speed_fast", v.speed_fast);
    v.speed_slow = declare_parameter("speed_slow", v.speed_slow);
    v.speed_turn = declare_parameter("speed_turn", v.speed_turn);
    v.acceleration = declare_parameter("acceleration", v.acceleration);
    v.deceleration = declare_parameter("deceleration", v.acceleration);
    v.turn_rate = declare_parameter("turn_rate", v.turn_rate);
    v.max_linear = declare_parameter("max_linear", v.max_linear);
    v.creep_speed = declare_parameter("creep_speed", v.creep_speed);
    c.max_angular = declare_parameter("max_angular", c.max_angular);
    c.min_turn_rate = declare_parameter("min_turn_rate", c.min_turn_rate);
    c.spot_max_angular = declare_parameter("spot_max_angular", c.spot_max_angular);
    c.turn_deceleration = declare_parameter("turn_deceleration", c.turn_deceleration);
    c.turn_feedback = declare_parameter("turn_feedback", c.turn_feedback);
    c.turn_feedback_max = declare_parameter("turn_feedback_max", c.turn_feedback_max);
    c.turn_hold_gain = declare_parameter("turn_hold_gain", c.turn_hold_gain);
    c.turn_hold_deadband = declare_parameter("turn_hold_deadband", c.turn_hold_deadband);
    c.wheel_min_speed = declare_parameter("wheel_min_speed", c.wheel_min_speed);
    turn_fix_timeout_ = declare_parameter("turn_fix_timeout", 0.5);
    gate_timeout_ = declare_parameter("gate_timeout", 0.5);
    c.max_start_distance = declare_parameter("max_start_distance", c.max_start_distance);
    c.goal_tolerance = declare_parameter("goal_tolerance", c.goal_tolerance);
    // Angles in degrees.
    c.corner_angle = Radians(declare_parameter("corner_angle", Degrees(c.corner_angle)));
    c.max_drive_angle = Radians(declare_parameter("max_drive_angle", Degrees(c.max_drive_angle)));
    c.min_arc_radius = declare_parameter("min_arc_radius", c.min_arc_radius);
    c.steering.approach_distance = declare_parameter("approach_distance", c.steering.approach_distance);
    c.steering.approach_angle = Radians(declare_parameter("approach_angle", Degrees(c.steering.approach_angle)));
    c.steering.heading_gain = declare_parameter("heading_gain", c.steering.heading_gain);
    c.phase_timeout = declare_parameter("phase_timeout", c.phase_timeout);
    c.progress_timeout = declare_parameter("progress_timeout", c.progress_timeout);
    guard_config_.pose_timeout = declare_parameter("pose_timeout", guard_config_.pose_timeout);
    guard_config_.hw_timeout = declare_parameter("hw_status_timeout", guard_config_.hw_timeout);
    guard_config_.max_position_accuracy = declare_parameter("max_position_accuracy", guard_config_.max_position_accuracy);
    dock_max_position_accuracy_ = declare_parameter("dock_max_position_accuracy", 0.03);
    dock_accuracy_per_m_ = declare_parameter("dock_accuracy_per_m", 0.09);
    if (!(dock_max_position_accuracy_ > 0) || !(dock_accuracy_per_m_ >= 0) || !(v.acceleration > 0) ||
        !(v.deceleration > 0) || !(c.spot_max_angular >= 0) || !(c.turn_deceleration >= 0) ||
        !(c.turn_feedback >= 0 && c.turn_feedback <= kMaxTurnFeedback) || !(c.turn_feedback_max >= 0) ||
        !(c.turn_hold_gain >= 0 && c.turn_hold_gain <= kMaxTurnHoldGain) || !(c.turn_hold_deadband >= 0) ||
        !(c.wheel_min_speed >= 0) || !(turn_fix_timeout_ >= 0)) {
      throw std::invalid_argument(
          "mowbite_follower: dock_max_position_accuracy, acceleration and deceleration above 0, dock_accuracy_per_m, "
          "spot_max_angular, turn_deceleration, turn_feedback_max, turn_hold_deadband, wheel_min_speed and "
          "turn_fix_timeout from 0, "
          "turn_feedback from 0 to 1, turn_hold_gain from 0 to 4 needed");
    }
    guard_config_.max_cross_track = declare_parameter("max_cross_track", guard_config_.max_cross_track);
    guard_config_.max_turn_slide = declare_parameter("max_turn_slide", guard_config_.max_turn_slide);
    c.turn_slide_retries = static_cast<int>(declare_parameter("turn_slide_retries", int64_t{0}));
    c.turn_retry_rate = declare_parameter("turn_retry_rate", c.turn_retry_rate);
    if (!(guard_config_.max_turn_slide >= 0) || c.turn_slide_retries < 0 || c.turn_slide_retries > kMaxSlideRetries ||
        !(c.turn_retry_rate > 0 && c.turn_retry_rate <= 1)) {
      throw std::invalid_argument("mowbite_follower: max_turn_slide from 0, turn_slide_retries from 0 to 5 and "
                                  "turn_retry_rate above 0 up to 1 needed");
    }
    SlopeConfig slope;
    slope.speed = declare_parameter("slope_speed", slope.speed);
    slope.angle = Radians(declare_parameter("slope_angle", Degrees(slope.angle)));
    slope.release = Radians(declare_parameter("slope_release", Degrees(slope.release)));
    slope.release_time = declare_parameter("slope_release_time", slope.release_time);
    if (!(slope.speed == 0 || (slope.speed >= v.creep_speed && std::isfinite(slope.speed))) ||
        !(slope.release > 0 && slope.release <= slope.angle && slope.angle < M_PI / 2) ||
        !(slope.release_time >= 0 && std::isfinite(slope.release_time))) {
      throw std::invalid_argument("mowbite_follower: slope_speed 0 or from creep_speed, 0 < slope_release <= "
                                  "slope_angle < 90 and slope_release_time from 0 needed");
    }
    slope_ = SlopeCap(slope);
    geofence_margin_ = declare_parameter("geofence_margin", 0.5);
    turn_room_tolerance_ = declare_parameter("turn_room_tolerance", turn_room_tolerance_);
    line_tolerance_ = declare_parameter("line_tolerance", line_tolerance_);
    max_line_escape_ = declare_parameter("max_line_escape", max_line_escape_);
    hard_edge_tolerance_ = declare_parameter("hard_edge_tolerance", hard_edge_tolerance_);
    float_edge_distance_ = declare_parameter("float_edge_distance", float_edge_distance_);
    const double rate = declare_parameter("control_rate", 20.0);
    // Every limit a number in its range: one that is no number would switch its check off.
    const auto above = [](std::initializer_list<double> values) {
      return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x) && x > 0; });
    };
    const auto from_zero = [](std::initializer_list<double> values) {
      return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x) && x >= 0; });
    };
    if (!above({c.max_angular, v.max_linear, v.speed_fast, v.speed_slow, v.speed_turn, v.creep_speed, v.turn_rate,
                c.steering.approach_distance, c.steering.heading_gain, guard_config_.pose_timeout,
                guard_config_.hw_timeout, guard_config_.max_cross_track, guard_config_.max_position_accuracy,
                gate_timeout_, rate, c.phase_timeout, c.progress_timeout, c.max_start_distance, c.goal_tolerance}) ||
        !from_zero({geofence_margin_, turn_room_tolerance_, line_tolerance_, max_line_escape_, hard_edge_tolerance_,
                    float_edge_distance_})) {
      throw std::invalid_argument(
          "mowbite_follower: max_angular, max_linear, speed_fast, speed_slow, speed_turn, creep_speed, turn_rate, "
          "approach_distance, heading_gain, pose_timeout, hw_status_timeout, max_cross_track, max_position_accuracy, "
          "gate_timeout, control_rate, phase_timeout, progress_timeout, max_start_distance and goal_tolerance above 0, "
          "geofence_margin, turn_room_tolerance, line_tolerance, max_line_escape, hard_edge_tolerance and "
          "float_edge_distance from 0 needed");
    }
    // The lock of the setup program, looked at with every step of a path; empty without data_dir.
    const std::string data_dir = declare_parameter("data_dir", std::string());
    lock_watch_ = std::make_unique<mowbite_hold::SafetyLockWatch>(
        data_dir.empty() ? "" : data_dir + "/" + mowbite_hold::kSafetyLockFile);
    lock_unwritten_sub_ = create_subscription<std_msgs::msg::Bool>(
        mowbite_hold::kLockUnwrittenTopic, rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          lock_watch_->SetUnwritten(msg->data);
        });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("follower/cmd_vel", 10);
    dock_cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("follower/dock_cmd_vel", 10);
    // The speeds the planner plans with, latched: whoever starts later gets the last. Sent once the driver's limits
    // are known, so the planner never sees the follower's own ones above them.
    params_pub_ = create_publisher<std_msgs::msg::String>(
        "bridge/params", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    turn_pub_ = create_publisher<mowbite_msgs::msg::SpotTurn>("follower/spot_turn", 10);
    pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
        "localization/pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          map_pose_.Set(*msg, MonotonicSeconds(), now().seconds());
        });
    dock_pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
        "localization/dock_pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          dock_pose_.Set(*msg, MonotonicSeconds(), now().seconds());
        });
    hw_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
        "hw/status", 10, [this](const mowbite_msgs::msg::HardwareStatus::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          // Without telemetry the driver cannot stop the mower either.
          emergency_ = msg->emergency || !msg->telemetry_ok;
          hw_time_ = MonotonicSeconds();
        });
    caps_sub_ = create_subscription<mowbite_msgs::msg::HardwareCapabilities>(
        "hw/capabilities", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](const mowbite_msgs::msg::HardwareCapabilities::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          safety_date_ = msg->safety_measurement_date;
          // A limit of 0 (max_duty 0) lets nothing move: the guard stops every path, the planner gets no speeds.
          driver_moves_ = msg->max_linear_speed > 0 && msg->max_angular_speed > 0;
          // The tighter of the driver's limits and our own.
          if (msg->max_linear_speed > 0) driver_max_linear_ = msg->max_linear_speed;
          if (msg->max_angular_speed > 0) driver_max_angular_ = msg->max_angular_speed;
          wheel_distance_ = msg->wheel_distance > 0 && std::isfinite(msg->wheel_distance) ? msg->wheel_distance : 0.0;
          if (driver_moves_) {
            PublishParams();
          } else {
            RCLCPP_WARN(get_logger(), "The driver allows no speed (%.3f m/s, %.3f rad/s): no paths, no planner speeds",
                        msg->max_linear_speed, msg->max_angular_speed);
          }
        });
    wheel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "hw/wheel_odom", 10, [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          // The turn of the wheels between two reports; a gap counts as none.
          const double stamp = rclcpp::Time(msg->header.stamp).seconds();
          const double dt = stamp - wheel_stamp_;
          if (dt > 0 && dt <= kWheelGap) {
            wheel_angle_ += msg->twist.angular.z * dt;
            wheel_travel_ += std::abs(msg->twist.linear.x) * dt;
          }
          wheel_stamp_ = stamp;
          wheel_time_ = MonotonicSeconds();
        });
    gate_sub_ = create_subscription<mowbite_msgs::msg::DriveGate>(
        "logic/drive_gate", 10, [this](const mowbite_msgs::msg::DriveGate::ConstSharedPtr& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          gate_time_ = MonotonicSeconds();
          gate_go_ = msg->go;
          gate_slow_ = msg->slow;
          gate_back_ = msg->back;
          gate_on_ = msg->on;
        });
    // max_position_accuracy of the parameter files holds until the logic tells its own (params.set).
    limits_sub_ = create_subscription<mowbite_msgs::msg::GpsLimits>(
        "logic/gps_limits", rclcpp::QoS(1).reliable().transient_local(),
        [this](const mowbite_msgs::msg::GpsLimits::ConstSharedPtr& msg) {
          if (!(msg->max_position_accuracy > 0) || !std::isfinite(msg->max_position_accuracy)) {
            RCLCPP_ERROR(get_logger(), "Ignored accuracy limit %g m from the logic", msg->max_position_accuracy);
            return;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            guard_config_.max_position_accuracy = msg->max_position_accuracy;
          }
          RCLCPP_INFO(get_logger(), "Accuracy limit %.3f m", msg->max_position_accuracy);
        });

    server_ = rclcpp_action::create_server<FollowPath>(
        this, "follow_path",
        [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const FollowPath::Goal>& goal) {
          std::lock_guard<std::mutex> lock(mutex_);
          // One path at a time: the logic cancels the old one before it sends a new one, or has it replaced.
          if (active_ && !MayReplace(*goal)) {
            RCLCPP_WARN(get_logger(), "Rejecting a path while another one is followed");
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandle>&) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<GoalHandle>& handle) { OnAccepted(handle); });
    ways_out_srv_ = create_service<WaysOut>(
        "follower/ways_out",
        [this](const std::shared_ptr<WaysOut::Request> request, std::shared_ptr<WaysOut::Response> response) {
          OnWaysOut(*request, response.get());
        });

    RCLCPP_INFO(get_logger(), "Turns on the spot at %.2f to %.2f rad/s, hold gain %.1f, wheels at least %.2f m/s, "
                "fix at most %.1f s old, at most %.2f m from their place", c.min_turn_rate,
                c.spot_max_angular > 0 ? c.spot_max_angular : c.max_angular, c.turn_hold_gain, c.wheel_min_speed,
                turn_fix_timeout_, guard_config_.max_turn_slide);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { OnTimer(); });
    watch_ = mowbite_watch::Attach(*this);
  }

 private:
  // Publishes the effective speeds when they differ from the last ones sent.
  void PublishParams() {
    std_msgs::msg::String msg;
    msg.data = ParamsJson(get_fully_qualified_name(),
                          Effective(follower_config_, driver_max_linear_, driver_max_angular_));
    if (msg.data == last_params_) return;
    last_params_ = msg.data;
    params_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Planner speeds %s", msg.data.c_str());
  }

  // The ways to get free for a start the planner refused: worked out only, and only while no path is followed, as
  // the bands take the thread of the node for a while.
  void OnWaysOut(const WaysOut::Request& request, WaysOut::Response* response) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_) {
        response->message = "a path is being followed";
        return;
      }
    }
    std::vector<Ring> allowed;
    std::vector<Ring> obstacles;
    std::vector<Ring> lines;
    std::vector<Ring> hard;
    for (const auto& p : request.allowed_areas) allowed.push_back(ToRing(p));
    for (const auto& p : request.obstacles) obstacles.push_back(ToRing(p));
    for (const auto& p : request.line_obstacles) lines.push_back(ToRing(p));
    for (const auto& p : request.hard_obstacles) hard.push_back(ToRing(p));
    const Ring body = ToRing(request.body);
    const Pose2 at{request.pose.position.x, request.pose.position.y, Yaw(request.pose.orientation)};
    const auto finite = [](const Point2& p) { return std::isfinite(p.x) && std::isfinite(p.y); };
    Geofence fence(std::move(allowed), std::move(obstacles), geofence_margin_, std::move(lines), line_tolerance_);
    fence.SetHard(std::move(hard), request.hard_area_edges);
    response->message = fence.Problem();
    if (body.size() < 3) response->message = "a body needs at least 3 points";
    if (!std::all_of(body.begin(), body.end(), finite)) response->message = "a point of the body is no number";
    if (!std::isfinite(at.x) || !std::isfinite(at.y) || !std::isfinite(at.yaw)) {
      response->message = "the pose is no number";
    }
    // 0 or a length: a value that is no number must not count as 0.
    if (!(request.stuck_m >= 0 && request.stuck_m <= kStuckMax)) response->message = "stuck_m must be 0 to 0.5";
    if (!response->message.empty()) return;
    const BodyRoom room(std::move(fence), body, kStartDepth - kStartMargin);
    response->success = true;
    if (request.stuck_m > 0) {
      std::string told;
      for (const FreeWay& free : room.StuckWays(at, request.stuck_m)) {
        response->escape.push_back(static_cast<float>(free.way.metres));
        response->escape_curve.push_back(static_cast<float>(free.way.curve));
        char text[48];
        std::snprintf(text, sizeof(text), " %.2f m curve %.1f free %.2f m", free.way.metres, free.way.curve, free.free);
        told += text;
      }
      RCLCPP_INFO(get_logger(), "Stuck at (%.2f, %.2f): %zu way(s) to get free%s", at.x, at.y,
                  response->escape.size(), told.c_str());
      return;
    }
    response->outside = !room.InRoom(at);
    if (!response->outside) return;
    for (const EscapeWay& way : room.WaysIn(at, kEscapeMax)) {
      response->escape.push_back(static_cast<float>(way.metres));
      response->escape_curve.push_back(static_cast<float>(way.curve));
    }
    RCLCPP_INFO(get_logger(), "The body is out of its room at (%.2f, %.2f): %zu way(s) to get free", at.x, at.y,
                response->escape.size());
  }

  // A goal that comes while a path is followed may take its place (FollowPath replace). Called with the mutex held.
  bool MayReplace(const FollowPath::Goal& goal) const {
    const auto now = active_->get_goal();
    const auto plain = [](const FollowPath::Goal& g) {
      return g.frame == FollowPath::Goal::FRAME_MAP && !g.reverse && !g.straight;
    };
    return goal.replace && !next_ && !active_->is_canceling() && plain(goal) && plain(*now);
  }

  void OnAccepted(const std::shared_ptr<GoalHandle>& handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_) {
      next_ = handle;
      // Its feedback counts from here on.
      last_feedback_ = 0.0;
      return;
    }
    Begin(handle, 0.0);
  }

  // The goal that waits takes the place of the path followed now, at its speed. Called with the mutex held.
  void Replace() {
    const double speed = follower_->speed();
    auto result = std::make_shared<FollowPath::Result>();
    result->reason = FollowPath::Result::REASON_CANCELED;
    result->message = "replaced";
    result->index = static_cast<uint32_t>(follower_->index());
    RCLCPP_INFO(get_logger(), "Path replaced at pose %u, at %.2f m/s", result->index, speed);
    active_->abort(result);
    active_.reset();
    Begin(std::exchange(next_, nullptr), speed);
  }

  // The path of the goal from here on, the mower driving at speed m/s along it already. Called with the mutex held.
  void Begin(const std::shared_ptr<GoalHandle>& handle, double speed) {
    const auto goal = handle->get_goal();
    std::vector<Pose2> poses;
    for (const auto& p : goal->poses) poses.push_back({p.position.x, p.position.y, Yaw(p.orientation)});
    std::vector<Kind> kinds;
    std::string problem;
    for (uint8_t k : goal->kinds) {
      if (k > static_cast<uint8_t>(Kind::kTransit)) problem = "unknown kind " + std::to_string(k);
      kinds.push_back(static_cast<Kind>(k));
    }
    // 0 or a limit: a value that is no number must not switch the check off.
    if (!(goal->max_cross_track >= 0) || !std::isfinite(goal->max_cross_track)) {
      problem = "max_cross_track must be 0 or more";
    }
    if (goal->frame > FollowPath::Goal::FRAME_DOCK) problem = "unknown frame " + std::to_string(goal->frame);
    std::vector<Ring> allowed;
    std::vector<Ring> obstacles;
    for (const auto& p : goal->allowed_areas) allowed.push_back(ToRing(p));
    for (const auto& p : goal->obstacles) obstacles.push_back(ToRing(p));
    std::vector<Ring> lines;
    for (const auto& p : goal->line_obstacles) lines.push_back(ToRing(p));
    std::vector<Ring> hard;
    for (const auto& p : goal->hard_obstacles) hard.push_back(ToRing(p));
    const Ring body = ToRing(goal->body);
    if (!goal->body.points.empty() && body.size() < 3) problem = "a body needs at least 3 points";
    const auto finite = [](const Point2& p) { return std::isfinite(p.x) && std::isfinite(p.y); };
    if (!std::all_of(body.begin(), body.end(), finite)) problem = "a point of the body is no number";
    FollowerConfig config = follower_config_;
    SpeedLimits& v = config.speed;
    v.max_linear = std::min(v.max_linear, driver_max_linear_);
    if (goal->max_speed > 0) v.max_linear = std::min(v.max_linear, static_cast<double>(goal->max_speed));
    config.max_angular = std::min(config.max_angular, driver_max_angular_);
    // The path keeps its share of max_angular when the driver allows less.
    v.turn_rate *= config.max_angular / follower_config_.max_angular;
    // Faster turns on the spot only in the map: in the station frame the marker has to stay in view.
    const bool dock = goal->frame == FollowPath::Goal::FRAME_DOCK;
    config.spot_max_angular = dock || config.spot_max_angular <= 0
                                  ? config.max_angular
                                  : std::min(config.spot_max_angular, driver_max_angular_);
    // In the station frame turns stay as commanded: the pose there comes from the marker, not from the gyro alone.
    if (dock) config.turn_feedback = config.turn_hold_gain = 0;
    // A turn that slides drives back to its place only in the map: the guard checks no slide in the station frame.
    config.turn_slide_limit = dock ? 0.0 : guard_config_.max_turn_slide;
    config.wheel_distance = wheel_distance_;
    config.stall_time = goal->stall_time > 0 ? goal->stall_time : 0.0;
    config.straight = goal->straight;
    config.reverse = goal->reverse;
    config.end_tolerance = goal->end_tolerance > 0 ? goal->end_tolerance : 0.0;
    max_off_path_ = goal->max_cross_track;
    dock_frame_ = goal->frame == FollowPath::Goal::FRAME_DOCK;
    gate_ = goal->gate;
    ask_back_ = goal->ask_back;
    back_gate_ = {};
    told_back_ = told_wait_ = false;
    speed_slow_ = config.speed.speed_slow;
    follower_ = std::make_unique<PathFollower>(config);
    fence_ = Geofence(std::move(allowed), std::move(obstacles), geofence_margin_, std::move(lines), line_tolerance_);
    fence_.SetHard(std::move(hard), goal->hard_area_edges);
    if (problem.empty()) problem = fence_.Problem();
    // A start deeper in an obstacle of the map may get out of it only along a path that begins outside of them.
    line_escape_ = LineEscape(line_tolerance_, max_line_escape_, kLineNoise,
                              goal->start_index < poses.size() &&
                                  fence_.LineDepth(poses[goal->start_index].x, poses[goal->start_index].y) <=
                                      line_tolerance_);
    line_first_ = true;
    // In the map only: in the station frame the guides and the marker lead the turns.
    room_.reset();
    hard_watch_ = HardEdgeWatch(hard_edge_tolerance_);
    if (body.size() >= 3 && !dock) {
      auto room = std::make_shared<const BodyRoom>(fence_, body, turn_room_tolerance_);
      follower_->SetTurnRoom([room](const Pose2& at, double delta) { return room->Check(at, delta); });
      follower_->SetEscape([room](const Pose2& at, double delta) { return room->Escapes(at, delta, kEscapeMax); });
      // Beyond the hard edges only with some: the room a way may start in, as WaysOut has it.
      if (!fence_.hard().empty() ||
          std::any_of(goal->hard_area_edges.begin(), goal->hard_area_edges.end(), [](bool hard) { return hard; })) {
        room_ = std::make_shared<const BodyRoom>(fence_, body, kStartDepth - kStartMargin);
        hard_poses_ = poses;
        planned_.assign(poses.size(), std::nan(""));
      }
    }
    const std::vector<double> pose_speeds(goal->max_speeds.begin(), goal->max_speeds.end());
    if (problem.empty()) problem = follower_->Start(poses, kinds, goal->start_index, pose_speeds);
    follower_->TakeOver(speed);
    active_ = handle;
    gated_ = false;
    last_step_ = MonotonicSeconds();
    path_start_ = last_step_;
    last_feedback_ = 0;
    wheel_step_.reset();
    turns_ = {};
    returns_ = 0;
    if (!problem.empty()) {
      Finish(FollowPath::Result::REASON_INVALID, "invalid path: " + problem, goal->start_index);
      return;
    }
    RCLCPP_INFO(get_logger(), "Following %zu poses from %u%s%s%s%s, at most %.2f m/s", poses.size(),
                goal->start_index, dock_frame_ ? " in the station frame" : "", goal->reverse ? " backwards" : "",
                goal->straight ? " straight without steering" : "", gate_ ? " by the gate of the logic" : "",
                config.speed.max_linear);
  }

  void OnTimer() {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = MonotonicSeconds();
    const bool on_time = step_gap_.Judge(now);
    if (!active_) return;
    const double dt = now - last_step_;
    last_step_ = now;
    if (active_->is_canceling() || (next_ && next_->is_canceling())) {
      Finish(FollowPath::Result::REASON_CANCELED, "canceled", follower_->index());
      return;
    }
    // Right after this node stood still, hw/status, pose and gate may still wait in the queue: the next step judges
    // them, this one stands.
    if (!on_time) {
      RCLCPP_WARN(get_logger(), "The follower stood still for %.2f s", dt);
      Stand();
      return;
    }
    if (next_ && follower_->phase() == Phase::kFollowing) {
      Replace();
      if (!active_) return;
    }
    // The pose and accuracy limit of the frame of the path; guard and controller are the same in both.
    const PoseInput& pose = dock_frame_ ? dock_pose_ : map_pose_;
    GuardConfig guard_config = guard_config_;
    if (dock_frame_) {
      guard_config.max_position_accuracy =
          dock_max_position_accuracy_ + dock_accuracy_per_m_ * std::hypot(pose.pose.x, pose.pose.y);
    }
    GuardInput in;
    in.safety_measured = mowbite_hold::SafetyMeasured(safety_date_, lock_watch_->Poll());
    in.driver_moves = driver_moves_;
    in.hw_age = hw_time_ ? now - *hw_time_ : 1e9;
    in.emergency = emergency_;
    // Since it came, plus how late it came: a jump of the clock afterwards changes neither.
    in.pose_age = pose.time ? now - *pose.time + pose.late : 1e9;
    in.pose = pose.pose;
    in.position_accuracy = pose.accuracy;
    in.heading_valid = pose.heading_valid;
    // Off the path counts while on it; before, what the mower got farther beside it than where it began.
    in.cross_track = follower_->OnPath() ? follower_->CrossTrack(pose.pose) : follower_->CrossBeyondStart(pose.pose);
    // The limit of the goal counts from the first command and around the whole path.
    in.off_path = max_off_path_ > 0 ? follower_->OffPath(pose.pose) : 0.0;
    in.max_off_path = max_off_path_;
    // In the station frame a new sight of the marker moves the pose, not the mower.
    in.turn_slide = dock_frame_ ? 0.0 : follower_->TurnSlide(pose.pose);
    in.turn_slide_returns = follower_->ReturnsOnSlide();
    // From the first fresh pose of the path on: started in an obstacle of the map, out of it along the path.
    if (!line_first_ || in.pose_age <= guard_config.pose_timeout) {
      const double depth = fence_.LineDepth(pose.pose.x, pose.pose.y);
      const double allowance = line_escape_.Step(depth);
      if (line_first_ && allowance > line_tolerance_) {
        RCLCPP_INFO(get_logger(), "Starting %.2f m in an obstacle of the map: out of it along the path", depth);
      }
      line_first_ = false;
      fence_.SetLineAllowance(allowance);
    }
    const GuardResult guard = CheckGuard(guard_config, in, fence_);
    if (guard.reason != StopReason::kNone) {
      Finish(static_cast<uint8_t>(guard.reason), guard.message, follower_->index());
      return;
    }
    if (room_) {
      const double depth = room_->HardDepth(pose.pose);
      if (hard_watch_.Step(depth, PlannedDepth(follower_->index()), now)) {
        char text[160];
        std::snprintf(text, sizeof(text), "the body is %.2f m beyond a hard edge of the map at (%.2f, %.2f), at most "
                      "%.2f m", depth, pose.pose.x, pose.pose.y, hard_watch_.limit());
        Finish(FollowPath::Result::REASON_OUTSIDE, text, follower_->index(), pose.pose);
        return;
      }
      // RTK float may be off by more than the hard edges forgive: near one the path waits for RTK fixed.
      if (pose.rtk_float && room_->HardDepth(pose.pose, float_edge_distance_) > 0) {
        char text[160];
        std::snprintf(text, sizeof(text), "RTK float with the body closer than %.2f m to a hard edge of the map at "
                      "(%.2f, %.2f)", float_edge_distance_, pose.pose.x, pose.pose.y);
        Finish(FollowPath::Result::REASON_POSITION_ACCURACY, text, follower_->index());
        return;
      }
    }
    // Without a fresh go of the logic the mower stands and the path waits; what the wheels turned meanwhile is not its.
    const double gate_age = gate_time_ ? now - *gate_time_ : -1.0;
    if (GateLost(gate_ || back_gate_.asked(), gate_age, now - path_start_, kGateLost)) {
      Finish(static_cast<uint8_t>(StopReason::kTimeout), "no gate from the logic for a while: the path ends",
             follower_->index());
      return;
    }
    if (!GateOpen(gate_, gate_age, gate_go_, gate_timeout_)) {
      if (!gated_) RCLCPP_WARN(get_logger(), "Standing: %s", gate_time_ && now - *gate_time_ <= gate_timeout_
                                                                  ? "the logic holds the mower"
                                                                  : "no gate from the logic");
      gated_ = true;
      // The feedback goes on: the logic ends the path of a follower it does not hear (follower_timeout).
      Halt(pose.pose, now);
      return;
    }
    if (gated_) RCLCPP_INFO(get_logger(), "Going on: the gate of the logic is open");
    gated_ = false;
    if (!BackOpen(gate_age)) {
      Halt(pose.pose, now);
      return;
    }
    // What the wheels turned since the last step, no number while they do not report.
    const bool wheels = wheel_time_ && now - *wheel_time_ <= kWheelGap;
    const double wheel_turn = wheels && wheel_step_ ? wheel_angle_ - wheel_step_->angle : std::nan("");
    const double wheel_travel = wheels && wheel_step_ ? wheel_travel_ - wheel_step_->travel : std::nan("");
    wheel_step_ = wheels ? std::optional<WheelMark>({wheel_angle_, wheel_travel_}) : std::nullopt;
    // In the map no turn on the spot on a pose whose last fix is older than turn_fix_timeout; 0: no such rule.
    const bool fresh_fix = dock_frame_ || TurnFixFresh(pose.fix_age, in.pose_age, turn_fix_timeout_);
    const bool was_sloped = slope_.active();
    follower_->SetSpeedCap(slope_.Update(pose.roll, pose.pitch, now));
    if (slope_.active() != was_sloped) {
      RCLCPP_INFO(get_logger(), slope_.active() ? "Slope of %.1f deg: slower" : "Slope of %.1f deg: full speed again",
                  Degrees(slope_.tilt()));
    }
    const PathFollower::Command cmd = follower_->Step(pose.pose, dt, wheel_turn, fresh_fix, wheel_travel);
    ReportTurn();
    if (follower_->returns() != returns_) {
      returns_ = follower_->returns();
      RCLCPP_WARN(get_logger(), "Back to the place of the turn on the spot (%zu since the path began): %s", returns_,
                  follower_->return_reason().c_str());
    }
    if (follower_->phase() == Phase::kFailed) {
      const Failure kind = follower_->failure_kind();
      Finish(kind == Failure::kStart       ? FollowPath::Result::REASON_INVALID
             : kind == Failure::kTurnRoom  ? FollowPath::Result::REASON_OUTSIDE
             : kind == Failure::kTurnSlide ? FollowPath::Result::REASON_TURN_SLIDE
             : kind == Failure::kWheelsSlipping ? FollowPath::Result::REASON_WHEELS_SLIPPING
                                                : FollowPath::Result::REASON_TIMEOUT,
             follower_->failure(), follower_->index());
      return;
    }
    if (follower_->phase() == Phase::kDone) {
      Finish(FollowPath::Result::REASON_DONE, "done", follower_->index());
      return;
    }
    if (!BackOpen(gate_age)) {
      Halt(pose.pose, now);
      return;
    }
    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.linear;
    twist.angular.z = cmd.angular;
    if ((gate_ && gate_slow_) || pose.rtk_float) CapLinear(speed_slow_, &twist.linear.x, &twist.angular.z);
    // The driver's limits as they are now, also when they fell since the path began.
    CapLinear(driver_max_linear_, &twist.linear.x, &twist.angular.z);
    CapAngular(driver_max_angular_, &twist.linear.x, &twist.angular.z);
    if (!std::isfinite(twist.linear.x) || !std::isfinite(twist.angular.z)) {
      Finish(FollowPath::Result::REASON_INVALID, "a command that is no number", follower_->index());
      return;
    }
    CmdPublisher().publish(twist);
    TellFeedback(pose.pose, now);
  }

  // Every 0.5 s, and at once when back changes or the wait for a fix ends. Called with the mutex held.
  void TellFeedback(const Pose2& pose, double now) {
    const bool back = ask_back_ && follower_->GoesBack();
    const auto fix_wait = static_cast<float>(follower_->fix_gap());
    if (now - last_feedback_ < 0.5 && back == told_back_ && (fix_wait > 0 || !told_wait_)) return;
    last_feedback_ = now;
    told_back_ = back;
    told_wait_ = fix_wait > 0;
    auto feedback = std::make_shared<FollowPath::Feedback>();
    feedback->index = static_cast<uint32_t>(follower_->index());
    feedback->cross_track = static_cast<float>(follower_->CrossTrack(pose));
    feedback->back = back;
    feedback->fix_wait = fix_wait;
    active_->publish_feedback(feedback);
    if (!next_) return;
    auto waits = std::make_shared<FollowPath::Feedback>();
    waits->index = next_->get_goal()->start_index;
    // Of the path driven now: the logic listens to the one that waits alone.
    waits->back = back;
    waits->fix_wait = fix_wait;
    next_->publish_feedback(waits);
  }

  // The path may move as far as ask_back goes. Called with the mutex held.
  bool BackOpen(double gate_age) {
    return !ask_back_ || back_gate_.Open(follower_->GoesBack(), gate_age >= 0 && gate_age <= gate_timeout_, gate_back_,
                                         gate_on_);
  }

  // Called with the mutex held.
  void Halt(const Pose2& pose, double now) {
    Stand();
    TellFeedback(pose, now);
  }

  // No speed in this step; what the wheels turn meanwhile is not the path's. Called with the mutex held.
  void Stand() {
    follower_->Halted();
    wheel_step_.reset();
    CmdPublisher().publish(geometry_msgs::msg::Twist());
  }

  // m the body is beyond the hard edges on the poses of the path round index, as planned. Called with the mutex held.
  double PlannedDepth(size_t index) {
    double depth = 0;
    for (size_t i = index > 0 ? index - 1 : 0; i <= index + 1 && i < planned_.size(); i++) {
      if (std::isnan(planned_[i])) planned_[i] = room_->HardDepth(hard_poses_[i]);
      depth = std::max(depth, planned_[i]);
    }
    return depth;
  }

  // The topic of the frame of the active path. Called with the mutex held.
  rclcpp::Publisher<geometry_msgs::msg::Twist>& CmdPublisher() { return dock_frame_ ? *dock_cmd_pub_ : *cmd_pub_; }

  // Publishes a turn on the spot that ended since the last call. Called with the mutex held.
  void ReportTurn() {
    if (follower_->turns() == turns_.count) return;
    turns_.count = follower_->turns();
    const TurnRecord& turn = follower_->last_turn();
    mowbite_msgs::msg::SpotTurn msg;
    msg.stamp = now();
    msg.kind = TurnKind(turn.phase);
    msg.frame = dock_frame_ ? FollowPath::Goal::FRAME_DOCK : FollowPath::Goal::FRAME_MAP;
    msg.seconds = static_cast<float>(turn.seconds);
    msg.commanded = static_cast<float>(turn.commanded);
    msg.wheels = static_cast<float>(turn.wheels);
    msg.turned = static_cast<float>(turn.turned);
    msg.slide = static_cast<float>(turn.slide);
    msg.end_slide = static_cast<float>(turn.end_slide);
    msg.hold = static_cast<float>(turn.hold);
    turn_pub_->publish(msg);
    if (std::isfinite(turn.wheels)) {
      turns_.wheels += std::abs(turn.wheels);
      turns_.turned += std::abs(turn.turned);
    }
    turns_.slide = std::max(turns_.slide, turn.slide);
  }

  // Ends the active goal with one zero command, and one that waits to replace it with the same reason; after a path
  // done that one begins. Called with the mutex held.
  // beyond_hard: the pose of a stop beyond a hard edge, whose ways out are those back into the room of a way.
  void Finish(uint8_t reason, const std::string& message, size_t index,
              const std::optional<Pose2>& beyond_hard = std::nullopt) {
    CmdPublisher().publish(geometry_msgs::msg::Twist());
    follower_->Cancel();
    ReportTurn();
    if (turns_.count > 0) {
      RCLCPP_INFO(get_logger(), "%zu turns on the spot: the heading made %.2f of the turn of the wheels, base_link "
                  "slid at most %.2f m", turns_.count, turns_.wheels > 0 ? turns_.turned / turns_.wheels : std::nan(""),
                  turns_.slide);
    }
    auto result = std::make_shared<FollowPath::Result>();
    result->reason = reason;
    result->message = message;
    result->index = static_cast<uint32_t>(index);
    if (reason == FollowPath::Result::REASON_OUTSIDE) {
      for (const EscapeWay& way : beyond_hard ? room_->WaysIn(*beyond_hard, kEscapeMax) : follower_->escape()) {
        result->escape.push_back(static_cast<float>(way.metres));
        result->escape_curve.push_back(static_cast<float>(way.curve));
      }
    }
    if (reason == FollowPath::Result::REASON_DONE) {
      RCLCPP_INFO(get_logger(), "Path done at pose %zu", index);
      active_->succeed(result);
    } else if (reason == FollowPath::Result::REASON_CANCELED) {
      RCLCPP_INFO(get_logger(), "Path canceled at pose %zu", index);
      End(*active_, result);
    } else {
      RCLCPP_WARN(get_logger(), "Stopped at pose %zu: %s", index, message.c_str());
      active_->abort(result);
    }
    active_.reset();
    const std::shared_ptr<GoalHandle> next = std::exchange(next_, nullptr);
    if (!next) return;
    if (reason == FollowPath::Result::REASON_DONE) {
      Begin(next, 0.0);
      return;
    }
    auto same = std::make_shared<FollowPath::Result>(*result);
    same->index = next->get_goal()->start_index;
    End(*next, same);
  }

  // Canceled where that was asked for, else aborted.
  static void End(GoalHandle& handle, const std::shared_ptr<FollowPath::Result>& result) {
    if (handle.is_canceling()) {
      handle.canceled(result);
    } else {
      handle.abort(result);
    }
  }

  // The last pose of one frame.
  struct PoseInput {
    Pose2 pose;
    float accuracy = 999;
    bool heading_valid = false;
    float fix_age = 999;
    bool rtk_float = false;
    // rad, no number while unknown.
    double roll = std::nan("");
    double pitch = std::nan("");
    std::optional<double> time;
    // How much older than its arrival its stamp of the ROS clock was, s; 0 without a stamp.
    double late = 0;

    void Set(const mowbite_msgs::msg::RobotPose& msg, double now, double ros_now) {
      pose = Pose2{msg.x, msg.y, msg.heading};
      const double stamp = rclcpp::Time(msg.header.stamp).seconds();
      late = stamp > 0 ? std::max(0.0, ros_now - stamp) : 0.0;
      accuracy = msg.position_accuracy;
      heading_valid = msg.heading_valid;
      fix_age = msg.fix_age;
      rtk_float = msg.rtk_float;
      roll = msg.roll;
      pitch = msg.pitch;
      time = now;
    }
  };

  std::mutex mutex_;
  FollowerConfig follower_config_;
  GuardConfig guard_config_;
  // m localization/dock_pose has to be accurate to at least on a path in the station frame: at the docked place, and
  // worse by that per m away from it (the frame turns with the error in the direction of the marker).
  double dock_max_position_accuracy_ = 0.03;
  double dock_accuracy_per_m_ = 0.09;
  // s the last fix behind localization/pose may be old for a turn on the spot.
  double turn_fix_timeout_ = 0.5;
  double geofence_margin_ = 0.5;
  // The cap of a slope, over all paths.
  SlopeCap slope_{SlopeConfig{}};
  // m the body may get out of its room turning on the spot (FollowPath body).
  double turn_room_tolerance_ = 0.05;
  double line_tolerance_ = 0.1;
  double max_line_escape_ = 0.25;
  double hard_edge_tolerance_ = 0.1;
  double float_edge_distance_ = 0.5;
  // Per path with a body in the map and hard edges: the room of a way and the watch of the body against those edges.
  std::shared_ptr<const BodyRoom> room_;
  HardEdgeWatch hard_watch_;
  // The poses of that path and, once worked out, how far beyond the hard edges the body is on each.
  std::vector<Pose2> hard_poses_;
  std::vector<double> planned_;
  // Per path: getting out of an obstacle of the map after a start in it, and its first fresh pose is yet to come.
  LineEscape line_escape_;
  bool line_first_ = false;
  // max_cross_track of the active goal, 0 for none.
  double max_off_path_ = 0;
  // The active goal is in the station frame.
  bool dock_frame_ = false;
  std::unique_ptr<PathFollower> follower_;
  Geofence fence_;
  std::shared_ptr<GoalHandle> active_;
  // The goal that waits to take the place of the active one (FollowPath replace).
  std::shared_ptr<GoalHandle> next_;
  double last_step_ = 0;
  double last_feedback_ = 0;
  // The turns on the spot of the active path: how many were reported, the rad of wheels and heading over those with
  // odometry, and the farthest m from the place of a turn.
  struct Turns {
    size_t count = 0;
    double wheels = 0;
    double turned = 0;
    double slide = 0;
  };
  Turns turns_;
  // Drives back to the place of a turn on the spot logged for the active path.
  size_t returns_ = 0;

  PoseInput map_pose_;
  PoseInput dock_pose_;
  bool emergency_ = true;
  std::optional<double> hw_time_;
  // The safety measurement date of hw/capabilities, empty until they came; with the lock it makes the one rule.
  std::string safety_date_;
  std::unique_ptr<mowbite_hold::SafetyLockWatch> lock_watch_;
  bool driver_moves_ = false;
  double driver_max_linear_ = 1e9;
  double driver_max_angular_ = 1e9;
  // m between the drive wheels by the driver, 0 while unknown.
  double wheel_distance_ = 0;
  // hw/wheel_odom: the rad the wheels turned the base by so far and the m they drove it either way, the stamp of the
  // last report and when it came, and both at the last step of the path.
  double wheel_angle_ = 0;
  double wheel_travel_ = 0;
  double wheel_stamp_ = 0;
  std::optional<double> wheel_time_;
  struct WheelMark {
    double angle = 0;
    double travel = 0;
  };
  std::optional<WheelMark> wheel_step_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr dock_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr params_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SpotTurn>::SharedPtr turn_pub_;
  std::string last_params_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr dock_pose_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr hw_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_unwritten_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr caps_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr wheel_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::GpsLimits>::SharedPtr limits_sub_;
  // logic/drive_gate: when the last came (monotonic), what it said; the path follows it with gate_; gated_: it stands.
  rclcpp::Subscription<mowbite_msgs::msg::DriveGate>::SharedPtr gate_sub_;
  double gate_timeout_ = 0.5;
  std::optional<double> gate_time_;
  // When the path began (monotonic s).
  double path_start_ = 0;
  bool gate_go_ = false;
  bool gate_slow_ = false;
  bool gate_back_ = false;
  bool gate_on_ = false;
  bool gate_ = false;
  bool gated_ = false;
  // ask_back of the path, and what the last feedback said.
  bool ask_back_ = false;
  BackGate back_gate_;
  bool told_back_ = false;
  bool told_wait_ = false;
  // Below pose_timeout and gate_timeout, so no age grows over its limit in a gap that still counts as on time.
  mowbite_watch::TickGap step_gap_{0.3};
  double speed_slow_ = 0;
  rclcpp_action::Server<FollowPath>::SharedPtr server_;
  rclcpp::Service<WaysOut>::SharedPtr ways_out_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_follower

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_follower::FollowerNode)
