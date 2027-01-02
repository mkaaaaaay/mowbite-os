#include "mowbite_logic/logic_messages.h"

#include <cmath>

#include <geometry_msgs/msg/point32.hpp>
#include <mowbite_msgs/action/follow_path.hpp>
#include <mowbite_msgs/msg/map_status.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/sensor_spec.hpp>

namespace mowbite_logic {

namespace {

using mowbite_msgs::msg::SensorSpec;
static_assert(static_cast<uint8_t>(SensorMeaning::kUnknown) == SensorSpec::MEANING_UNKNOWN);
static_assert(static_cast<uint8_t>(SensorMeaning::kVoltage) == SensorSpec::MEANING_VOLTAGE);
static_assert(static_cast<uint8_t>(SensorMeaning::kCurrent) == SensorSpec::MEANING_CURRENT);
static_assert(static_cast<uint8_t>(SensorMeaning::kTemperature) == SensorSpec::MEANING_TEMPERATURE);
static_assert(static_cast<uint8_t>(SensorMeaning::kRevolutions) == SensorSpec::MEANING_REVOLUTIONS);
static_assert(static_cast<uint8_t>(SensorMeaning::kDistance) == SensorSpec::MEANING_DISTANCE);

}  // namespace

MapDatum ToDatum(uint8_t state) {
  using mowbite_msgs::msg::MapStatus;
  switch (state) {
    case MapStatus::DATUM_EMPTY: return MapDatum::kEmpty;
    case MapStatus::DATUM_MATCH: return MapDatum::kMatch;
    case MapStatus::DATUM_MISMATCH: return MapDatum::kMismatch;
    case MapStatus::DATUM_UNBOUND: return MapDatum::kUnbound;
    default: return MapDatum::kUnknown;
  }
}

geometry_msgs::msg::Polygon ToPolygon(const Ring& ring) {
  geometry_msgs::msg::Polygon polygon;
  for (const auto& p : ring) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(p.x);
    point.y = static_cast<float>(p.y);
    polygon.points.push_back(point);
  }
  return polygon;
}

FollowAreas ToFollowAreas(const std::vector<Ring>& drivable, const std::vector<Ring>& obstacles, const HardEdges& hard) {
  FollowAreas areas;
  for (size_t i = 0; i < drivable.size(); i++) {
    areas.allowed.push_back(ToPolygon(drivable[i]));
    areas.hard_edges.push_back(i < hard.drivable.size() && hard.drivable[i]);
  }
  for (size_t i = 0; i < obstacles.size(); i++) {
    (i < hard.obstacles.size() && hard.obstacles[i] ? areas.hard : areas.lines).push_back(ToPolygon(obstacles[i]));
  }
  return areas;
}

geometry_msgs::msg::Pose PoseAt(double x, double y, double heading) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(heading / 2);
  pose.orientation.w = std::cos(heading / 2);
  return pose;
}

double Yaw(const geometry_msgs::msg::Quaternion& q) {
  const double sine = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosine = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(sine, cosine);
}

LegEnd ToLegEnd(uint8_t reason) {
  using Result = mowbite_msgs::action::FollowPath::Result;
  switch (reason) {
    case Result::REASON_DONE: return LegEnd::kDone;
    case Result::REASON_CANCELED: return LegEnd::kCanceled;
    case Result::REASON_EMERGENCY: return LegEnd::kEmergency;
    case Result::REASON_POSE_LOST:
    case Result::REASON_POSITION_ACCURACY:
    case Result::REASON_HEADING: return LegEnd::kGps;
    default: return LegEnd::kFailed;
  }
}

std::string FollowerCode(uint8_t reason) {
  using Result = mowbite_msgs::action::FollowPath::Result;
  switch (reason) {
    case Result::REASON_DONE: return "DONE";
    case Result::REASON_CANCELED: return "CANCELED";
    case Result::REASON_INVALID: return "INVALID";
    case Result::REASON_NOT_ALLOWED: return "NOT_ALLOWED";
    case Result::REASON_EMERGENCY: return "EMERGENCY";
    case Result::REASON_POSE_LOST: return "POSE_LOST";
    case Result::REASON_POSITION_ACCURACY: return "POSITION_ACCURACY";
    case Result::REASON_HEADING: return "HEADING";
    case Result::REASON_CROSS_TRACK: return "CROSS_TRACK";
    case Result::REASON_OUTSIDE: return "OUTSIDE";
    case Result::REASON_TIMEOUT: return "TIMEOUT";
    case Result::REASON_TURN_SLIDE: return "TURN_SLIDE";
    case Result::REASON_WHEELS_SLIPPING: return "WHEELS_SLIPPING";
    default: return "INVALID";
  }
}

HardwareSnapshot::Motor ToMotor(const mowbite_msgs::msg::MotorState& m) {
  HardwareSnapshot::Motor motor;
  motor.ok = m.ok;
  motor.rpm = m.rpm;
  motor.current = m.current;
  motor.temperature = m.temperature;
  return motor;
}

PoseSnapshot ToPose(const mowbite_msgs::msg::RobotPose& msg) {
  PoseSnapshot pose;
  pose.x = msg.x;
  pose.y = msg.y;
  pose.heading = msg.heading;
  pose.position_accuracy = msg.position_accuracy;
  pose.orientation_accuracy = msg.heading_accuracy;
  pose.orientation_valid = msg.heading_valid;
  // A publisher that leaves it out (0) gets no allowance for the heading.
  pose.position_accuracy_at_heading =
      msg.position_accuracy_at_heading > 0 ? msg.position_accuracy_at_heading : msg.position_accuracy;
  pose.rtk_float = msg.rtk_float;
  return pose;
}

mowbite_msgs::msg::RobotState ToMessage(const RobotStateData& state, uint32_t latch_count) {
  mowbite_msgs::msg::RobotState msg;
  msg.current_state = state.state;
  msg.current_sub_state = state.sub_state;
  msg.starting = state.starting;
  msg.current_area = state.current_area;
  msg.current_path = state.current_path;
  msg.current_path_index = state.current_path_index;
  for (const LeftOutPiece& piece : state.left_out) {
    mowbite_msgs::msg::LeftOutPiece left;
    left.path = piece.path;
    left.first = piece.first;
    left.last = piece.last;
    left.retry = piece.retry;
    msg.left_out.push_back(left);
  }
  msg.retry_index = state.retry_index;
  msg.task_index = state.task_index;
  msg.task_count = state.task_count;
  msg.job_id = state.job_id;
  msg.pause_reason = state.pause_reason;
  msg.pause_kind = state.pause_kind;
  msg.battery_percentage = state.battery_percentage;
  msg.emergency = state.emergency;
  msg.emergency_home_only = state.emergency_home_only;
  msg.rear_watch = state.rear_watch;
  msg.standby = state.standby;
  msg.waking_for = state.waking_for;
  msg.emergency_reason = static_cast<uint32_t>(state.emergency_reason);
  msg.latch_count = latch_count;
  msg.is_charging = state.is_charging;
  msg.rain_detected = state.rain_detected;
  msg.blade_running = state.blade_running;
  msg.hardware = state.hardware;
  msg.gps_percentage = state.gps_percentage;
  msg.pose_x = state.pose_x;
  msg.pose_y = state.pose_y;
  msg.pose_heading = state.pose_heading;
  msg.pos_accuracy = state.pos_accuracy;
  msg.heading_accuracy = state.heading_accuracy;
  msg.heading_valid = state.heading_valid;
  if (state.announced) {
    msg.announced_by = state.announced->by;
    msg.announced_command = state.announced->command;
    msg.announced_left = state.announced->seconds_left;
  }
  if (state.waiting) {
    msg.waiting_for = state.waiting->what;
    msg.waiting_since = state.waiting->since;
    msg.waiting_from = state.waiting->from.value_or(0);
    msg.waiting_until = state.waiting->until;
    msg.waiting_run = state.waiting->run_id;
  }
  return msg;
}

}  // namespace mowbite_logic
