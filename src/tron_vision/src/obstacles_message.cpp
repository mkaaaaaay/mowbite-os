#include "tron_vision/obstacles_message.h"

#include <algorithm>

namespace tron_vision {

static_assert(kMaxUnplaced == mowbite_msgs::msg::Obstacles::UNPLACED_MAX);

namespace {

// Where a thing with or without a name stands, its size and its box.
template <typename Found>
mowbite_msgs::msg::Obstacle Placed(const Found& found) {
  mowbite_msgs::msg::Obstacle o;
  o.x = static_cast<float>(found.spot.x);
  o.y = static_cast<float>(found.spot.y);
  o.radius = static_cast<float>(found.radius);
  o.height = static_cast<float>(found.height);
  o.cov_xx = static_cast<float>(found.spot.cov_xx);
  o.cov_xy = static_cast<float>(found.spot.cov_xy);
  o.cov_yy = static_cast<float>(found.spot.cov_yy);
  o.cut_bottom = found.cut_bottom;
  o.box_x = static_cast<float>(found.box.x1);
  o.box_y = static_cast<float>(found.box.y1);
  o.box_w = static_cast<float>(found.box.x2 - found.box.x1);
  o.box_h = static_cast<float>(found.box.y2 - found.box.y1);
  return o;
}

}  // namespace

std::string ObstacleReasonName(SightReason reason) {
  using mowbite_msgs::msg::Obstacles;
  switch (reason) {
    case SightReason::kNone: return "";
    case SightReason::kNotSetUp: return Obstacles::REASON_NOT_SET_UP;
    case SightReason::kTooDark: return Obstacles::REASON_TOO_DARK;
    case SightReason::kTooBright: return Obstacles::REASON_TOO_BRIGHT;
    case SightReason::kCovered: return Obstacles::REASON_COVERED;
    case SightReason::kNoSignal: return Obstacles::REASON_NO_SIGNAL;
    case SightReason::kTooHot: return Obstacles::REASON_TOO_HOT;
    case SightReason::kSelfTest: return Obstacles::REASON_SELF_TEST;
    case SightReason::kLockedAfterCrash: return Obstacles::REASON_LOCKED_AFTER_CRASH;
    case SightReason::kStandby: return Obstacles::REASON_STANDBY;
  }
  return Obstacles::REASON_NO_SIGNAL;
}

mowbite_msgs::msg::Obstacles ObstaclesMessage(const ObstacleReport& report, const std::string& source,
                                               const builtin_interfaces::msg::Time& stamp) {
  using mowbite_msgs::msg::Obstacle;
  mowbite_msgs::msg::Obstacles msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "base_link";
  msg.source = source;
  msg.sight = report.reason == SightReason::kNone;
  msg.reason = ObstacleReasonName(report.reason);
  msg.detail = report.detail;
  msg.view_x = static_cast<float>(report.view.x);
  msg.view_y = static_cast<float>(report.view.y);
  msg.view_angle_left = static_cast<float>(report.view.angle_left);
  msg.view_angle_right = static_cast<float>(report.view.angle_right);
  msg.view_range_min = static_cast<float>(report.view.range_min);
  msg.view_range_max = static_cast<float>(report.view.range_max);
  if (!msg.sight) return msg;
  for (const FoundObstacle& found : report.obstacles) {
    Obstacle o = Placed(found);
    switch (found.kind) {
      case ObstacleKind::kPerson: o.kind = Obstacle::KIND_PERSON; break;
      case ObstacleKind::kAnimal: o.kind = Obstacle::KIND_ANIMAL; break;
      case ObstacleKind::kObject:
      case ObstacleKind::kIgnore: o.kind = Obstacle::KIND_OBJECT; break;
    }
    o.class_name = found.class_name;
    o.score = static_cast<float>(found.score);
    switch (found.from) {
      case PositionFrom::kGround: o.position_from = Obstacle::FROM_GROUND; break;
      case PositionFrom::kStereo: o.position_from = Obstacle::FROM_STEREO; break;
      case PositionFrom::kBoth: o.position_from = Obstacle::FROM_BOTH; break;
    }
    o.agrees = found.agrees;
    msg.obstacles.push_back(o);
  }
  msg.shape_range_max = static_cast<float>(std::min(report.shape_range, report.view.range_max));
  for (const ShapeFind& found : report.shapes) {
    Obstacle o = Placed(found);
    o.kind = Obstacle::KIND_UNKNOWN;
    o.score = 1.0F;
    o.position_from = Obstacle::FROM_STEREO;
    msg.obstacles.push_back(o);
  }
  for (const UnplacedSight& sight : report.unplaced) {
    mowbite_msgs::msg::ObstacleBearing bearing;
    bearing.kind = sight.kind == ObstacleKind::kAnimal ? Obstacle::KIND_ANIMAL : Obstacle::KIND_PERSON;
    bearing.angle_left = static_cast<float>(sight.angle_left);
    bearing.angle_right = static_cast<float>(sight.angle_right);
    msg.unplaced.push_back(bearing);
  }
  msg.person = report.person;
  return msg;
}

ClassKinds ReadClassKinds(rclcpp::Node& node, const std::string& prefix) {
  ClassKinds kinds;
  kinds.person = node.declare_parameter(prefix + "kind_person", std::vector<std::string>{});
  kinds.animal = node.declare_parameter(prefix + "kind_animal", std::vector<std::string>{});
  kinds.ignore = node.declare_parameter(prefix + "kind_ignore", std::vector<std::string>{});
  return kinds;
}

}  // namespace tron_vision
