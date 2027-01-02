// What logic_node turns messages into for the LogicCore, and back.
#ifndef MOWBITE_LOGIC_LOGIC_MESSAGES_H
#define MOWBITE_LOGIC_LOGIC_MESSAGES_H

#include <cstdint>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <mowbite_msgs/msg/motor_state.hpp>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <string>
#include <vector>

#include "mowbite_logic/logic_core.h"
#include "mowbite_logic/mowing_plan.h"

namespace mowbite_logic {

MapDatum ToDatum(uint8_t state);
geometry_msgs::msg::Polygon ToPolygon(const Ring& ring);
geometry_msgs::msg::Pose PoseAt(double x, double y, double heading);
double Yaw(const geometry_msgs::msg::Quaternion& q);

// The areas of a drive for the follower (FollowPath, WaysOut): the drivable ones and which of them have a hard edge,
// the obstacles of the map split into lines of the mower's middle and hard ones.
struct FollowAreas {
  std::vector<geometry_msgs::msg::Polygon> allowed;
  std::vector<bool> hard_edges;
  std::vector<geometry_msgs::msg::Polygon> lines;
  std::vector<geometry_msgs::msg::Polygon> hard;

  template <class Message>
  void PutInto(Message* msg) const {
    msg->allowed_areas = allowed;
    msg->hard_area_edges = hard_edges;
    msg->line_obstacles = lines;
    msg->hard_obstacles = hard;
  }
};
// Of what TransitAreas gives.
FollowAreas ToFollowAreas(const std::vector<Ring>& drivable, const std::vector<Ring>& obstacles, const HardEdges& hard);
// How a drive of the follower ended, for the job: a bad position goes on by itself, the rest waits for continue.
LegEnd ToLegEnd(uint8_t reason);
// The name of a result of the follower, as in FollowPath.action.
std::string FollowerCode(uint8_t reason);
HardwareSnapshot::Motor ToMotor(const mowbite_msgs::msg::MotorState& m);
PoseSnapshot ToPose(const mowbite_msgs::msg::RobotPose& msg);
mowbite_msgs::msg::RobotState ToMessage(const RobotStateData& state, uint32_t latch_count);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_LOGIC_MESSAGES_H
