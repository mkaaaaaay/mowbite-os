#ifndef TRON_VISION_OBSTACLES_MESSAGE_H
#define TRON_VISION_OBSTACLES_MESSAGE_H

#include <builtin_interfaces/msg/time.hpp>
#include <mowbite_msgs/msg/obstacles.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "tron_vision/obstacle_core.h"

// hw/obstacles of the camera processes that see obstacles.
namespace tron_vision {

std::string ObstacleReasonName(SightReason reason);
// One report of a core as the message of hw/obstacles; `stamp` is when its frame was taken, by the host clock.
mowbite_msgs::msg::Obstacles ObstaclesMessage(const ObstacleReport& report, const std::string& source,
                                               const builtin_interfaces::msg::Time& stamp);
// kind_person, kind_animal and kind_ignore of the node, each under `prefix`.
ClassKinds ReadClassKinds(rclcpp::Node& node, const std::string& prefix = "");

}  // namespace tron_vision

#endif  // TRON_VISION_OBSTACLES_MESSAGE_H
