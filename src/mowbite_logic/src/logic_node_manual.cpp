// Remote control and manual mowing at the node: teleop to mowbite_safety, the limits in the answer of blade_on.
#include <algorithm>
#include <string>

#include "logic_node.h"
#include "mowbite_hold/drive_limits.h"

namespace mowbite_logic {

void LogicNode::OnTeleop(const geometry_msgs::msg::Twist& msg) {
  std::optional<std::pair<double, double>> cmd;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd = core_.Call<&LogicCore::OnTeleop>(msg.linear.x, msg.angular.z, MonotonicSeconds());
  }
  if (!cmd) return;
  geometry_msgs::msg::Twist out;
  out.linear.x = cmd->first;
  out.angular.z = cmd->second;
  SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_TELEOP, out);
}

// manual_mowing.blade_on taken: the speeds the blade allows, as mowbite_safety holds them. Called with the mutex held.
void LogicNode::AddManualLimits(const std::string& name, CommandOutcome* outcome) const {
  if (name != "manual_mowing.blade_on" || !outcome->accepted) return;
  outcome->result["max_forward"] = max_linear_;
  outcome->result["max_reverse"] = std::min(max_linear_, mowbite_hold::kBlindMaxReverse);
}

}  // namespace mowbite_logic
