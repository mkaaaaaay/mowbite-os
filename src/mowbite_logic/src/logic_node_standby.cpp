// The standby at the node: hw/standby_request for the platform; hw/standby, the viewers of the cameras and the sign of
// life of an open app into the core.
#include <memory>

#include "logic_node.h"

namespace mowbite_logic {

namespace {

// The platform is awake without a request for 3 s.
constexpr double kStandbyPeriod = 1.0;
// A platform that rests says so once a second; silent for longer (s) its process is gone.
constexpr double kRestStale = 5.0;

}  // namespace

void LogicNode::SetUpStandby() {
  const auto volatile_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  standby_pub_ = create_publisher<std_msgs::msg::Bool>("hw/standby_request", volatile_qos);
  standby_sub_ = create_subscription<std_msgs::msg::Bool>(
      "hw/standby", LatchedQos(1), [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        OnStandbyStateLocked(msg->data);
      });
  watched_sub_ = create_subscription<std_msgs::msg::Bool>(
      "camera/watched", LatchedQos(1), [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        core_.Call<&LogicCore::OnWatched>(msg->data);
      });
  app_seen_sub_ = create_subscription<std_msgs::msg::Empty>(
      "bridge/app_seen", 1, [this](const std_msgs::msg::Empty::ConstSharedPtr&) {
        std::lock_guard<std::mutex> lock(mutex_);
        const double now = MonotonicSeconds();
        if (app_seen_ && now - *app_seen_ < kStandbyPeriod) return;
        app_seen_ = now;
        core_.Call<&LogicCore::OnSomeone>();
      });
}

void LogicNode::OnStandbyStateLocked(bool resting) {
  rest_told_ = MonotonicSeconds();
  if (resting == platform_rests_) return;
  platform_rests_ = resting;
  core_.Call<&LogicCore::OnStandbyState>(resting);
}

// Once a second, and at once on a change. Called with the mutex held.
void LogicNode::RequestStandbyLocked() {
  const double now = MonotonicSeconds();
  // The process that rested is gone: its cameras do not see, but that holds no drive.
  if (platform_rests_ && now - rest_told_ > kRestStale) OnStandbyStateLocked(false);
  const bool asked = core_.View().StandbyAsked();
  if (standby_told_ && standby_told_->first == asked && now - standby_told_->second < kStandbyPeriod) return;
  standby_told_.emplace(asked, now);
  std_msgs::msg::Bool msg;
  msg.data = asked;
  standby_pub_->publish(msg);
}

}  // namespace mowbite_logic
