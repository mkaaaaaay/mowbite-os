#ifndef MOWBITE_TIME_QUIET_SOURCE_H
#define MOWBITE_TIME_QUIET_SOURCE_H

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>

#include <mowbite_msgs/msg/clock_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>

#include "mowbite_time/clock_guard.h"
#include "mowbite_time/quiet.h"

namespace mowbite_time {

// The facts of a quiet time at a node: the time zone of schedule/tz (UTC until it comes or when it cannot be read),
// whether time/clock is safe and fresh, the place of gps/datum. Hands them with the wall clock (unix s) to changed on
// every message and once a second, on the executor of the node.
class QuietSource {
 public:
  using Changed = std::function<void(const QuietFacts& facts, int64_t wall)>;

  QuietSource(rclcpp::Node& node, Changed changed) : node_(node), changed_(std::move(changed)) {
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tz_sub_ = node.create_subscription<std_msgs::msg::String>(
        "schedule/tz", latched, [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
          std::string reason;
          const auto tz = TimeZone::Parse(msg->data, &reason);
          if (!tz) {
            RCLCPP_ERROR(node_.get_logger(), "schedule/tz %s: %s; UTC applies", msg->data.c_str(), reason.c_str());
          }
          facts_.tz = tz.value_or(TimeZone::Utc());
          Hand();
        });
    clock_sub_ = node.create_subscription<mowbite_msgs::msg::ClockStatus>(
        "time/clock", latched, [this](const mowbite_msgs::msg::ClockStatus::ConstSharedPtr& msg) {
          clock_ok_ = msg->ok;
          clock_at_ = Monotonic();
          Hand();
        });
    datum_sub_ = node.create_subscription<sensor_msgs::msg::NavSatFix>(
        "gps/datum", latched, [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg) {
          facts_.latitude = msg->latitude;
          facts_.longitude = msg->longitude;
          Hand();
        });
    timer_ = node.create_wall_timer(std::chrono::seconds(1), [this] { Hand(); });
  }

 private:
  static double Monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
  }

  void Hand() {
    using namespace std::chrono;
    facts_.clock_ok = clock_ok_ && clock_at_ && Monotonic() - *clock_at_ <= kClockStatusStale;
    changed_(facts_, duration_cast<seconds>(system_clock::now().time_since_epoch()).count());
  }

  rclcpp::Node& node_;
  Changed changed_;
  QuietFacts facts_;
  bool clock_ok_ = false;
  std::optional<double> clock_at_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tz_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ClockStatus>::SharedPtr clock_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr datum_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mowbite_time

#endif  // MOWBITE_TIME_QUIET_SOURCE_H
