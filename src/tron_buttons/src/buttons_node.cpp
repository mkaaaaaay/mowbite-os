#include <unistd.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <fstream>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/button_event.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sstream>
#include <string>
#include <thread>

#include "mowbite_watch/attach.h"
#include "mowbite_watch/watch.h"
#include "tron_buttons/buttons.h"

namespace tron_buttons {

namespace {

using mowbite_msgs::msg::ButtonEvent;

constexpr auto kPeriod = std::chrono::milliseconds(20);

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

uint8_t Button(tron::Key key) {
  switch (key) {
    case tron::Key::kStart:
      return ButtonEvent::BUTTON_START;
    case tron::Key::kHome:
      return ButtonEvent::BUTTON_HOME;
    case tron::Key::kPower:
      return ButtonEvent::BUTTON_POWER;
  }
  return 0;
}

}  // namespace

// Start, home and on of the Tron on hw/button, from the GPIO levels the kernel shows (gpio_file, a copy of
// /sys/kernel/debug/gpio the rootfs binds for the OS). Its own thread reads every 20 ms, so a slow read stalls nothing
// else, and is in the watch of the process. The on button cuts the power when it is let go after 3 s: the file systems
// are synced when it goes down and again when it is held; a sync asked for while one runs follows it. Without a valid
// button_hold_s there are no presses, the sync at the on button stays.
class ButtonsNode : public rclcpp::Node {
 public:
  explicit ButtonsNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("tron_buttons", mowbite_component::StartupOnly(options)),
        hold_s_(declare_parameter("button_hold_s", 0.0)),
        keys_(hold_s_),
        sync_([] { ::sync(); }) {
    if (!tron::HoldTimeValid(hold_s_)) {
      RCLCPP_ERROR(get_logger(), "button_hold_s %.2f is not within %.1f to %.1f s: no presses without a hold time from "
                   "the platform file", hold_s_, tron::kKeyHoldMinS, tron::kKeyHoldMaxS);
    }
    gpio_file_ = declare_parameter("gpio_file", "/run/mowbite/gpio");
    gpio_[static_cast<std::size_t>(tron::Key::kStart)] = declare_parameter("start_gpio", 52);
    gpio_[static_cast<std::size_t>(tron::Key::kHome)] = declare_parameter("home_gpio", 141);
    gpio_[static_cast<std::size_t>(tron::Key::kPower)] = declare_parameter("power_gpio", 38);
    pub_ = create_publisher<ButtonEvent>("hw/button", rclcpp::QoS(10).reliable());
    watch_ = mowbite_watch::Attach(*this);
    thread_ = std::thread([this] { Loop(); });
  }

  ~ButtonsNode() override {
    running_ = false;
    if (thread_.joinable()) thread_.join();
  }

 private:
  void Loop() {
    mowbite_watch::Watch watch("tron_buttons_keys", mowbite_watch::kLimit);
    auto next = std::chrono::steady_clock::now();
    while (running_ && rclcpp::ok()) {
      next += kPeriod;
      std::this_thread::sleep_until(next);
      // After a stall the next sample is due now, not a row of them at once.
      next = std::max(next, std::chrono::steady_clock::now());
      watch.Sign();
      try {
        Tick();
      } catch (const std::exception& e) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "sample of the buttons failed: %s", e.what());
      }
    }
  }

  void Tick() {
    std::array<std::optional<bool>, tron::kKeyCount> low{};
    std::ifstream file(gpio_file_);
    if (file) {
      std::ostringstream text;
      text << file.rdbuf();
      for (std::size_t i = 0; i < tron::kKeyCount; ++i) {
        low[i] = tron::GpioLow(text.str(), gpio_[i]);
      }
    }
    const bool readable = low[0] && low[1] && low[2];
    if (readable != readable_) {
      readable_ = readable;
      if (readable) {
        RCLCPP_INFO(get_logger(), "buttons readable in %s", gpio_file_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "buttons not readable in %s: no presses until they are", gpio_file_.c_str());
      }
    }
    const bool power_readable = low[static_cast<std::size_t>(tron::Key::kPower)].has_value();
    if (power_readable != power_readable_) {
      power_readable_ = power_readable;
      if (!power_readable) {
        RCLCPP_ERROR(get_logger(), "the on button is not readable: held, it cuts the power without a sync before");
        Sync();
      }
    }

    const double now_s = MonotonicSeconds();
    for (const tron::KeyEvent& e : keys_.Sample(low, now_s)) {
      ButtonEvent msg;
      msg.stamp = now();
      msg.button = Button(e.key);
      msg.press = e.press == tron::KeyPress::kHeld ? ButtonEvent::PRESS_HELD : ButtonEvent::PRESS_SHORT;
      pub_->publish(msg);
      RCLCPP_INFO(get_logger(), "button %u press %u", msg.button, msg.press);
      if (e.key == tron::Key::kPower && e.press == tron::KeyPress::kHeld) {
        Sync();
      }
    }
    if (keys_.Began(tron::Key::kPower)) {
      Sync();
    }
    if (keys_.gaps() != gaps_) {
      gaps_ = keys_.gaps();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%llu samples of the buttons came over %.2f s after the "
                           "one before: a press under way then is dropped",
                           static_cast<unsigned long long>(gaps_), tron::kKeyMaxGapS);
    }
    for (std::size_t i = 0; i < tron::kKeyCount; ++i) {
      const auto down = keys_.DownFor(static_cast<tron::Key>(i), now_s);
      if (down && *down > tron::kKeyStuckS) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 60000, "button %u is down for %.0f s: no press of another "
                             "counts until it is up", Button(static_cast<tron::Key>(i)), *down);
      }
    }
  }

  // sync() can take seconds; it runs beside the samples, one at a time.
  void Sync() {
    sync_.Ask();
  }

  const double hold_s_;
  std::string gpio_file_;
  std::array<int, tron::kKeyCount> gpio_{};
  tron::Keys keys_;
  bool readable_ = true;
  bool power_readable_ = true;
  uint64_t gaps_ = 0;
  rclcpp::Publisher<ButtonEvent>::SharedPtr pub_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
  std::atomic<bool> running_{true};
  tron::Worker sync_;
  std::thread thread_;
};

}  // namespace tron_buttons

RCLCPP_COMPONENTS_REGISTER_NODE(tron_buttons::ButtonsNode)
