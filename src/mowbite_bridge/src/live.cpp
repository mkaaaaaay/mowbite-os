#include "mowbite_bridge/live.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mowbite_bridge {

namespace {

using Json = nlohmann::json;

double Rounded(double value, double steps) {
  return std::round(value * steps) / steps;
}

double Degrees(double angle) {
  return Rounded(angle * 180.0 / M_PI, 100);
}

}  // namespace

Json LiveView::Subscribe(const Json& params, bool away, double now) {
  int64_t rate = kLiveRateUsual;
  if (params.is_object() && params.contains("rate")) {
    const Json& wish = params["rate"];
    if (!wish.is_number_integer() || wish.get<int64_t>() < 1 || wish.get<int64_t>() > kLiveRate) {
      throw std::invalid_argument("rate: a whole number from 1 to " + std::to_string(kLiveRate));
    }
    rate = wish.get<int64_t>();
  }
  rate = std::min<int64_t>(rate, away ? kLiveRateAway : kLiveRate);
  // Only whole ticks: never more than asked for.
  const int step = (kLiveRate + static_cast<int>(rate) - 1) / static_cast<int>(rate);
  ways_[away].until[step] = now + kLiveExpiry;
  return {{"topic", away ? kLiveRemoteTopic : kLiveTopic},
          {"rate", Rounded(static_cast<double>(kLiveRate) / step, 100)},
          {"expires_s", kLiveExpiry}};
}

int LiveView::Step(const Way& way, double now) {
  for (int step = 1; step <= kLiveRate; step++) {
    if (way.until[step] > now) return step;
  }
  return 0;
}

bool LiveView::Active(double now) const {
  return std::any_of(ways_.begin(), ways_.end(), [now](const Way& way) { return Step(way, now) != 0; });
}

void LiveView::AddImu(const std::optional<double>& accel, const std::optional<LiveTilt>& tilt, double stamp,
                      double now) {
  imu_stamp_ = stamp;
  if (tilt && std::isfinite(tilt->roll) && std::isfinite(tilt->pitch)) tilt_ = {*tilt, stamp, now};
  if (!accel || !std::isfinite(*accel)) return;
  for (Way& way : ways_) way.accel = std::max(way.accel.value_or(*accel), *accel);
}

void LiveView::AddPose(const LivePose& pose, double stamp, double now) {
  pose_ = {pose, stamp, now};
}

void LiveView::AddWheels(const LiveWheels& wheels, double now) {
  if (std::isfinite(wheels.left) && std::isfinite(wheels.right)) wheels_ = {wheels, 0, now};
}

std::vector<LiveMessage> LiveView::Tick(double now) {
  std::vector<LiveMessage> due;
  for (const bool away : {false, true}) {
    Way& way = ways_[away];
    const int step = Step(way, now);
    if (step == 0) {
      // Nothing from before the next subscription.
      way.accel.reset();
      way.ticks = 0;
      continue;
    }
    if (++way.ticks < step) continue;
    way.ticks = 0;
    std::string text = Text(way.accel, now);
    way.accel.reset();
    if (!text.empty()) due.push_back({away ? kLiveRemoteTopic : kLiveTopic, std::move(text)});
  }
  return due;
}

std::string LiveView::Text(const std::optional<double>& accel, double now) const {
  Json message = Json::object();
  double stamp = 0;
  if (accel) {
    message["accel"] = Rounded(*accel, 100);
    stamp = imu_stamp_;
  }
  if (tilt_ && now - tilt_->at <= kLiveFresh) {
    message["nose_up_deg"] = Degrees(-tilt_->value.pitch);
    message["left_up_deg"] = Degrees(tilt_->value.roll);
    stamp = std::max(stamp, tilt_->stamp);
  }
  if (pose_ && now - pose_->at <= kLiveFresh) {
    const LivePose& pose = pose_->value;
    if (std::isfinite(pose.x) && std::isfinite(pose.y) && pose.accuracy <= kLiveAccuracy) {
      message["x"] = Rounded(pose.x, 1000);
      message["y"] = Rounded(pose.y, 1000);
    }
    if (pose.heading_valid && std::isfinite(pose.heading)) message["heading"] = Rounded(pose.heading, 10000);
    if (std::isfinite(pose.speed)) message["speed"] = Rounded(pose.speed, 1000);
    stamp = std::max(stamp, pose_->stamp);
  }
  if (message.empty()) return "";
  if (wheels_ && now - wheels_->at <= kLiveFresh) {
    message["wheel_left"] = Rounded(wheels_->value.left, 1000);
    message["wheel_right"] = Rounded(wheels_->value.right, 1000);
  }
  message["t"] = Rounded(stamp, 1000);
  return message.dump();
}

std::optional<LiveTilt> MountingOf(const std::string& text) {
  const Json json = Json::parse(text, nullptr, false);
  if (!json.is_object() || !json.contains("node") || json["node"] != "/mowbite_geometry" || !json.contains("params")) {
    return std::nullopt;
  }
  const Json& params = json["params"];
  const auto number = [&params](const char* key) { return params.contains(key) && params[key].is_number(); };
  if (!number("imu_roll") || !number("imu_pitch")) return std::nullopt;
  return LiveTilt{params["imu_roll"].get<double>(), params["imu_pitch"].get<double>()};
}

LiveWheels WheelsOf(double linear, double angular, double distance) {
  return {linear - angular * distance / 2, linear + angular * distance / 2};
}

}  // namespace mowbite_bridge
