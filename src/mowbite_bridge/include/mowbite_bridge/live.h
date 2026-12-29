#ifndef MOWBITE_BRIDGE_LIVE_H
#define MOWBITE_BRIDGE_LIVE_H

#include <array>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace mowbite_bridge {

// How the mower stands and moves, many times a second for a picture of it in the app: for showing only, and only while
// a client asks for it (live.subscribe). One topic at home and one for away, each at the highest rate asked for there.
constexpr char kLiveTopic[] = "live/json";
constexpr char kLiveRemoteTopic[] = "live/remote/json";
// Messages a second: at most at home and from away, and without a wish.
constexpr int kLiveRate = 20;
constexpr int kLiveRateAway = 5;
constexpr int kLiveRateUsual = 10;
// s a subscription lasts.
constexpr int kLiveExpiry = 10;
// s after which a value is not shown any more.
constexpr double kLiveFresh = 0.5;
// m the position may be off to be shown.
constexpr double kLiveAccuracy = 0.5;

// rad, as in RobotPose: positive roll lowers the right side, positive pitch the front.
struct LiveTilt {
  double roll = 0;
  double pitch = 0;
};

struct LivePose {
  double x = 0;
  double y = 0;
  double heading = 0;
  bool heading_valid = false;
  double accuracy = 0;
  double speed = 0;
};

// m/s, positive forwards: how fast each drive wheel turns.
struct LiveWheels {
  double left = 0;
  double right = 0;
};

struct LiveMessage {
  std::string topic;
  std::string payload;
};

class LiveView {
 public:
  // The answer of live.subscribe; std::invalid_argument for a rate that is none. now: monotonic s.
  nlohmann::json Subscribe(const nlohmann::json& params, bool away, double now);
  bool Active(double now) const;

  // stamp: unix s of the sample. accel: g.
  void AddImu(const std::optional<double>& accel, const std::optional<LiveTilt>& tilt, double stamp, double now);
  void AddPose(const LivePose& pose, double stamp, double now);
  void AddWheels(const LiveWheels& wheels, double now);

  // To be called kLiveRate times a second while active: what is due.
  std::vector<LiveMessage> Tick(double now);

 private:
  struct Way {
    // Until when a message is asked for every so many ticks; the first is unused.
    std::array<double, kLiveRate + 1> until{};
    int ticks = 0;
    // The highest since the last message.
    std::optional<double> accel;
  };
  template <typename T>
  struct Sample {
    T value;
    double stamp;
    double at;
  };

  // Ticks from one message to the next, 0 while nobody asks.
  static int Step(const Way& way, double now);
  // The message for accel and what else is fresh, empty without anything.
  std::string Text(const std::optional<double>& accel, double now) const;

  std::array<Way, 2> ways_;
  std::optional<Sample<LiveTilt>> tilt_;
  std::optional<Sample<LivePose>> pose_;
  std::optional<Sample<LiveWheels>> wheels_;
  // unix s of the last sample of the IMU.
  double imu_stamp_ = 0;
};

// What the IMU reads on level ground (imu_roll, imu_pitch of robot.geometry); none unless text of bridge/params is
// that of the geometry and has both.
std::optional<LiveTilt> MountingOf(const std::string& text);

// From speed (m/s) and turn rate (rad/s) of hw/wheel_odom and the distance (m) the driver computes them with.
LiveWheels WheelsOf(double linear, double angular, double distance);

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_LIVE_H
