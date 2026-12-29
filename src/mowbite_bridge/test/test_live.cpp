#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "mowbite_bridge/live.h"

namespace mowbite_bridge {
namespace {

using Json = nlohmann::json;

constexpr double kTick = 1.0 / kLiveRate;

// The bridge with an IMU and a pose that come all the time.
struct Bridge {
  // The messages of seconds on both topics.
  std::vector<LiveMessage> Run(double seconds) {
    std::vector<LiveMessage> sent;
    for (int i = 0; i < std::lround(seconds / kTick); i++) {
      now += kTick;
      if (imu) live.AddImu(1.0, tilt, 1000.0 + now, now);
      if (pose) live.AddPose(*pose, 1000.0 + now, now);
      for (auto& message : live.Tick(now)) sent.push_back(std::move(message));
    }
    return sent;
  }
  static int On(const std::vector<LiveMessage>& sent, const std::string& topic) {
    int count = 0;
    for (const auto& message : sent) count += message.topic == topic ? 1 : 0;
    return count;
  }
  Json One() {
    const auto sent = Run(kTick);
    EXPECT_EQ(sent.size(), 1U);
    return sent.empty() ? Json() : Json::parse(sent[0].payload);
  }

  LiveView live;
  double now = 5.0;
  bool imu = true;
  std::optional<LiveTilt> tilt = LiveTilt{0.1, 0.2};
  std::optional<LivePose> pose = LivePose{1.0, 2.0, 0.5, true, 0.02, 0.3};
};

TEST(Live, NothingGoesOutUnlessSomeoneAsks) {
  Bridge b;
  EXPECT_FALSE(b.live.Active(b.now));
  EXPECT_TRUE(b.Run(5).empty());
}

TEST(Live, SendsAtTheRateAskedForUntilItExpires) {
  Bridge b;
  EXPECT_EQ(b.live.Subscribe({{"rate", 20}}, false, b.now),
            Json({{"topic", "live/json"}, {"rate", 20.0}, {"expires_s", 10}}));
  EXPECT_TRUE(b.live.Active(b.now));
  EXPECT_EQ(b.Run(5).size(), 100U);
  EXPECT_NEAR(static_cast<double>(b.Run(10).size()), 100, 1);
  EXPECT_FALSE(b.live.Active(b.now));
  EXPECT_TRUE(b.Run(5).empty());
}

TEST(Live, WithoutAWishTenASecondAndFromAwayFiveAtMost) {
  Bridge b;
  EXPECT_EQ(b.live.Subscribe(Json(), false, b.now)["rate"], 10.0);
  EXPECT_EQ(b.live.Subscribe({{"rate", 20}}, true, b.now),
            Json({{"topic", "live/remote/json"}, {"rate", 5.0}, {"expires_s", 10}}));
  const auto sent = b.Run(4);
  EXPECT_EQ(Bridge::On(sent, "live/json"), 40);
  EXPECT_EQ(Bridge::On(sent, "live/remote/json"), 20);
}

// Whole ticks only: what is told is what comes, never more than asked for.
TEST(Live, TellsTheRateItSends) {
  for (int rate = 1; rate <= kLiveRate; rate++) {
    Bridge b;
    const double told = b.live.Subscribe({{"rate", rate}}, false, b.now)["rate"];
    EXPECT_LE(told, rate);
    EXPECT_GT(told, rate / 2.0);
    EXPECT_NEAR(static_cast<double>(b.Run(9).size()), told * 9, 1.1) << rate;
  }
}

TEST(Live, TheFastestOnATopicCountsAndItsEndSlowsItDown) {
  Bridge b;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  b.Run(5);
  b.live.Subscribe({{"rate", 5}}, false, b.now);
  EXPECT_NEAR(static_cast<double>(b.Run(4).size()), 80, 1);
  b.Run(1.5);
  EXPECT_NEAR(static_cast<double>(b.Run(4).size()), 20, 1);
}

TEST(Live, ARateThatIsNoneIsRefused) {
  Bridge b;
  for (const Json& rate : {Json(0), Json(21), Json(-1), Json(5.5), Json("10"), Json(true), Json(nullptr)}) {
    EXPECT_THROW(b.live.Subscribe({{"rate", rate}}, false, b.now), std::invalid_argument) << rate;
  }
  EXPECT_FALSE(b.live.Active(b.now));
  EXPECT_NO_THROW(b.live.Subscribe(Json::array(), false, b.now));
}

TEST(Live, NoseAndLeftSideUpArePositive) {
  Bridge b;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  // The right side lower and the front lower.
  const Json message = b.One();
  EXPECT_NEAR(message["left_up_deg"], 5.73, 1e-9);
  EXPECT_NEAR(message["nose_up_deg"], -11.46, 1e-9);
  EXPECT_NEAR(message["t"], 1000.0 + b.now, 1e-3);
  EXPECT_EQ(message["x"], 1.0);
  EXPECT_EQ(message["y"], 2.0);
  EXPECT_EQ(message["heading"], 0.5);
  EXPECT_EQ(message["speed"], 0.3);
  EXPECT_EQ(message["accel"], 1.0);
}

// What is not known is left out, never 0.
TEST(Live, LeavesOutWhatIsNotKnown) {
  Bridge b;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  b.pose->heading_valid = false;
  Json message = b.One();
  EXPECT_FALSE(message.contains("heading"));
  EXPECT_TRUE(message.contains("x"));
  b.pose->heading_valid = true;
  for (const double accuracy : {0.6, 999.0, std::nan("")}) {
    b.pose->accuracy = accuracy;
    message = b.One();
    EXPECT_FALSE(message.contains("x") || message.contains("y")) << accuracy;
    EXPECT_TRUE(message.contains("heading") && message.contains("speed"));
  }
  b.pose->speed = b.pose->heading = std::nan("");
  message = b.One();
  EXPECT_FALSE(message.contains("speed") || message.contains("heading"));
  b.tilt = LiveTilt{std::nan(""), 0.0};
  b.Run(kLiveFresh + kTick);
  message = b.One();
  EXPECT_FALSE(message.contains("nose_up_deg") || message.contains("left_up_deg"));
  EXPECT_TRUE(message.contains("accel"));
}

// In the house without a position: how it stands comes all the same.
TEST(Live, NeedsNoPosition) {
  Bridge b;
  b.pose.reset();
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  const Json message = b.One();
  EXPECT_TRUE(message.contains("nose_up_deg") && message.contains("accel") && message.contains("t"));
  EXPECT_FALSE(message.contains("x") || message.contains("speed"));
}

TEST(Live, OldValuesEndAndThenNothingComes) {
  Bridge b;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  b.Run(1);
  b.pose.reset();
  EXPECT_TRUE(b.One().contains("x"));
  b.Run(kLiveFresh);
  EXPECT_FALSE(b.One().contains("x"));
  b.imu = false;
  b.Run(kLiveFresh);
  EXPECT_TRUE(b.Run(2).empty());
}

TEST(Live, EachTopicHasTheHighestShockSinceItsLastMessage) {
  Bridge b;
  b.imu = false;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  b.live.Subscribe({{"rate", 5}}, true, b.now);
  b.live.AddImu(3.456, b.tilt, 1000, b.now);
  b.live.AddImu(1.0, b.tilt, 1000, b.now);
  EXPECT_EQ(b.One()["accel"], 3.46);
  b.live.AddImu(1.2, b.tilt, 1000, b.now);
  EXPECT_EQ(b.One()["accel"], 1.2);
  const auto sent = b.Run(2 * kTick);
  ASSERT_EQ(Bridge::On(sent, "live/remote/json"), 1);
  for (const auto& message : sent) {
    const Json json = Json::parse(message.payload);
    if (message.topic == "live/remote/json") EXPECT_EQ(json["accel"], 3.46);
    else EXPECT_FALSE(json.contains("accel"));
  }
}

// A shock from before someone looked is none of now.
TEST(Live, AShockFromBeforeItWasAskedForIsForgotten) {
  Bridge b;
  b.live.AddImu(5.0, b.tilt, 1000, b.now);
  b.Run(kTick);
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  EXPECT_EQ(b.One()["accel"], 1.0);
}

TEST(Live, EachWheelWhileItIsReported) {
  Bridge b;
  b.live.Subscribe({{"rate", 20}}, false, b.now);
  EXPECT_FALSE(b.One().contains("wheel_left"));
  b.live.AddWheels({0.25, -0.1}, b.now);
  const Json message = b.One();
  EXPECT_EQ(message["wheel_left"], 0.25);
  EXPECT_EQ(message["wheel_right"], -0.1);
  // No longer reported: left out, not kept.
  b.Run(kLiveFresh);
  EXPECT_FALSE(b.One().contains("wheel_left") || b.One().contains("wheel_right"));
  b.live.AddWheels({std::nan(""), 0.1}, b.now);
  EXPECT_FALSE(b.One().contains("wheel_right"));
}

// A turn to the left: the right wheel is the faster one.
TEST(Live, TheWheelsFollowFromSpeedAndTurnRate) {
  const LiveWheels turn = WheelsOf(0.2, 0.5, 0.4);
  EXPECT_NEAR(turn.left, 0.1, 1e-9);
  EXPECT_NEAR(turn.right, 0.3, 1e-9);
}

TEST(Live, TheMountingComesFromTheGeometry) {
  const auto text = [](const std::string& node, const Json& params) {
    return Json({{"node", node}, {"params", params}}).dump();
  };
  const auto mounting = MountingOf(text("/mowbite_geometry", {{"imu_roll", 0.01}, {"imu_pitch", -0.02}}));
  ASSERT_TRUE(mounting);
  EXPECT_EQ(mounting->roll, 0.01);
  EXPECT_EQ(mounting->pitch, -0.02);
  EXPECT_FALSE(MountingOf(text("/mowbite_logic", {{"imu_roll", 0.01}, {"imu_pitch", -0.02}})));
  EXPECT_FALSE(MountingOf(text("/mowbite_geometry", {{"imu_roll", 0.01}})));
  EXPECT_FALSE(MountingOf(text("/mowbite_geometry", {{"imu_roll", "a"}, {"imu_pitch", 0}})));
  EXPECT_FALSE(MountingOf(text("/mowbite_geometry", Json::array())));
  EXPECT_FALSE(MountingOf("no json"));
}

}  // namespace
}  // namespace mowbite_bridge
