#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "tron_gnss/port_queue.h"

namespace {

// The port to the RTK board: 4096 bytes of room that empty at 115200 baud.
class Port {
 public:
  void Pass(double seconds) {
    room_ = std::min<double>(4096, room_ + 11520 * seconds);
  }
  tron::PortQueue::Put put() {
    return [this](const uint8_t* data, size_t size) -> ssize_t {
      if (broken_) return -1;
      const size_t n = blocked_ ? 0 : std::min(size, static_cast<size_t>(room_));
      room_ -= static_cast<double>(n);
      out_.append(reinterpret_cast<const char*>(data), n);
      return static_cast<ssize_t>(n);
    };
  }
  const std::string& out() const {
    return out_;
  }
  void Block(bool blocked) {
    blocked_ = blocked;
  }
  void Break() {
    broken_ = true;
  }

 private:
  double room_ = 4096;
  bool blocked_ = false;
  bool broken_ = false;
  std::string out_;
};

std::vector<uint8_t> Burst(size_t size) {
  std::vector<uint8_t> data(size);
  for (size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(i * 31 + i / 256);
  return data;
}

std::string Text(const std::vector<uint8_t>& data) {
  return {data.begin(), data.end()};
}

TEST(PortQueue, ABurstLargerThanThePortGoesOutWholeAndInOrder) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  const auto burst = Burst(20000);
  ASSERT_TRUE(queue.AddRtcm(burst));
  int rounds = 0;
  for (double now = 0; port.out().size() < burst.size(); now += 0.05, ++rounds) {
    ASSERT_LT(rounds, 40);
    ASSERT_TRUE(queue.Flush(now, port.put())) << "at " << now;
    // The age of the corrections starts anew only once all of it is out.
    EXPECT_EQ(queue.TakeRtcmSent(), port.out().size() == burst.size());
    port.Pass(0.05);
  }
  EXPECT_EQ(port.out(), Text(burst));
  EXPECT_FALSE(queue.TakeRtcmSent());
}

TEST(PortQueue, CommandsGoAheadOfWaitingRtcmAndStayWhole) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  const auto burst = Burst(8192);
  ASSERT_TRUE(queue.AddRtcm(burst));
  ASSERT_TRUE(queue.Flush(0, port.put()));
  ASSERT_EQ(port.out().size(), 4096u);
  const std::string command = "$GNRTK,ON*69\r\n";
  queue.AddCommands(command);
  // Room for a part of the command only: its rest comes next, before any RTCM.
  port.Pass(5.0 / 11520);
  ASSERT_TRUE(queue.Flush(0.01, port.put()));
  EXPECT_LT(port.out().size(), 4096 + command.size());
  port.Pass(1.0);
  ASSERT_TRUE(queue.Flush(0.05, port.put()));
  port.Pass(1.0);
  ASSERT_TRUE(queue.Flush(0.10, port.put()));
  const std::string all = Text(burst);
  EXPECT_EQ(port.out(), all.substr(0, 4096) + command + all.substr(4096));
}

TEST(PortQueue, CommandsAloneAreNoCorrections) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  queue.AddCommands("$GNVER\r\n");
  ASSERT_TRUE(queue.Flush(0, port.put()));
  EXPECT_EQ(port.out(), "$GNVER\r\n");
  EXPECT_FALSE(queue.TakeRtcmSent());
}

TEST(PortQueue, APortThatTakesNothingIsAnErrorAfterTheStall) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  port.Block(true);
  // Nothing waits: no stall, however long.
  ASSERT_TRUE(queue.Flush(0, port.put()));
  ASSERT_TRUE(queue.Flush(100, port.put()));
  ASSERT_TRUE(queue.AddRtcm(Burst(10)));
  EXPECT_TRUE(queue.Flush(100.1, port.put()));
  EXPECT_TRUE(queue.Flush(101.0, port.put()));
  EXPECT_FALSE(queue.Flush(101.2, port.put()));
}

TEST(PortQueue, AnyProgressEndsAStall) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  ASSERT_TRUE(queue.AddRtcm(Burst(5000)));
  ASSERT_TRUE(queue.Flush(0, port.put()));
  port.Pass(0.01);
  ASSERT_TRUE(queue.Flush(0.9, port.put()));
  EXPECT_TRUE(queue.Flush(1.5, port.put()));
  EXPECT_FALSE(queue.Flush(2.0, port.put()));
}

TEST(PortQueue, AnErrorOfThePortIsOne) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  port.Break();
  queue.AddCommands("$GNVER\r\n");
  EXPECT_FALSE(queue.Flush(0, port.put()));
}

TEST(PortQueue, BeyondTheLimitTheNewestIsLeftOut) {
  Port port;
  tron::PortQueue queue(100, 1.0);
  const auto first = Burst(80);
  ASSERT_TRUE(queue.AddRtcm(first));
  EXPECT_FALSE(queue.AddRtcm(Burst(21)));
  ASSERT_TRUE(queue.Flush(0, port.put()));
  EXPECT_EQ(port.out(), Text(first));
}

TEST(PortQueue, ClearForgetsAllOfIt) {
  Port port;
  tron::PortQueue queue(32768, 1.0);
  port.Block(true);
  ASSERT_TRUE(queue.AddRtcm(Burst(10)));
  queue.AddCommands("$GNVER\r\n");
  ASSERT_TRUE(queue.Flush(0, port.put()));
  queue.Clear();
  port.Block(false);
  ASSERT_TRUE(queue.Flush(5, port.put()));
  EXPECT_EQ(port.out(), "");
  EXPECT_FALSE(queue.TakeRtcmSent());
}

}  // namespace
