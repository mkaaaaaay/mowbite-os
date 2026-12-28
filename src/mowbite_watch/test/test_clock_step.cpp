// The DDS library after a step of the system clock (docker/fastdds): each subscription gets every message once, those
// of a writer in their order and the newest at last. The library of ROS fails this for a step back.
#include <gtest/gtest.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <ostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {
std::atomic<int64_t> g_step_ns{0};
}  // namespace

// The wall clock of this process alone; the libraries it loads take this one too.
extern "C" int clock_gettime(clockid_t id, timespec* t) {
  const int result = static_cast<int>(syscall(SYS_clock_gettime, id, t));
  if (result == 0 && id == CLOCK_REALTIME) {
    const int64_t n = t->tv_sec * int64_t{1000000000} + t->tv_nsec + g_step_ns.load();
    t->tv_sec = n / 1000000000;
    t->tv_nsec = n % 1000000000;
  }
  return result;
}

namespace {

using rcl_interfaces::msg::Log;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

constexpr int kRounds = 5;
constexpr milliseconds kPatience{5000};

struct Case {
  int depth;
  bool latched;
  int writers;
  int step_ms;
  // Messages the reader has not taken yet when the clock steps, and sent after it before it takes the first.
  int before, after;
  // The subscription comes only after all of them.
  bool late = false;
};

std::ostream& operator<<(std::ostream& out, const Case& c) {
  return out << "depth " << c.depth << (c.latched ? " latched, " : ", ") << c.writers << " writers, step " << c.step_ms
             << " ms, unread " << c.before << "+" << c.after << (c.late ? ", late" : "");
}

class ClockStep : public ::testing::TestWithParam<Case> {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void TearDown() override { g_step_ns = 0; }
};

TEST_P(ClockStep, EachMessageOnceAndTheNewestLast) {
  const Case c = GetParam();
  for (int round = 0; round < kRounds; ++round) {
    SCOPED_TRACE("round " + std::to_string(round));
    g_step_ns = 0;
    const auto options = rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false);
    const auto sender = std::make_shared<rclcpp::Node>("sender", options);
    const auto reader = std::make_shared<rclcpp::Node>("reader", options);
    static int topics = 0;
    const std::string topic = "clock_step_" + std::to_string(topics++);
    rclcpp::QoS qos(c.depth);
    qos.reliable();
    if (c.latched) qos.transient_local();
    std::vector<rclcpp::Publisher<Log>::SharedPtr> writers;
    for (int w = 0; w < c.writers; ++w) writers.push_back(sender->create_publisher<Log>(topic, qos));
    std::vector<uint32_t> sent(writers.size(), 0), last(writers.size(), 0);
    std::map<std::pair<size_t, uint32_t>, int> taken;
    bool in_order = true;
    rclcpp::Subscription<Log>::SharedPtr subscription;
    const auto subscribe = [&] {
      subscription = reader->create_subscription<Log>(topic, qos, [&](const Log& m) {
        const size_t w = m.level;
        ++taken[{w, m.line}];
        in_order = in_order && m.line >= last[w];
        last[w] = m.line;
      });
    };
    const auto matched = [&] {
      return subscription->get_publisher_count() == writers.size() &&
             std::all_of(writers.begin(), writers.end(),
                         [](const auto& w) { return w->get_subscription_count() == 1; });
    };
    const auto send_from = [&](size_t w) {
      Log m;
      m.level = static_cast<uint8_t>(w);
      m.line = ++sent[w];
      writers[w]->publish(m);
    };
    const auto send = [&](int count) {
      for (int k = 0; k < count; ++k) send_from(k % writers.size());
    };
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(reader);
    const auto spin_until = [&](const std::function<bool()>& done, milliseconds patience) {
      const auto end = steady_clock::now() + patience;
      while (!done() && steady_clock::now() < end) executor.spin_some(milliseconds(1));
      return done();
    };

    if (!c.late) {
      subscribe();
      for (const auto end = steady_clock::now() + kPatience; !matched() && steady_clock::now() < end;) {
        std::this_thread::sleep_for(milliseconds(1));
      }
      ASSERT_TRUE(matched());
    }
    send(c.before);
    g_step_ns = c.step_ms * int64_t{1000000};
    send(c.after);
    if (c.late) subscribe();
    // Of several writers a depth of 1 keeps only one message.
    if (c.depth > 1 || c.writers == 1) {
      EXPECT_TRUE(spin_until([&] { return last == sent; }, kPatience));
    }
    // Alone, so that a depth of 1 has room for it.
    for (size_t w = 0; w < writers.size(); ++w) {
      send_from(w);
      EXPECT_TRUE(spin_until([&] { return last[w] == sent[w]; }, kPatience)) << "deaf to writer " << w;
    }
    spin_until([] { return false; }, milliseconds(10));
    EXPECT_TRUE(in_order);
    for (const auto& [message, times] : taken) {
      EXPECT_EQ(times, 1) << "message " << message.second << " of writer " << message.first;
    }
    if (HasFailure()) return;
  }
}

INSTANTIATE_TEST_SUITE_P(
    Dds, ClockStep,
    ::testing::Values(Case{1000, true, 2, -1200, 6, 6}, Case{100, false, 2, -1200, 6, 6},
                      Case{50, true, 5, -1200, 20, 20}, Case{10, false, 2, -1200, 6, 4},
                      Case{10, false, 2, -1200, 9, 9}, Case{100, false, 2, -20, 6, 6},
                      Case{100, false, 3, -1200, 5, 4}, Case{2, true, 2, -1200, 6, 6}, Case{1, true, 1, -1200, 1, 1},
                      Case{1, false, 1, -1200, 6, 6}, Case{1, true, 2, -1200, 6, 6}, Case{10, false, 1, -1200, 6, 9},
                      Case{50, true, 5, -1200, 20, 20, true}, Case{1, true, 1, -1200, 1, 1, true},
                      Case{100, false, 2, 1200, 6, 6}, Case{100, true, 2, 0, 6, 6}));

}  // namespace
