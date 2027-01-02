#include <gtest/gtest.h>
#include <linux/videodev2.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <memory>
#include <mowbite_msgs/msg/camera.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/obstacles.hpp>
#include <mowbite_msgs/srv/camera_shot.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <thread>
#include <vector>

#include "fake_video_device.h"
#include "mowbite_watch/watch.h"
#include "rtsp_test_client.h"
#include "test_util.h"
#include "tron_vision/stereo_node.h"

namespace tron_vision {
namespace {

using mowbite_msgs::msg::Camera;
using mowbite_msgs::msg::HardwareStatus;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

// One ROS context for all tests: once ROS has shut down, the watch of the process only counts its shutdown limit.
class StereoNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }
};

uint16_t FreePort() {
  RtspConfig config;
  config.port = 0;
  RtspServer probe(config, [] { return 0.0; });
  std::string error;
  return probe.Listen(error) ? probe.Port() : 0;
}

rclcpp::NodeOptions Options(const std::string& crash_dir, uint16_t port, const std::string& library) {
  rclcpp::NodeOptions options;
  // The memory of the test process, far more under ASan, is not the node's: over the limit the node would shut ROS
  // down for every later test.
  options.parameter_overrides({{"crash_dir", crash_dir},
                               {"rtsp_port", static_cast<int64_t>(port)},
                               {"encoder_library", library},
                               {"process", "stereo"},
                               {"max_rss_mb", int64_t{1} << 20}});
  return options;
}

// Spins the nodes in a thread of its own and keeps the entries of hw/cameras.
class Spinner {
 public:
  Spinner() : listener_(std::make_shared<rclcpp::Node>("listener")) {
    sub_ = listener_->create_subscription<Camera>("hw/cameras",
                                                  rclcpp::QoS(rclcpp::KeepLast(4)).reliable().transient_local(),
                                                  [this](const Camera& m) {
                                                    std::lock_guard<std::mutex> lock(mutex_);
                                                    cameras_.push_back(m);
                                                  });
    spinning_.add_node(listener_);
  }
  ~Spinner() {
    spinning_.cancel();
    if (thread_.joinable()) thread_.join();
  }
  void Add(const rclcpp::Node::SharedPtr& node) {
    spinning_.add_node(node);
  }
  void Start() {
    thread_ = std::thread([this] { spinning_.spin(); });
  }
  rclcpp::Node& Listener() {
    return *listener_;
  }
  // Waits until the newest entry meets the condition.
  bool WaitForCamera(const std::function<bool(const Camera&)>& meets, double seconds, Camera* got = nullptr) {
    const auto end = Clock::now() + std::chrono::duration<double>(seconds);
    while (Clock::now() < end) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!cameras_.empty() && meets(cameras_.back())) {
          if (got) *got = cameras_.back();
          return true;
        }
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

 private:
  rclcpp::Node::SharedPtr listener_;
  rclcpp::Subscription<Camera>::SharedPtr sub_;
  rclcpp::executors::SingleThreadedExecutor spinning_;
  std::mutex mutex_;
  std::vector<Camera> cameras_;
  std::thread thread_;
};

// hw/status at 10 Hz as tron_mcu sends it, and once more at once when the blade changes.
class Driver {
 public:
  explicit Driver(rclcpp::Node& node, bool blade = false)
      : pub_(node.create_publisher<HardwareStatus>("hw/status", 10)), blade_(blade) {
    thread_ = std::thread([this] {
      while (running_) {
        if (sending_) Send();
        std::this_thread::sleep_for(100ms);
      }
    });
  }
  ~Driver() {
    running_ = false;
    thread_.join();
  }
  void Blade(bool on) {
    blade_ = on;
    Send();
  }
  void Stop() {
    sending_ = false;
  }
  // The motor still reports rpm, for a blade that runs down after off.
  void Rpm(int16_t rpm) {
    rpm_ = rpm;
    Send();
  }

 private:
  void Send() {
    HardwareStatus msg;
    msg.telemetry_ok = true;
    msg.blade_on = blade_;
    msg.blade_motor.ok = true;
    msg.blade_motor.rpm = rpm_;
    pub_->publish(msg);
  }

  rclcpp::Publisher<HardwareStatus>::SharedPtr pub_;
  std::atomic<bool> blade_{false};
  std::atomic<int16_t> rpm_{0};
  std::atomic<bool> sending_{true};
  std::atomic<bool> running_{true};
  std::thread thread_;
};

// The driver model with a frame every 40 ms of real time; notes when the stream starts and stops, for other threads.
class TimedDevice : public test::FakeVideoDevice {
 public:
  TimedDevice() {
    frame_period_us = 40000;
    on_wait = [this](int timeout_ms) {
      if (hang) std::this_thread::sleep_for(30s);
      if (!streaming) return;
      const auto now = Clock::now();
      if (due_ < now - 1s) due_ = now + 40ms;
      std::this_thread::sleep_for(std::min<Clock::duration>(due_ - now, std::chrono::milliseconds(timeout_ms)));
      if (Clock::now() >= due_) {
        Push(0x80, buffer_bytes);
        due_ += 40ms;
      }
    };
  }
  int Ioctl(int fd, unsigned long request, void* arg) override {
    if (request == VIDIOC_STREAMON && refuse_on) {
      errno = EIO;
      return -1;
    }
    const int result = FakeVideoDevice::Ioctl(fd, request, arg);
    if (request == VIDIOC_STREAMON && result == 0) ons++;
    if (request == VIDIOC_STREAMOFF && result == 0) {
      off_at = Clock::now().time_since_epoch().count();
      offs++;
    }
    return result;
  }

  std::atomic<int> ons{0};
  std::atomic<int> offs{0};
  std::atomic<Clock::rep> off_at{0};
  std::atomic<bool> hang{false};
  std::atomic<bool> refuse_on{false};

 private:
  Clock::time_point due_{};
};

// A configured stereo camera on the driver model and the stand-in media library.
struct Rig {
  Rig() {
    std::filesystem::create_directories(dir.Path() + "/sys/video22");
    std::filesystem::create_directories(dir.Path() + "/sys/devices/rkcif-mipi-lvds3");
    std::filesystem::create_directories(dir.Path() + "/markers");
    dir.Write("sys/video22/name", "stream_cif_mipi_id0\n");
    std::filesystem::create_directory_symlink("../devices/rkcif-mipi-lvds3", dir.Path() + "/sys/video22/device");
    dir.Write("stereo", "configured\n");
    dir.Write("boot_id", "6b0a57c2-0000-4000-8000-00000000b007\n");
    // The memory of the test process is not the node's.
    dir.Write("statm", "30000 5000 900 1 0 20000 0\n");
    seams.device = &device;
    seams.crash_flag = dir.Path() + "/crash";
    seams.adjust = [this](StereoConfig& config, StereoCameraConfig& camera) {
      config.setup_file = dir.Path() + "/stereo";
      config.boot_id_file = dir.Path() + "/boot_id";
      config.statm = dir.Path() + "/statm";
      camera.sysfs = dir.Path() + "/sys";
      camera.processes_using = nullptr;
    };
  }
  std::shared_ptr<StereoNode> Make(bool stream_while_mowing = false) {
    rclcpp::NodeOptions options = Options(dir.Path() + "/markers", port, FAKE_MPP_LIB);
    if (stream_while_mowing) options.append_parameter_override("stream_while_mowing", true);
    return std::make_shared<StereoNode>(options, seams);
  }
  std::string Url(const std::string& rest = "") const {
    return "rtsp://127.0.0.1:" + std::to_string(port) + "/stereo" + rest;
  }
  // DESCRIBE, SETUP and PLAY against the node's loop thread.
  bool Play(const test::Client& client) const {
    const auto ask = [&client](const std::string& request) {
      client.Send(request);
      std::string answer;
      for (int i = 0; i < 20 && answer.find("\r\n\r\n") == std::string::npos; i++) answer += client.Receive();
      return answer;
    };
    if (ask("DESCRIBE " + Url() + " RTSP/1.0\r\nCSeq: 1\r\n\r\n").find("200 OK") == std::string::npos) return false;
    const std::string session = test::SessionOf(
        ask("SETUP " + Url("/trackID=0") + " RTSP/1.0\r\nCSeq: 2\r\nTransport: RTP/AVP/TCP;interleaved=0-1\r\n\r\n"));
    return !session.empty() &&
           ask("PLAY " + Url("/") + " RTSP/1.0\r\nCSeq: 3\r\nSession: " + session + "\r\n\r\n").find("200 OK") !=
               std::string::npos;
  }

  test::TempDir dir;
  TimedDevice device;
  StereoNodeSeams seams;
  uint16_t port = FreePort();
};

// Display only: the process publishes its state and its camera, subscribes to hw/status alone and calls nothing.
TEST_F(StereoNodeTest, TopicsOfTheDesignOnly) {
  test::TempDir dir;
  auto node = std::make_shared<StereoNode>(Options(dir.Path(), FreePort(), "/nonexistent/librockchip_mpp.so.1"));
  const std::set<std::string> allowed = {"/bridge/sensor_info", "/bridge/sensor_value", "/hw/cameras", "/rosout",
                                         "/parameter_events"};
  const auto graph = node->get_node_graph_interface();
  const auto publishers = graph->get_publisher_names_and_types_by_node("tron_stereo", "/");
  EXPECT_TRUE(publishers.count("/hw/cameras"));
  EXPECT_TRUE(publishers.count("/bridge/sensor_value"));
  for (const auto& [topic, types] : publishers) EXPECT_TRUE(allowed.count(topic)) << topic;
  const auto subscribers = graph->get_subscriber_names_and_types_by_node("tron_stereo", "/");
  EXPECT_TRUE(subscribers.count("/hw/status"));
  for (const auto& [topic, types] : subscribers) {
    EXPECT_TRUE(topic == "/hw/status" || topic == "/parameter_events") << topic;
  }
  EXPECT_TRUE(graph->get_client_names_and_types_by_node("tron_stereo", "/").empty());
  // Best effort: no feedback to the driver.
  const auto infos = node->get_subscriptions_info_by_topic("/hw/status");
  ASSERT_EQ(infos.size(), 1U);
  EXPECT_EQ(infos[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  // The blade lock holds unless the platform lifts it.
  EXPECT_FALSE(node->get_parameter("stream_while_mowing").as_bool());
}

// One entry on hw/cameras, latched; without the media library the camera is not set up.
TEST_F(StereoNodeTest, ReportsTheCameraLatched) {
  test::TempDir dir;
  const uint16_t port = FreePort();
  auto node = std::make_shared<StereoNode>(Options(dir.Path(), port, "/nonexistent/librockchip_mpp.so.1"));
  rclcpp::executors::SingleThreadedExecutor alone;
  alone.add_node(node);
  alone.spin_some(500ms);
  alone.remove_node(node);
  // Subscribed late on purpose: the entry has to come from the history.
  Spinner spinner;
  spinner.Add(node);
  spinner.Start();
  Camera c;
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera&) { return true; }, 10.0, &c));
  EXPECT_EQ(c.id, "stereo");
  EXPECT_EQ(c.process, "stereo");
  EXPECT_EQ(c.kind, Camera::KIND_STEREO);
  EXPECT_EQ(c.position, Camera::POSITION_FRONT);
  EXPECT_EQ(c.width, 640U);
  EXPECT_EQ(c.height, 480U);
  EXPECT_FALSE(c.detections);
  EXPECT_EQ(c.protocols, std::vector<std::string>{Camera::PROTOCOL_WEBRTC});
  EXPECT_EQ(c.source, "rtsp://127.0.0.1:" + std::to_string(port) + "/stereo");
  EXPECT_FALSE(c.available);
  EXPECT_EQ(c.reason, Camera::REASON_NOT_SET_UP);
  EXPECT_EQ(c.detail.rfind("encoder_missing: ", 0), 0U) << c.detail;
}

// A taken port is no signal, and the camera comes once the port is free again.
TEST_F(StereoNodeTest, TakenPortIsNoSignalUntilItIsFree) {
  test::TempDir dir;
  RtspConfig taken;
  taken.port = 0;
  auto other = std::make_unique<RtspServer>(taken, [] { return 0.0; });
  std::string error;
  ASSERT_TRUE(other->Listen(error));
  const int port = other->Port();
  auto node = std::make_shared<StereoNode>(Options(dir.Path(), port, "/nonexistent/librockchip_mpp.so.1"));
  Spinner spinner;
  spinner.Add(node);
  spinner.Start();
  Camera c;
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera&) { return true; }, 10.0, &c));
  EXPECT_FALSE(c.available);
  EXPECT_EQ(c.reason, Camera::REASON_NO_SIGNAL);
  EXPECT_EQ(c.detail.rfind("failed: RTSP port " + std::to_string(port), 0), 0U) << c.detail;
  other.reset();
  EXPECT_TRUE(spinner.WaitForCamera(
      [](const Camera& camera) { return camera.detail.rfind("failed: RTSP port", 0) != 0; }, 10.0, &c))
      << c.detail;
}

// The obstacles do not wait for the port of the picture: the camera runs, only its entry names the port. In a process
// of its own: the watch of this one has no place left for another node.
TEST_F(StereoNodeTest, TakenPortLeavesTheObstaclesTheirCamera) {
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
      {
        Rig rig;
        RtspConfig taken;
        taken.port = 0;
        auto other = std::make_unique<RtspServer>(taken, [] { return 0.0; });
        std::string error;
        EXPECT_TRUE(other->Listen(error)) << error;
        const int port = other->Port();
        rclcpp::NodeOptions options =
            Options(rig.dir.Path() + "/markers", static_cast<uint16_t>(port), FAKE_MPP_LIB);
        options.append_parameter_override("obstacles", true);
        options.append_parameter_override("wheel_radius", 0.1125);
        auto node = std::make_shared<StereoNode>(options, rig.seams);
        Spinner spinner;
        Driver driver(spinner.Listener());
        spinner.Add(node);
        spinner.Start();
        Camera c;
        EXPECT_TRUE(spinner.WaitForCamera([](const Camera&) { return true; }, 10.0, &c));
        EXPECT_FALSE(c.available);
        EXPECT_EQ(c.detail.rfind("failed: RTSP port " + std::to_string(port), 0), 0U) << c.detail;
        // The self-test starts the stream of the camera.
        const auto until = Clock::now() + 10s;
        while (rig.device.ons == 0 && Clock::now() < until) std::this_thread::sleep_for(20ms);
        EXPECT_GT(rig.device.ons.load(), 0);
        other.reset();
        EXPECT_TRUE(spinner.WaitForCamera(
            [](const Camera& camera) { return camera.detail.rfind("failed: RTSP port", 0) != 0; }, 10.0, &c))
            << c.detail;
        std::_Exit(HasFailure() ? 1 : 0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST_F(StereoNodeTest, RefusesAPortOutOfRange) {
  test::TempDir dir;
  EXPECT_THROW(StereoNode node(Options(dir.Path(), 0, "")), std::invalid_argument);
}

// Over DDS: the stream ends a few tenths of a second after hw/status says the blade runs, and when hw/status stops.
TEST_F(StereoNodeTest, BladeAndSilentDriverEndTheStream) {
  Rig rig;
  auto node = rig.Make();
  Spinner spinner;
  spinner.Add(node);
  Driver driver(spinner.Listener());
  spinner.Start();
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& c) { return c.available; }, 15.0));
  EXPECT_EQ(rig.device.ons, 1);
  test::Client client(rig.port);
  ASSERT_TRUE(rig.Play(client));
  for (int i = 0; i < 100 && rig.device.ons < 2; i++) std::this_thread::sleep_for(10ms);
  ASSERT_EQ(rig.device.ons, 2);
  std::this_thread::sleep_for(500ms);
  ASSERT_EQ(rig.device.offs, 1);

  const auto blade_at = Clock::now();
  driver.Blade(true);
  for (int i = 0; i < 200 && rig.device.offs < 2; i++) std::this_thread::sleep_for(1ms);
  ASSERT_EQ(rig.device.offs, 2);
  const double took =
      std::chrono::duration<double>(Clock::duration(rig.device.off_at) - blade_at.time_since_epoch()).count();
  std::printf("blade_on on hw/status to STREAMOFF: %.3f s\n", took);
  EXPECT_LT(took, 0.3);
  Camera c;
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return !m.available; }, 2.0, &c));
  EXPECT_EQ(c.reason, Camera::REASON_BLADE_RUNNING);

  // Blade off: available again without another self-test.
  driver.Blade(false);
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return m.available; }, 2.0));
  EXPECT_EQ(rig.device.ons, 2);

  // hw/status stops: not available within the age limit and a step.
  const auto silent_at = Clock::now();
  driver.Stop();
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return !m.available; }, 3.0, &c));
  EXPECT_EQ(c.reason, Camera::REASON_DRIVER_MISSING);
  EXPECT_LT(std::chrono::duration<double>(Clock::now() - silent_at).count(), 1.0 + 0.2 + 0.3);
}

// A blade that runs down after off still counts as turning: no stream until the motor reports 0 rpm.
TEST_F(StereoNodeTest, ARunningDownBladeKeepsTheStreamOff) {
  Rig rig;
  auto node = rig.Make();
  Spinner spinner;
  spinner.Add(node);
  Driver driver(spinner.Listener());
  spinner.Start();
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& c) { return c.available; }, 15.0));

  driver.Rpm(1800);
  Camera c;
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return !m.available; }, 2.0, &c));
  EXPECT_EQ(c.reason, Camera::REASON_BLADE_RUNNING);
  test::Client client(rig.port);
  EXPECT_FALSE(rig.Play(client));
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(rig.device.ons, 1);

  driver.Rpm(0);
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return m.available; }, 2.0));
}

// Reads the stream for this long; the bytes that came, 0 once the server has closed.
size_t ReadStream(const test::Client& client, std::chrono::milliseconds time) {
  size_t bytes = 0;
  const auto end = Clock::now() + time;
  while (Clock::now() < end) {
    const std::string got = client.Receive();
    if (got == "<closed>") return 0;
    bytes += got.size();
  }
  return bytes;
}

// stream_while_mowing: the stream goes on next to the blade and without hw/status; the self-test still waits for
// the blade to stop.
TEST_F(StereoNodeTest, StreamWhileMowingKeepsTheStream) {
  Rig rig;
  auto node = rig.Make(true);
  Spinner spinner;
  spinner.Add(node);
  Driver driver(spinner.Listener(), true);
  spinner.Start();
  ASSERT_TRUE(
      spinner.WaitForCamera([](const Camera& m) { return m.reason == Camera::REASON_BLADE_RUNNING; }, 5.0));
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(rig.device.ons, 0);

  driver.Blade(false);
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& m) { return m.available; }, 15.0));
  EXPECT_EQ(rig.device.ons, 1);
  test::Client client(rig.port);
  ASSERT_TRUE(rig.Play(client));
  for (int i = 0; i < 100 && rig.device.ons < 2; i++) std::this_thread::sleep_for(10ms);
  ASSERT_EQ(rig.device.ons, 2);

  driver.Blade(true);
  EXPECT_GT(ReadStream(client, 1000ms), 0U);
  // Longer than the age limit of hw/status.
  driver.Stop();
  EXPECT_GT(ReadStream(client, 2000ms), 0U);
  EXPECT_EQ(rig.device.offs, 1);
  EXPECT_TRUE(spinner.WaitForCamera([](const Camera& m) { return m.available; }, 0.1));
}

// A loop thread that hangs in the camera ends the process with the code of the watch.
TEST_F(StereoNodeTest, LoopThatHangsEndsTheProcess) {
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
      {
        Rig rig;
        rig.device.hang = true;
        auto node = rig.Make();
        Spinner spinner;
        spinner.Add(node);
        Driver driver(spinner.Listener());
        spinner.Start();
        std::this_thread::sleep_for(10s);
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(mowbite_watch::kExitCode), "tron_stereo_loop silent");
}

// The recording and the gain wish are off by default and stay below /run; a value of the wrong type leaves them off
// and the node runs. One list for both: the watch of a process has places for a few nodes only.
TEST_F(StereoNodeTest, RecordingAndGainWishOffByDefaultAndSurviveWrongValues) {
  struct Case {
    std::vector<rclcpp::Parameter> set;
    size_t expect_bytes;
    std::string expect_wish;
  };
  const std::string wish = "/run/mowbite-os/stereo-gain/wish";
  const std::vector<Case> cases = {
      {{}, 0, ""},
      {{{"record_max_mb", 250}, {"gain_wish_file", wish}}, 250UL << 20, wish},
      {{{"record_max_mb", 250.0}, {"record_keep_min", 30}, {"record_interval_s", 1}, {"gain_wish_file", ""}},
       250UL << 20,
       ""},
      {{{"record_max_mb", 301}, {"gain_wish_file", "/userdata/wish"}}, 0, ""},
      {{{"record_max_mb", 250}, {"record_dir", "/userdata/stereo-record"}, {"gain_wish_file", "/run/../etc/wish"}},
       0,
       ""},
      {{{"record_max_mb", "250"}, {"gain_wish_file", 1}}, 0, ""},
      {{{"record_max_mb", 250}, {"record_interval_s", "fast"}, {"gain_wish_file", true}}, 0, ""},
  };
  for (size_t i = 0; i < cases.size(); i++) {
    Rig rig;
    RecordLimits seen;
    std::string seen_wish = "unset";
    rig.seams.adjust = [&seen, &seen_wish, adjust = rig.seams.adjust](StereoConfig& config,
                                                                      StereoCameraConfig& camera) {
      adjust(config, camera);
      seen = config.record;
      seen_wish = config.gain_wish_file;
      // The node of the test writes no wish.
      config.gain_wish_file.clear();
    };
    rclcpp::NodeOptions options = Options(rig.dir.Path() + "/markers", rig.port, FAKE_MPP_LIB);
    for (const rclcpp::Parameter& p : cases[i].set) {
      options.append_parameter_override(p.get_name(), p.get_parameter_value());
    }
    EXPECT_NO_THROW(StereoNode node(options, rig.seams)) << i;
    EXPECT_EQ(seen.max_bytes, cases[i].expect_bytes) << i;
    EXPECT_EQ(seen_wish, cases[i].expect_wish) << i;
    if (cases[i].expect_bytes > 0) {
      EXPECT_EQ(seen.dir, "/run/mowbite-os/stereo-record") << i;
    }
    if (i == 1) {
      EXPECT_DOUBLE_EQ(seen.interval_s, 0.07);
    }
    if (i == 2) {
      EXPECT_DOUBLE_EQ(seen.keep_s, 1800.0);
      EXPECT_DOUBLE_EQ(seen.interval_s, 1.0);
    }
  }
}

TEST(StereoAvailability, ReasonsOfTheStates) {
  for (StereoState s : {StereoState::kReady, StereoState::kStreaming, StereoState::kStandby}) {
    EXPECT_TRUE(StereoAvailability(s).available);
    EXPECT_EQ(StereoAvailability(s).reason, "");
  }
  const std::vector<std::pair<StereoState, std::string>> reasons = {
      {StereoState::kPausedBlade, "BLADE_RUNNING"},     {StereoState::kPausedDriver, "DRIVER_MISSING"},
      {StereoState::kWaitingIdle, "SELF_TEST"},         {StereoState::kSelftest, "SELF_TEST"},
      {StereoState::kWaitingSetup, "NOT_SET_UP"},       {StereoState::kNotConfigured, "NOT_SET_UP"},
      {StereoState::kEncoderMissing, "NOT_SET_UP"},     {StereoState::kLocked, "LOCKED_AFTER_CRASH"},
      {StereoState::kPausedHot, "TOO_HOT"},             {StereoState::kOff, "NO_SIGNAL"},
      {StereoState::kNoFrames, "NO_SIGNAL"},            {StereoState::kStalled, "NO_SIGNAL"},
      {StereoState::kEncoderError, "NO_SIGNAL"},        {StereoState::kFailed, "NO_SIGNAL"}};
  for (const auto& [state, reason] : reasons) {
    EXPECT_FALSE(StereoAvailability(state).available) << StateName(state);
    EXPECT_EQ(StereoAvailability(state).reason, reason) << StateName(state);
  }
}

// With obstacles on, hw/obstacles, hw/obstacle_images and hw/standby come out and obstacles/photos_wanted,
// obstacles/photos_people and hw/obstacle_sensitivity go in, all latched, with hw/standby_request; nothing else.
TEST_F(StereoNodeTest, ObstaclesAddOnlyTheirTopics) {
  test::TempDir dir;
  rclcpp::NodeOptions options = Options(dir.Path(), FreePort(), "/nonexistent/librockchip_mpp.so.1");
  options.append_parameter_override("obstacles", true);
  ObstacleConfig got;
  StereoNodeSeams seams;
  seams.adjust_obstacles = [&got](ObstacleConfig& config) { got = config; };
  auto node = std::make_shared<StereoNode>(options, seams);
  // Shapes only where the setup asks for them.
  EXPECT_FALSE(got.find_shapes);
  EXPECT_DOUBLE_EQ(got.shape.min_height, 0.15);
  const std::set<std::string> allowed = {"/bridge/sensor_info", "/bridge/sensor_value", "/hw/cameras", "/rosout",
                                         "/parameter_events",    "/hw/obstacles",        "/hw/obstacle_images",
                                         "/hw/standby"};
  const auto graph = node->get_node_graph_interface();
  const auto publishers = graph->get_publisher_names_and_types_by_node("tron_stereo", "/");
  EXPECT_TRUE(publishers.count("/hw/obstacles"));
  EXPECT_TRUE(publishers.count("/hw/obstacle_images"));
  for (const auto& [topic, types] : publishers) EXPECT_TRUE(allowed.count(topic)) << topic;
  const auto subscribers = graph->get_subscriber_names_and_types_by_node("tron_stereo", "/");
  const std::set<std::string> latched = {"/obstacles/photos_wanted", "/obstacles/photos_people",
                                         "/hw/obstacle_sensitivity"};
  for (const auto& [topic, types] : subscribers) {
    EXPECT_TRUE(topic == "/hw/status" || topic == "/hw/standby_request" || topic == "/parameter_events" ||
                latched.count(topic))
        << topic;
  }
  EXPECT_TRUE(publishers.count("/hw/standby"));
  EXPECT_TRUE(subscribers.count("/hw/standby_request"));
  EXPECT_TRUE(graph->get_client_names_and_types_by_node("tron_stereo", "/").empty());
  for (const std::string& topic : latched) {
    EXPECT_TRUE(subscribers.count(topic)) << topic;
    const auto info = node->get_subscriptions_info_by_topic(topic);
    ASSERT_EQ(info.size(), 1U) << topic;
    EXPECT_EQ(info[0].qos_profile().durability(), rclcpp::DurabilityPolicy::TransientLocal) << topic;
    EXPECT_EQ(info[0].qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable) << topic;
  }
}

// model own takes model, classes and scores from own.; the vendor's values beside them, such as kind_ignore, stay out.
// model shadow keeps the vendor's and puts the own one beside it; with both its persons and animals count.
TEST_F(StereoNodeTest, TheOwnModelTakesItsValuesFromOwn) {
  test::TempDir dir;
  for (const std::string model : {"vendor", "own", "shadow", "both", "other"}) {
    rclcpp::NodeOptions options = Options(dir.Path(), FreePort(), "/nonexistent/librockchip_mpp.so.1");
    options.append_parameter_override("obstacles", true);
    options.append_parameter_override("model", model);
    options.append_parameter_override("model_path", "/v/model.rknn");
    options.append_parameter_override("labels_path", "/v/labels.txt");
    options.append_parameter_override("kind_person", std::vector<std::string>{"person"});
    options.append_parameter_override("kind_ignore", std::vector<std::string>{"dock"});
    options.append_parameter_override("own.model_path", "/o/model.rknn");
    options.append_parameter_override("own.labels_path", "/o/labels.txt");
    options.append_parameter_override("own.swap_rb", true);
    options.append_parameter_override("own.score_threshold", 0.4);
    options.append_parameter_override("own.kind_person", std::vector<std::string>{"person"});
    options.append_parameter_override("own.kind_animal", std::vector<std::string>{"dog", "bird"});
    options.append_parameter_override("own.known_heights", std::vector<std::string>{"bucket_can=0.3"});
    options.append_parameter_override("find_shapes", true);
    options.append_parameter_override("shape_min_height", 0.2);
    ObstacleConfig got;
    StereoNodeSeams seams;
    seams.adjust_obstacles = [&got](ObstacleConfig& config) { got = config; };
    auto node = std::make_shared<StereoNode>(options, seams);
    const bool own = model == "own";
    EXPECT_EQ(got.model_path, own ? "/o/model.rknn" : "/v/model.rknn") << model;
    EXPECT_EQ(got.labels_path, own ? "/o/labels.txt" : "/v/labels.txt") << model;
    EXPECT_EQ(got.swap_rb, own) << model;
    EXPECT_FLOAT_EQ(got.decode.score_threshold, own ? 0.4F : DecodeParams{}.score_threshold) << model;
    const std::vector<std::string> animal = own ? std::vector<std::string>{"dog", "bird"} : std::vector<std::string>{};
    const std::vector<std::string> ignore = own ? std::vector<std::string>{} : std::vector<std::string>{"dock"};
    EXPECT_EQ(got.kinds.animal, animal) << model;
    EXPECT_EQ(got.kinds.ignore, ignore) << model;
    EXPECT_EQ(got.known_height.size(), own ? 1U : 0U) << model;
    // The shapes need no model.
    EXPECT_TRUE(got.find_shapes) << model;
    EXPECT_DOUBLE_EQ(got.shape.min_height, 0.2) << model;
    const ShadowConfig& shadow = got.shadow;
    if (model != "shadow" && model != "both") {
      EXPECT_TRUE(shadow.model_path.empty()) << model;
      continue;
    }
    EXPECT_EQ(shadow.model_path, "/o/model.rknn");
    EXPECT_EQ(shadow.labels_path, "/o/labels.txt");
    EXPECT_TRUE(shadow.swap_rb);
    EXPECT_FLOAT_EQ(shadow.decode.score_threshold, 0.4F);
    EXPECT_EQ(shadow.kinds.animal, (std::vector<std::string>{"dog", "bird"}));
    EXPECT_TRUE(shadow.kinds.ignore.empty());
    EXPECT_EQ(shadow.npu_core, 1);
    // For the obstacles alone it keeps no photos and tells no differences.
    const bool both = model == "both";
    EXPECT_EQ(shadow.counts, both);
    EXPECT_EQ(shadow.tell, !both);
    EXPECT_EQ(shadow.photos.max_bytes, both ? 0U : size_t{50} << 20);
    EXPECT_EQ(shadow.photos.dir, "/var/lib/mowbite-vision/shadow");
  }
}

// hw/camera_shot answers at once: ahead without frames OFF, behind is the rear camera's, an unknown direction INVALID.
TEST_F(StereoNodeTest, TheCameraShotAnswersWithoutFrames) {
  using mowbite_msgs::srv::CameraShot;
  test::TempDir dir;
  rclcpp::NodeOptions options = Options(dir.Path(), FreePort(), "/nonexistent/librockchip_mpp.so.1");
  options.append_parameter_override("obstacles", true);
  auto node = std::make_shared<StereoNode>(options);
  Spinner spinner;
  spinner.Add(node);
  spinner.Start();
  auto client = spinner.Listener().create_client<CameraShot>("hw/camera_shot");
  ASSERT_TRUE(client->wait_for_service(2s));
  for (const auto& [direction, reason] : std::vector<std::pair<std::string, std::string>>{
           {CameraShot::Request::DIRECTION_AHEAD, CameraShot::Response::REASON_OFF},
           {CameraShot::Request::DIRECTION_BEHIND, CameraShot::Response::REASON_OFF},
           {"up", CameraShot::Response::REASON_INVALID}}) {
    auto request = std::make_shared<CameraShot::Request>();
    request->direction = direction;
    request->before = node->now();
    auto future = client->async_send_request(request);
    ASSERT_EQ(future.wait_for(500ms), std::future_status::ready) << direction;
    const auto response = future.get();
    EXPECT_FALSE(response->ok) << direction;
    EXPECT_EQ(response->reason, reason) << direction;
    EXPECT_EQ(response->source, "stereo") << direction;
    EXPECT_TRUE(response->jpeg.empty()) << direction;
  }
}

// Without its setup the camera says so on hw/obstacles at the fixed rate, without sight and without obstacles.
TEST_F(StereoNodeTest, NotSetUpIsSaidAtTheFixedRate) {
  Rig rig;
  rclcpp::NodeOptions options = Options(rig.dir.Path() + "/markers", rig.port, FAKE_MPP_LIB);
  options.append_parameter_override("obstacles", true);
  options.append_parameter_override("stream_while_mowing", true);
  options.append_parameter_override("wheel_radius", 0.1125);
  auto node = std::make_shared<StereoNode>(options, rig.seams);
  Spinner spinner;
  std::mutex mutex;
  std::vector<mowbite_msgs::msg::Obstacles> got;
  auto sub = spinner.Listener().create_subscription<mowbite_msgs::msg::Obstacles>(
      "hw/obstacles", 10, [&](const mowbite_msgs::msg::Obstacles& m) {
        std::lock_guard<std::mutex> lock(mutex);
        got.push_back(m);
      });
  spinner.Add(node);
  spinner.Start();
  std::this_thread::sleep_for(1500ms);
  std::lock_guard<std::mutex> lock(mutex);
  // 5 per second; the first ones may come before the listener is matched.
  EXPECT_GE(got.size(), 5U);
  EXPECT_LE(got.size(), 9U);
  for (const auto& m : got) {
    EXPECT_FALSE(m.sight);
    EXPECT_EQ(m.reason, mowbite_msgs::msg::Obstacles::REASON_NOT_SET_UP);
    EXPECT_EQ(m.detail, "no camera mount");
    EXPECT_EQ(m.source, "stereo");
    EXPECT_EQ(m.header.frame_id, "base_link");
    EXPECT_TRUE(m.obstacles.empty());
  }
}

// hw/standby_request turns the camera off and hw/standby says so; without further requests it runs again by itself.
TEST_F(StereoNodeTest, TheStandbyHoldsOnlyWhileItIsAskedFor) {
  using mowbite_msgs::msg::Obstacles;
  Rig rig;
  rclcpp::NodeOptions options = Options(rig.dir.Path() + "/markers", rig.port, FAKE_MPP_LIB);
  options.append_parameter_override("obstacles", true);
  options.append_parameter_override("stream_while_mowing", true);
  auto node = std::make_shared<StereoNode>(options, rig.seams);
  Spinner spinner;
  rclcpp::Node& listener = spinner.Listener();
  Driver driver(listener);
  std::mutex mutex;
  // Each change of hw/standby, and how often true came.
  std::vector<bool> answers;
  int rests = 0;
  auto sub = listener.create_subscription<std_msgs::msg::Bool>(
      "hw/standby", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [&](const std_msgs::msg::Bool& m) {
        std::lock_guard<std::mutex> lock(mutex);
        rests += m.data ? 1 : 0;
        if (answers.empty() || answers.back() != m.data) answers.push_back(m.data);
      });
  const auto answered = [&](const std::vector<bool>& expected, double seconds) {
    const auto end = Clock::now() + std::chrono::duration<double>(seconds);
    while (Clock::now() < end) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (answers == expected) return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  };
  auto wish = listener.create_publisher<std_msgs::msg::Bool>("hw/standby_request", 1);
  spinner.Add(node);
  spinner.Start();
  ASSERT_TRUE(spinner.WaitForCamera([](const Camera& c) { return c.available; }, 5.0));
  EXPECT_TRUE(answered({false}, 1.0));
  ASSERT_EQ(rig.device.ons, 2);

  std_msgs::msg::Bool on;
  on.data = true;
  wish->publish(on);
  const auto asked = Clock::now();
  EXPECT_TRUE(answered({false, true}, 1.0));
  EXPECT_EQ(rig.device.offs, 2);

  // No further request: the camera comes back after the hold, and not before.
  EXPECT_TRUE(answered({false, true, false}, 5.0));
  const double held = std::chrono::duration<double>(Clock::now() - asked).count();
  EXPECT_GE(held, StandbyRequest::kHoldS - 0.1);
  EXPECT_LE(held, StandbyRequest::kHoldS + 1.0);
  {
    // Once a second while it lasts.
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_GE(rests, 3);
    EXPECT_LE(rests, 4);
  }
  EXPECT_EQ(rig.device.ons, 3);
  // The camera stays on offer all the time.
  EXPECT_FALSE(spinner.WaitForCamera([](const Camera& c) { return !c.available; }, 0.1));

  wish->publish(on);
  EXPECT_TRUE(answered({false, true, false, true}, 1.0));
  // A false ends it at once, also for a camera that does not come back, which then never claims to stand by.
  rig.device.refuse_on = true;
  on.data = false;
  wish->publish(on);
  EXPECT_TRUE(answered({false, true, false, true, false}, 1.0));
  Camera entry;
  EXPECT_TRUE(spinner.WaitForCamera([](const Camera& c) { return !c.available; }, 1.0, &entry));
  EXPECT_EQ(entry.reason, Camera::REASON_NO_SIGNAL);
  on.data = true;
  wish->publish(on);
  EXPECT_FALSE(answered({false, true, false, true, false, true}, 0.5));
}

TEST(ObstaclesMessage, CarriesTheReport) {
  ObstacleReport report;
  report.view = {0.6, 0.03, 0.75, -0.75, 0.4, 3.0};
  FoundObstacle o;
  o.kind = ObstacleKind::kAnimal;
  o.class_name = "dog";
  o.score = 0.8;
  o.spot = {1.5, -0.2, 0.01, 0.002, 0.004};
  o.radius = 0.2;
  o.height = std::nan("");
  o.cut_bottom = true;
  o.from = PositionFrom::kBoth;
  o.agrees = true;
  o.box = {100.0, 200.0, 180.0, 300.0};
  report.obstacles = {o};
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 7;
  const auto m = ObstaclesMessage(report, "stereo", stamp);
  EXPECT_TRUE(m.sight);
  EXPECT_EQ(m.reason, "");
  EXPECT_EQ(m.header.stamp.sec, 7);
  EXPECT_FLOAT_EQ(m.view_angle_right, -0.75F);
  EXPECT_FLOAT_EQ(m.view_range_min, 0.4F);
  ASSERT_EQ(m.obstacles.size(), 1U);
  const auto& g = m.obstacles[0];
  EXPECT_EQ(g.kind, mowbite_msgs::msg::Obstacle::KIND_ANIMAL);
  EXPECT_EQ(g.class_name, "dog");
  EXPECT_FLOAT_EQ(g.x, 1.5F);
  EXPECT_FLOAT_EQ(g.cov_xy, 0.002F);
  EXPECT_TRUE(std::isnan(g.height));
  EXPECT_TRUE(g.cut_bottom);
  EXPECT_EQ(g.position_from, mowbite_msgs::msg::Obstacle::FROM_BOTH);
  EXPECT_TRUE(g.agrees);
  EXPECT_FLOAT_EQ(g.box_w, 80.0F);
  EXPECT_FLOAT_EQ(g.box_h, 100.0F);
  // Without sight nothing on the ground counts.
  report.reason = SightReason::kTooDark;
  const auto dark = ObstaclesMessage(report, "stereo", stamp);
  EXPECT_FALSE(dark.sight);
  EXPECT_EQ(dark.reason, mowbite_msgs::msg::Obstacles::REASON_TOO_DARK);
  EXPECT_TRUE(dark.obstacles.empty());
}

TEST(ObstaclesMessage, CarriesWhatHasNoName) {
  using mowbite_msgs::msg::Obstacle;
  ObstacleReport report;
  report.view = {0.47, 0.03, 0.75, -0.75, 0.4, 2.0};
  FoundObstacle o;
  o.class_name = "ball";
  o.score = 0.7;
  report.obstacles = {o};
  ShapeFind s;
  s.spot = {1.4, 0.2, 0.01, 0.002, 0.004};
  s.radius = 0.15;
  s.height = std::nan("");
  s.range = 0.9;
  s.cut_bottom = true;
  s.box = {100.0, 200.0, 180.0, 300.0};
  report.shapes = {s};
  report.shape_range = 1.25;
  builtin_interfaces::msg::Time stamp;
  const auto m = ObstaclesMessage(report, "stereo", stamp);
  EXPECT_FLOAT_EQ(m.shape_range_max, 1.25F);
  ASSERT_EQ(m.obstacles.size(), 2U);
  EXPECT_EQ(m.obstacles[0].kind, Obstacle::KIND_OBJECT);
  const Obstacle& g = m.obstacles[1];
  EXPECT_EQ(g.kind, Obstacle::KIND_UNKNOWN);
  EXPECT_EQ(g.class_name, "");
  EXPECT_FLOAT_EQ(g.score, 1.0F);
  EXPECT_FLOAT_EQ(g.x, 1.4F);
  EXPECT_FLOAT_EQ(g.y, 0.2F);
  EXPECT_FLOAT_EQ(g.cov_yy, 0.004F);
  EXPECT_FLOAT_EQ(g.radius, 0.15F);
  EXPECT_TRUE(std::isnan(g.height));
  EXPECT_TRUE(g.cut_bottom);
  EXPECT_EQ(g.position_from, Obstacle::FROM_STEREO);
  EXPECT_FALSE(g.agrees);
  EXPECT_FLOAT_EQ(g.box_x, 100.0F);
  EXPECT_FLOAT_EQ(g.box_h, 100.0F);
  // Never farther than the view the message tells.
  report.shape_range = 2.5;
  EXPECT_FLOAT_EQ(ObstaclesMessage(report, "stereo", stamp).shape_range_max, 2.0F);
  report.reason = SightReason::kTooDark;
  const auto dark = ObstaclesMessage(report, "stereo", stamp);
  EXPECT_TRUE(dark.obstacles.empty());
  EXPECT_FLOAT_EQ(dark.shape_range_max, 0.0F);
}

// What is seen without a place goes out by its directions, as the tracker takes them: finite, left of right, inside
// the view; never without sight.
TEST(ObstaclesMessage, CarriesWhatHasNoPlace) {
  ObstacleReport report;
  report.view = {0.6, 0.03, 0.75, -0.75, 0.4, 3.0};
  report.unplaced = {{ObstacleKind::kPerson, 0.3, 0.1}, {ObstacleKind::kAnimal, -0.2, -0.4}};
  builtin_interfaces::msg::Time stamp;
  const auto m = ObstaclesMessage(report, "stereo", stamp);
  ASSERT_EQ(m.unplaced.size(), 2U);
  EXPECT_EQ(m.unplaced[0].kind, mowbite_msgs::msg::Obstacle::KIND_PERSON);
  EXPECT_FLOAT_EQ(m.unplaced[0].angle_left, 0.3F);
  EXPECT_FLOAT_EQ(m.unplaced[0].angle_right, 0.1F);
  EXPECT_EQ(m.unplaced[1].kind, mowbite_msgs::msg::Obstacle::KIND_ANIMAL);
  EXPECT_FLOAT_EQ(m.unplaced[1].angle_right, -0.4F);
  report.reason = SightReason::kTooDark;
  EXPECT_TRUE(ObstaclesMessage(report, "stereo", stamp).unplaced.empty());
}

}  // namespace
}  // namespace tron_vision
