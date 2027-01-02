#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cctype>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <netdb.h>
#include <poll.h>
#include <mowbite_component/node_options.h>
#include <sys/socket.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mqtt/async_client.h>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/waitable.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/bridge_core.h"
#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/event_log.h"
#include "mowbite_bridge/inbox.h"
#include "mowbite_bridge/live.h"
#include "mowbite_bridge/pose_window.h"
#include "mowbite_bridge/shock.h"
#include "mowbite_bridge/system_stats.h"
#include "mowbite_bridge/track.h"
#include "mowbite_localization/tilt.h"
#include "mowbite_msgs/msg/action_list.hpp"
#include "mowbite_msgs/msg/hardware_capabilities.hpp"
#include "mowbite_msgs/msg/mqtt_publish.hpp"
#include "mowbite_msgs/msg/reason_change.hpp"
#include "mowbite_msgs/msg/robot_pose.hpp"
#include "mowbite_msgs/msg/robot_state.hpp"
#include "mowbite_msgs/msg/rpc_error.hpp"
#include "mowbite_msgs/msg/rpc_methods.hpp"
#include "mowbite_msgs/msg/rpc_request.hpp"
#include "mowbite_msgs/msg/rpc_response.hpp"
#include "mowbite_msgs/msg/sensor_spec.hpp"
#include "mowbite_msgs/msg/sensor_value.hpp"
#include "mowbite_msgs/srv/remote_stop.hpp"
#include "mowbite_watch/attach.h"

namespace mowbite_bridge {

namespace {

using namespace std::chrono_literals;
namespace msg = mowbite_msgs::msg;
namespace srv = mowbite_msgs::srv;

constexpr auto kRetryCheck = 1s;
// The MQTT input gives way to the timers, the sign for mowbite_watch among them, after this long.
constexpr auto kDrainTurn = 50ms;
// mowbite_safety answers a stop within 3 s; a stop without answer after this long is given up.
constexpr auto kStopWait = 5s;
constexpr auto kRetrySpacing = 5s;
constexpr auto kPositionPeriod = 150ms;
constexpr auto kSavePeriod = 30s;
constexpr auto kRestartNoteDelay = 1s;
constexpr auto kProvidersPeriod = 1s;
constexpr auto kTickPeriod = 250ms;
// What cpu_percent of system.stats and the sensor of that name are taken over.
constexpr auto kCpuPeriod = 5s;
constexpr char kMethodsTopic[] = "bridge/rpc/methods";
constexpr char kSensorInfoTopic[] = "bridge/sensor_info";
constexpr char kSensorValueTopic[] = "bridge/sensor_value";
constexpr char kCpuSensor[] = "cpu_percent";
constexpr auto kShockPeriod = 1s;
constexpr auto kLivePeriod = std::chrono::milliseconds(1000 / kLiveRate);
constexpr char kAccelSensor[] = "accel";
constexpr char kAccelPeakSensor[] = "accel_peak";
constexpr char kActionsTopic[] = "bridge/actions";
constexpr int kReachableTimeoutMs = 1000;
// The account of the bridge at the internal listener of the login (FP56); its key is in mqtt_key_file.
constexpr char kInternalUser[] = "bridge";
constexpr std::size_t kMaxKeyBytes = 128;
constexpr char kRestartNote[] = "container_exit.json";
// Left by the start of the stack after it took data_dir back for an older image.
constexpr char kRollbackNote[] = "data_rollback.json";

double SteadyNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double WallNow() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

rclcpp::QoS Latched(std::size_t depth) {
  return rclcpp::QoS(depth).reliable().transient_local();
}

// Distances count as unknown for the app.
Meaning MeaningOf(uint8_t meaning) {
  switch (meaning) {
    case msg::SensorSpec::MEANING_VOLTAGE: return Meaning::kVoltage;
    case msg::SensorSpec::MEANING_CURRENT: return Meaning::kCurrent;
    case msg::SensorSpec::MEANING_TEMPERATURE: return Meaning::kTemperature;
    case msg::SensorSpec::MEANING_REVOLUTIONS: return Meaning::kRevolutions;
    default: return Meaning::kUnknown;
  }
}

// The GID of a publisher as the core's name for it; empty for one without (all zero).
template <typename Bytes>
std::string ProviderName(const Bytes& gid) {
  static constexpr char kDigits[] = "0123456789abcdef";
  std::string name;
  bool any = false;
  for (const uint8_t byte : gid) {
    any = any || byte != 0;
    name += kDigits[byte >> 4];
    name += kDigits[byte & 15];
  }
  return any ? name : "";
}

std::optional<double> Limit(double value) {
  if (std::isfinite(value)) return value;
  return std::nullopt;
}

// A number of the bridge itself; NaN for a bound it has not.
msg::SensorSpec OwnSensor(const char* id, double min, double max) {
  const mowbite_api::SensorEntry& entry = *mowbite_api::FindSensor(id);
  msg::SensorSpec spec;
  spec.id = entry.id;
  spec.name = entry.name;
  spec.unit = entry.unit;
  spec.kind = msg::SensorSpec::KIND_NUMBER;
  spec.meaning = msg::SensorSpec::MEANING_UNKNOWN;
  spec.min = min;
  spec.max = max;
  spec.critical_low = spec.critical_high = std::numeric_limits<double>::quiet_NaN();
  return spec;
}

// The mower drives for its job by itself: not paused, not in an emergency, not by hand.
bool DrivesItself(const msg::RobotState& m) {
  return !m.emergency &&
         (m.current_state == "MOWING" || m.current_state == "UNDOCKING" || m.current_state == "DOCKING");
}

SensorDescription Describe(const msg::SensorSpec& spec) {
  SensorDescription s;
  s.id = spec.id;
  s.name = spec.name;
  s.is_text = spec.kind == msg::SensorSpec::KIND_TEXT;
  s.meaning = MeaningOf(spec.meaning);
  s.unit = spec.unit;
  if (std::isfinite(spec.min) && std::isfinite(spec.max)) {
    s.min = spec.min;
    s.max = spec.max;
  }
  s.critical_low = Limit(spec.critical_low);
  s.critical_high = Limit(spec.critical_high);
  return s;
}

RobotStateView View(const msg::RobotState& m) {
  RobotStateView v;
  v.battery_percentage = m.battery_percentage;
  v.gps_percentage = m.gps_percentage;
  v.current_state = m.current_state;
  v.current_sub_state = m.current_sub_state;
  v.current_area = m.current_area;
  v.current_path = m.current_path;
  v.current_path_index = m.current_path_index;
  for (const auto& piece : m.left_out) v.left_out.push_back({piece.path, piece.first, piece.last, piece.retry});
  v.retry_index = m.retry_index;
  v.task_index = m.task_index;
  v.task_count = m.task_count;
  v.pause_reason = m.pause_reason;
  v.pause_kind = m.pause_kind;
  if (!m.waiting_for.empty()) v.waiting = WaitingView{m.waiting_for, m.waiting_since, m.waiting_from, m.waiting_until};
  if (!m.announced_by.empty()) v.announced = AnnouncedView{m.announced_by, m.announced_command, m.announced_left};
  v.starting = m.starting;
  v.emergency = m.emergency;
  v.emergency_reason = m.emergency_reason;
  v.emergency_home_only = m.emergency_home_only;
  if (!m.rear_watch.empty()) v.rear_watch = m.rear_watch;
  if (!m.standby.empty()) v.standby = m.standby;
  v.waking_for = m.waking_for;
  v.latch_count = m.latch_count;
  v.is_charging = m.is_charging;
  v.rain_detected = m.rain_detected;
  v.blade_running = m.blade_running;
  v.hardware = m.hardware;
  v.x = m.pose_x;
  v.y = m.pose_y;
  v.heading = m.pose_heading;
  v.pos_accuracy = m.pos_accuracy;
  v.heading_accuracy = m.heading_accuracy;
  v.heading_valid = m.heading_valid;
  return v;
}

std::string JoinPath(const std::string& dir, const std::string& name) {
  return dir.empty() ? "" : dir + "/" + name;
}

// Whether the broker takes a TCP connection within kReachableTimeoutMs; it tells a broker that dropped a connect from
// one that cannot be reached.
bool TakesTcp(const std::string& host, int64_t port) {
  addrinfo hints{};
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* found = nullptr;
  if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &found) != 0) return false;
  bool reached = false;
  for (addrinfo* a = found; a && !reached; a = a->ai_next) {
    const int fd = socket(a->ai_family, a->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, a->ai_protocol);
    if (fd < 0) continue;
    if (connect(fd, a->ai_addr, a->ai_addrlen) == 0) {
      reached = true;
    } else if (errno == EINPROGRESS) {
      pollfd p{fd, POLLOUT, 0};
      int error = 0;
      socklen_t length = sizeof(error);
      reached = poll(&p, 1, kReachableTimeoutMs) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length) == 0 &&
                error == 0;
    }
    close(fd);
  }
  freeaddrinfo(found);
  return reached;
}

// Runs a callback in the executor once another thread has called Wake().
class Wakeup : public rclcpp::Waitable {
 public:
  Wakeup(const rclcpp::Context::SharedPtr& context, std::function<void()> callback)
      : condition_(context), callback_(std::move(callback)) {}

  // Called from the MQTT client's thread, so it must not throw there; the next wake drains what is left.
  void Wake() noexcept {
    try {
      condition_.trigger();
    } catch (...) {  // NOLINT(bugprone-empty-catch): must not throw on the client's thread
    }
  }

  size_t get_number_of_ready_guard_conditions() override { return 1; }
  void add_to_wait_set(rcl_wait_set_t& wait_set) override { condition_.add_to_wait_set(wait_set); }
  bool is_ready(const rcl_wait_set_t& wait_set) override {
    for (size_t i = 0; i < wait_set.size_of_guard_conditions; ++i) {
      if (wait_set.guard_conditions[i] == &condition_.get_rcl_guard_condition()) return true;
    }
    return false;
  }
  std::shared_ptr<void> take_data() override { return nullptr; }
  void execute(const std::shared_ptr<void>&) override { callback_(); }

 private:
  rclcpp::GuardCondition condition_;
  std::function<void()> callback_;
};

}  // namespace

// Carries messages between the nodes, MQTT and BridgeCore; the core is used from the executor only.
class BridgeNode : public rclcpp::Node {
 public:
  explicit BridgeNode(const rclcpp::NodeOptions& options)
      : Node("mowbite_bridge", mowbite_component::StartupOnly(options)),
        host_(declare_parameter("mqtt_host", std::string("127.0.0.1"))),
        port_(declare_parameter("mqtt_port", 1883)),
        data_dir_(declare_parameter("data_dir", std::string())),
        key_file_(declare_parameter("mqtt_key_file", std::string())),
        internal_port_(declare_parameter("mqtt_internal_port", 1884)),
        core_(BridgeConfig{declare_parameter("software_version", std::string()),
                           declare_parameter("params_json", std::string("{}")),
                           declare_parameter("update_path", std::string()), nullptr,
                           declare_parameter("openmower_names", true),
                           [this] { return DataRollbackInfo(ReadNote(kRollbackNote)); }}),
        events_(JoinPath(data_dir_, "event_history"),
                static_cast<std::size_t>(std::max<int64_t>(0, declare_parameter("event_history_days", 60))),
                static_cast<std::uintmax_t>(std::max(0.0, declare_parameter("event_history_max_mb", 20.0)) * 1e6)),
        track_(JoinPath(data_dir_, "position_history"),
               static_cast<double>(declare_parameter("position_history_days", 60)),
               static_cast<std::uintmax_t>(std::max(0.0, declare_parameter("position_history_max_mb", 50.0)) * 1e6)) {
    if (data_dir_.empty()) RCLCPP_WARN(get_logger(), "No data_dir: event history and track are not kept");
    track_.Open(WallNow());
    core_.SetEventSink([this](const Json& event) {
      const double now = WallNow();
      Written("event history", events_.Write(event, now), &events_failed_);
      track_.OnEvent(event, now);
    });
    core_.AddLocalMethod("events.history", [this](const Json& p) { return events_.Read(p, WallNow()); });
    core_.AddLocalMethod("events.history.list", [this](const Json&) { return events_.List(); });
    core_.AddLocalMethod("events.history.delete", [this](const Json& p) { return events_.Erase(p); });
    core_.AddLocalMethod("position.history", [this](const Json& p) { return track_.History(p); });
    core_.AddLocalMethod("position.history.list", [this](const Json&) { return track_.List(); });
    core_.AddLocalMethod("position.history.delete", [this](const Json& p) { return track_.Erase(p); });
    core_.AddLocalMethod("system.stats", [this](const Json&) {
      SystemSources sources;
      sources.data = data_dir_;
      return SystemStats(sources, cpu_use_.percent());
    });
    core_.AddLocalMethod("live.subscribe", [this](const Json& p) {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      const Json answer = live_.Subscribe(p, core_.AskedFromAway(), SteadyNow());
      live_timer_->reset();
      return answer;
    });
    core_.Start(WallNow());

    action_pub_ = create_publisher<std_msgs::msg::String>("bridge/action", 10);
    teleop_pub_ = create_publisher<geometry_msgs::msg::Twist>("bridge/teleop", 10);
    request_pub_ = create_publisher<msg::RpcRequest>("bridge/rpc/request", 100);
    route_pub_ = create_publisher<std_msgs::msg::String>("host/route", Latched(1));
    cellular_pub_ = create_publisher<std_msgs::msg::String>("host/cellular", Latched(1));
    host_updated_pub_ = create_publisher<std_msgs::msg::Bool>("host/updated", Latched(1));
    host_event_pub_ = create_publisher<std_msgs::msg::String>("host/event", rclcpp::QoS(50));
    app_access_pub_ = create_publisher<std_msgs::msg::String>("bridge/app_access", Latched(1));
    app_seen_pub_ = create_publisher<std_msgs::msg::Empty>("bridge/app_seen", 1);
    stop_client_ = create_client<srv::RemoteStop>("safety/stop");

    Subscribe<msg::RobotState>("bridge/robot_state", rclcpp::QoS(10), [this](const msg::RobotState& m) {
      core_.OnRobotState(View(m));
      std::lock_guard<std::mutex> motion_lock(motion_mutex_);
      shock_.OnState(m.job_id, DrivesItself(m), std::chrono::steady_clock::now());
    });
    Subscribe<msg::ReasonChange>("bridge/reason_change", rclcpp::QoS(50), [this](const msg::ReasonChange& m) {
      core_.OnReasonChange(m.before, m.after, WallNow());
    });
    SubscribeFrom<msg::SensorSpec>(kSensorInfoTopic, Latched(100),
                                   [this](const msg::SensorSpec& m, const std::string& provider) {
                                     text_sensors_[m.id] = m.kind == msg::SensorSpec::KIND_TEXT;
                                     core_.OnSensor(Describe(m), provider);
                                   });
    Subscribe<msg::SensorValue>(kSensorValueTopic, rclcpp::QoS(100), [this](const msg::SensorValue& m) {
      const auto known = text_sensors_.find(m.sensor_id);
      const bool text = known != text_sensors_.end() && known->second;
      core_.OnSensorValue(m.sensor_id, text ? Json(m.text) : Json(m.value), WallNow());
    });
    SubscribeFrom<msg::ActionList>(kActionsTopic, Latched(50),
                                   [this](const msg::ActionList& m, const std::string& provider) {
                                     std::vector<ActionItem> items;
                                     for (const auto& a : m.actions) {
                                       items.push_back({a.id, a.name, a.enabled, a.reason});
                                     }
                                     core_.OnActions(m.node_prefix, items, provider);
                                   });
    Subscribe<std_msgs::msg::String>("bridge/params", Latched(50),
                                     [this](const std_msgs::msg::String& m) {
                                       core_.OnParams(m.data);
                                       const std::optional<LiveTilt> mounting = MountingOf(m.data);
                                       if (!mounting) return;
                                       std::lock_guard<std::mutex> lock(motion_mutex_);
                                       imu_mounting_ = {mounting->roll, mounting->pitch};
                                     });
    Subscribe<msg::MqttPublish>("bridge/publish", rclcpp::QoS(100), [this](const msg::MqttPublish& m) {
      core_.OnPublish(m.topic, m.payload, m.retain);
    });
    SubscribeFrom<msg::RpcMethods>(kMethodsTopic, Latched(50),
                                   [this](const msg::RpcMethods& m, const std::string& provider) {
                                     core_.OnRpcMethods(m.node_id, m.methods, provider, m.app_methods);
                                   });
    Subscribe<msg::RpcResponse>("bridge/rpc/response", rclcpp::QoS(100), [this](const msg::RpcResponse& m) {
      core_.OnRpcResponse(m.id, m.result);
    });
    Subscribe<msg::RpcError>("bridge/rpc/error", rclcpp::QoS(100), [this](const msg::RpcError& m) {
      core_.OnRpcError(m.id, m.code, m.message, m.data);
    });
    Subscribe<msg::RobotPose>("localization/pose", rclcpp::QoS(10), [this](const msg::RobotPose& m) {
      const PlanePose pose{m.x, m.y, m.heading};
      if (std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.heading)) window_.Add(pose);
      std::lock_guard<std::mutex> lock(motion_mutex_);
      live_.AddPose({m.x, m.y, m.heading, m.heading_valid, m.position_accuracy, m.speed},
                    rclcpp::Time(m.header.stamp).seconds(), SteadyNow());
    });
    Subscribe<std_msgs::msg::String>("map/json", Latched(1),
                                     [this](const std_msgs::msg::String& m) { core_.OnMap(m.data); });
    Subscribe<msg::HardwareCapabilities>("hw/capabilities", Latched(1), [this](const msg::HardwareCapabilities& m) {
      core_.OnPlatform(m.platform,
                       StopRelease(m.stop_release_free_s, m.stop_release_hold_s, m.stop_release_max_hold_s),
                       BladeHeight(m.blade_height_control, m.blade_height_min_mm, m.blade_height_max_mm,
                                   m.blade_height_default_mm),
                       Board(m.board, m.board_variant), m.standby);
      std::lock_guard<std::mutex> lock(motion_mutex_);
      wheel_distance_ = m.wheel_distance;
    });
    Subscribe<geometry_msgs::msg::TwistStamped>(
        "hw/wheel_odom", rclcpp::QoS(10), [this](const geometry_msgs::msg::TwistStamped& m) {
          std::lock_guard<std::mutex> lock(motion_mutex_);
          if (!(wheel_distance_ > 0)) return;
          live_.AddWheels(WheelsOf(m.twist.linear.x, m.twist.angular.z, wheel_distance_), SteadyNow());
        });
    Subscribe<std_msgs::msg::String>("logic/setting_notices", Latched(1), [this](const std_msgs::msg::String& m) {
      core_.OnSettingNotices(m.data);
    });
    // Transient local: the WARN lines from before this node met the others are in logs.recent too.
    Subscribe<rcl_interfaces::msg::Log>("/rosout", Latched(1000), [this](const rcl_interfaces::msg::Log& m) {
      core_.OnLog(rclcpp::Time(m.stamp).seconds(), m.level, m.name, m.msg);
    });

    position_timer_ = create_wall_timer(kPositionPeriod, [this] {
      Locked("position", [&] {
        const auto pose = window_.Take();
        if (!pose) return;
        track_.Add(pose->x, pose->y, WallNow());
        core_.SendPosition(pose->x, pose->y, pose->heading, track_.Attributes());
      });
    });
    save_timer_ = create_wall_timer(kSavePeriod, [this] { Locked("track save", [&] { Written("track", track_.Save(), &track_failed_); }); });
    providers_timer_ = create_wall_timer(kProvidersPeriod, [this] {
      // A graph that cannot be read skips the check: it throws, and no provider counts as missing.
      Locked("providers", [&] {
        std::set<std::string> alive;
        // The providers are publishers by their GID: each topic they publish on counts.
        for (const char* topic : {kMethodsTopic, kSensorInfoTopic, kActionsTopic}) {
          for (const auto& publisher : get_publishers_info_by_topic(topic)) {
            alive.insert(ProviderName(publisher.endpoint_gid()));
          }
        }
        core_.OnProviders(alive);
      });
    });
    tick_timer_ = create_wall_timer(kTickPeriod, [this] {
      Locked("tick", [&] {
        core_.Tick(WallNow());
        SendWaitingStops();
        ExpireStops();
      });
    });
    // Sent as the sensors of the other nodes are, so mowbite_stats keeps its history too.
    sensor_info_pub_ = create_publisher<msg::SensorSpec>(kSensorInfoTopic, Latched(3));
    sensor_value_pub_ = create_publisher<msg::SensorValue>(kSensorValueTopic, 10);
    sensor_info_pub_->publish(OwnSensor(kCpuSensor, 0, 100));
    cpu_use_.Sample();
    cpu_timer_ = create_wall_timer(kCpuPeriod, [this] { Locked("cpu", [&] { SampleCpu(); }); });
    // Every sample counts, so without the lock of the core and with room for a stall of the bridge.
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", rclcpp::SensorDataQoS().keep_last(200), [this](const sensor_msgs::msg::Imu& m) { OnImu(m); });
    shock_timer_ = create_wall_timer(kShockPeriod, [this] { SendShock(); });
    // Runs only while someone looks.
    live_timer_ = create_wall_timer(kLivePeriod, [this] { SendLive(); });
    live_timer_->cancel();
    restart_timer_ = create_wall_timer(kRestartNoteDelay, [this] {
      restart_timer_->cancel();
      ReportRestart();
    });

    wakeup_ = std::make_shared<Wakeup>(get_node_base_interface()->get_context(), [this] { Drain(); });
    get_node_waitables_interface()->add_waitable(wakeup_, nullptr);
    MakeClient();
    retry_timer_ = create_wall_timer(kRetryCheck, [this] {
      LeaveOuterPort();
      TryConnect();
    });
    TryConnect();
    watch_ = mowbite_watch::Attach(*this);
  }

  ~BridgeNode() override {
    stopping_ = true;
    Locked("shutdown", [&] {
      core_.Stop(WallNow());
      track_.Close();
    });
    try {
      if (client_ && client_->is_connected()) client_->disconnect(2s)->wait_for(3s);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "MQTT disconnect: %s", e.what());
    }
    client_.reset();
    retired_client_.reset();
    get_node_waitables_interface()->remove_waitable(wakeup_, nullptr);
  }

 private:
  // A client for version_; the old one of a fallback is kept until the end, its thread may still be in a callback.
  void MakeClient() {
    if (client_) retired_client_ = std::move(client_);
    const int version = version_.version() == 5 ? MQTTVERSION_5 : MQTTVERSION_3_1_1;
    client_ = std::make_unique<mqtt::async_client>("tcp://" + host_ + ":" + std::to_string(client_port_), client_id_,
                                                   mqtt::create_options(version));
    // The client's thread only queues and wakes the executor; the client is called from the executor alone.
    client_->set_connected_handler(
        [this](const std::string&) { Post({Arrival::kConnected, "", "", false, {}, 0, false}); });
    client_->set_connection_lost_handler(
        [this](const std::string&) { Post({Arrival::kLost, "", "", false, {}, 0, false}); });
    client_->set_message_callback([this](const mqtt::const_message_ptr& m) {
      if (!m) return;
      Arrival arrival{Arrival::kMessage, m->get_topic(), m->get_payload_str(), m->is_retained(), {}, 0, false};
      const mqtt::properties& props = m->get_properties();
      if (props.contains(mqtt::property::RESPONSE_TOPIC)) {
        arrival.route.topic = mqtt::get<std::string>(props, mqtt::property::RESPONSE_TOPIC);
      }
      if (props.contains(mqtt::property::CORRELATION_DATA)) {
        arrival.route.correlation = mqtt::get<std::string>(props, mqtt::property::CORRELATION_DATA);
      }
      Post(std::move(arrival));
    });
  }

  void Post(Arrival arrival) {
    if (inbox_.Post(std::move(arrival))) wakeup_->Wake();
  }

  void Drain() {
    // Told once a minute at most, with the count since.
    inbox_dropped_ += inbox_.TakeDropped();
    const auto now = std::chrono::steady_clock::now();
    if (inbox_dropped_ > 0 && now - dropped_told_ >= std::chrono::minutes(1)) {
      RCLCPP_WARN(get_logger(), "MQTT: %zu message(s) dropped: too big, inbox full or ended by a stop", inbox_dropped_);
      inbox_dropped_ = 0;
      dropped_told_ = now;
    }
    while (const std::optional<Arrival> arrival = inbox_.Next()) {
      Handle(*arrival);
      if (std::chrono::steady_clock::now() - now >= kDrainTurn) {
        wakeup_->Wake();
        return;
      }
    }
  }

  void Handle(const Arrival& a) {
    switch (a.kind) {
      case Arrival::kConnected: OnConnected(); break;
      case Arrival::kLost: OnConnectionLost(); break;
      case Arrival::kConnectFailed: OnConnectFailed(a.code, a.reachable, a.outer_next); break;
      case Arrival::kMessage:
        Locked("MQTT input", [&] {
          core_.OnMqtt(a.topic, a.payload, a.retained, a.route);
          if (a.topic == kAuthStatusTopic) armed_at_outer_ = connected_ && !on_internal_ && core_.login_armed();
        });
        break;
    }
  }

  // Ends a pending connect attempt; the connected handler does the rest after a success, OnConnectFailed after a
  // failure, which also ends the attempt.
  class ConnectWatch : public mqtt::iaction_listener {
   public:
    explicit ConnectWatch(BridgeNode& node) : node_(node) {}
    void on_failure(const mqtt::token& token) override {
      const int code = token.get_return_code();
      // The probes wait here, not in the executor.
      bool reachable = false;
      bool outer_next = false;
      if (node_.on_internal_) {
        // The internal listener refused in its CONNACK, or it is not there at a broker that takes the outer port.
        outer_next = code > 0 || (!TakesTcp(node_.host_, node_.internal_port_) && TakesTcp(node_.host_, node_.port_));
      } else {
        // Only a failure of the client itself can be a broker that dropped the connect.
        reachable = code == MQTTASYNC_FAILURE && TakesTcp(node_.host_, node_.client_port_);
      }
      node_.Post({Arrival::kConnectFailed, "", "", false, {}, code, reachable, outer_next});
    }
    void on_success(const mqtt::token&) override {
      node_.connecting_ = false;
    }

   private:
    BridgeNode& node_;
  };

  void SampleCpu() {
    cpu_use_.Sample();
    if (cpu_use_.percent()) SendSensor(kCpuSensor, *cpu_use_.percent());
  }

  void OnImu(const sensor_msgs::msg::Imu& m) {
    const auto& a = m.linear_acceleration;
    const double now = SteadyNow();
    std::lock_guard<std::mutex> lock(motion_mutex_);
    const std::optional<double> accel = shock_.Add(a.x, a.y, a.z);
    // As the localization takes it: from the orientation of the IMU, else from its gravity.
    std::optional<Eigen::Vector3d> gravity;
    if (m.orientation_covariance[0] >= 0) {
      const auto& q = m.orientation;
      gravity = mowbite_localization::GravityFromOrientation(q.x, q.y, q.z, q.w);
    } else if (accel) {
      gravity = gravity_filter_.Add(now, Eigen::Vector3d(a.x, a.y, a.z));
    }
    std::optional<LiveTilt> tilt;
    if (gravity) {
      const mowbite_localization::Tilt level = mowbite_localization::TiltFromGravity(*gravity, imu_mounting_);
      tilt = LiveTilt{level.roll, level.pitch};
    }
    live_.AddImu(accel, tilt, rclcpp::Time(m.header.stamp).seconds(), now);
  }

  void SendLive() {
    std::vector<LiveMessage> due;
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      const double now = SteadyNow();
      due = live_.Tick(now);
      if (!live_.Active(now)) live_timer_->cancel();
    }
    if (due.empty()) return;
    Locked("live", [&] {
      for (const LiveMessage& m : due) core_.SendLive(m.topic, m.payload);
    });
  }

  // Shown only by a mower whose IMU sends.
  void SendShock() {
    std::optional<double> highest;
    std::optional<double> peak;
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      highest = shock_.Take();
      peak = shock_.peak();
    }
    if (!highest) return;
    if (!shock_shown_) {
      constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
      sensor_info_pub_->publish(OwnSensor(kAccelSensor, kNone, kNone));
      sensor_info_pub_->publish(OwnSensor(kAccelPeakSensor, kNone, kNone));
      shock_shown_ = true;
    }
    SendSensor(kAccelSensor, std::round(*highest * 100) / 100);
    if (peak) SendSensor(kAccelPeakSensor, std::round(*peak * 100) / 100);
  }

  void SendSensor(const char* id, double number) {
    msg::SensorValue value;
    value.sensor_id = id;
    value.value = number;
    sensor_value_pub_->publish(value);
  }

  // A store that cannot be written is told once, and once more when it works again.
  void Written(const char* what, bool ok, bool* failed) {
    if (ok == !*failed) return;
    *failed = !ok;
    if (ok) {
      RCLCPP_INFO(get_logger(), "The %s is written again", what);
    } else {
      RCLCPP_ERROR(get_logger(), "The %s cannot be written (disk full?): entries are missing from it", what);
    }
  }

  template <typename M, typename F>
  void Subscribe(const std::string& topic, const rclcpp::QoS& qos, F handler) {
    subscriptions_.push_back(create_subscription<M>(topic, qos, [this, topic, handler](const M& m) {
      Locked(topic.c_str(), [&] { handler(m); });
    }));
  }

  // As Subscribe, the handler also gets the name of the publisher each message came from.
  template <typename M, typename F>
  void SubscribeFrom(const std::string& topic, const rclcpp::QoS& qos, F handler) {
    subscriptions_.push_back(
        create_subscription<M>(topic, qos, [this, topic, handler](const M& m, const rclcpp::MessageInfo& info) {
          const auto& gid = info.get_rmw_message_info().publisher_gid.data;
          Locked(topic.c_str(), [&] { handler(m, ProviderName(gid)); });
        }));
  }

  // Runs f with the core to itself, then sends what came of it; where names it should the bridge stall. Nothing that
  // arrives ends the process.
  template <typename F>
  void Locked(const char* where, F&& f) {
    if (watch_) watch_->Mark(where);
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      f();
      Flush();
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Bridge: %s failed: %s", where, e.what());
    } catch (...) {
      RCLCPP_WARN(get_logger(), "Bridge: %s failed", where);
    }
  }

  // With mutex_ held.
  void Flush() {
    Outbox out = core_.Take();
    for (const auto& m : out.mqtt) {
      try {
        if (!client_ || !connected_) continue;
        if (m.correlation) {
          mqtt::properties props;
          props.add(mqtt::property(mqtt::property::CORRELATION_DATA, *m.correlation));
          client_->publish(mqtt::message::create(m.topic, m.payload.data(), m.payload.size(), m.qos, m.retain, props));
        } else {
          client_->publish(m.topic, m.payload.data(), m.payload.size(), m.qos, m.retain);
        }
      } catch (const mqtt::exception& e) {
        RCLCPP_DEBUG(get_logger(), "MQTT publish of %s: %s", m.topic.c_str(), e.what());
      }
    }
    for (auto& text : out.actions) {
      std_msgs::msg::String m;
      m.data = std::move(text);
      action_pub_->publish(m);
    }
    for (const auto& t : out.teleop) {
      geometry_msgs::msg::Twist m;
      m.linear.x = t.vx;
      m.angular.z = t.vz;
      teleop_pub_->publish(m);
    }
    for (auto& r : out.requests) {
      msg::RpcRequest m;
      m.method = std::move(r.method);
      m.params = std::move(r.params);
      m.id = std::move(r.id);
      m.client = std::move(r.client);
      m.account = std::move(r.account);
      m.remote = r.remote;
      m.marked = r.latch_count.has_value();
      m.latch_count = r.latch_count.value_or(0);
      request_pub_->publish(m);
    }
    if (out.host_route) {
      std_msgs::msg::String m;
      m.data = std::move(*out.host_route);
      route_pub_->publish(m);
    }
    if (out.app_access) {
      std_msgs::msg::String m;
      m.data = std::move(*out.app_access);
      app_access_pub_->publish(m);
    }
    if (out.app_seen) app_seen_pub_->publish(std_msgs::msg::Empty());
    if (out.host_cellular) {
      std_msgs::msg::String m;
      m.data = std::move(*out.host_cellular);
      cellular_pub_->publish(m);
    }
    if (out.host_updated) {
      std_msgs::msg::Bool m;
      m.data = *out.host_updated;
      host_updated_pub_->publish(m);
    }
    for (auto& event : out.host_events) {
      std_msgs::msg::String m;
      m.data = std::move(event);
      host_event_pub_->publish(m);
    }
    for (auto& client : out.stops) {
      if (!SendStop(client)) waiting_stops_.push_back({std::move(client), 0, std::chrono::steady_clock::now()});
    }
    for (const auto& line : out.logs) {
      if (line.level >= kLogWarn) {
        RCLCPP_WARN(get_logger(), "%s", line.text.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "%s", line.text.c_str());
      }
    }
  }

  // With mutex_ held: false when mowbite_safety does not offer safety/stop.
  bool SendStop(const std::string& client) {
    if (!stop_client_->service_is_ready()) return false;
    auto request = std::make_shared<srv::RemoteStop::Request>();
    request->client = client;
    const auto sent = stop_client_->async_send_request(
        request, [this, client](rclcpp::Client<srv::RemoteStop>::SharedFuture future) {
          const auto& response = future.get();
          Locked("stop answer", [&] {
            const auto open = std::find_if(open_stops_.begin(), open_stops_.end(),
                                           [&](const OpenStop& stop) { return stop.client == client; });
            if (open == open_stops_.end()) return;
            open_stops_.erase(open);
            core_.OnStopAnswer(client, StopAnswer{response->stopped, response->at_rest, response->first,
                                                  response->message},
                               WallNow());
          });
        });
    open_stops_.push_back({client, sent.request_id, std::chrono::steady_clock::now()});
    return true;
  }

  // With mutex_ held: a bridge that started alone finds mowbite_safety only a moment later; a stop waits for it up to
  // kStopWait.
  void SendWaitingStops() {
    const auto now = std::chrono::steady_clock::now();
    while (!waiting_stops_.empty()) {
      const OpenStop& first = waiting_stops_.front();
      if (!SendStop(first.client)) {
        if (now - first.sent <= kStopWait) return;
        core_.OnStopAnswer(first.client, std::nullopt, WallNow());
      }
      waiting_stops_.erase(waiting_stops_.begin());
    }
  }

  // With mutex_ held: stops mowbite_safety left unanswered for kStopWait.
  void ExpireStops() {
    const auto now = std::chrono::steady_clock::now();
    while (!open_stops_.empty() && now - open_stops_.front().sent > kStopWait) {
      stop_client_->remove_pending_request(open_stops_.front().request_id);
      core_.OnStopAnswer(open_stops_.front().client, std::nullopt, WallNow());
      open_stops_.erase(open_stops_.begin());
    }
  }

  // A new attempt kRetrySpacing after the last one while there is no connection.
  void TryConnect() {
    if (stopping_ || connected_ || connecting_) return;
    if (!retry_.Due(std::chrono::steady_clock::now())) return;
    connecting_ = true;
    try {
      // With the key of the login the internal listener; without a key, or after that listener was not there or
      // refused, the outer port as before the login.
      const std::string key = ReadKey();
      on_internal_ = !key.empty() && !internal_failed_;
      const int64_t port = on_internal_ ? internal_port_ : port_;
      if (port != client_port_) {
        client_port_ = port;
        MakeClient();
      }
      mqtt::connect_options options;
      if (on_internal_) {
        options.set_user_name(kInternalUser);
        options.set_password(key);
      }
      if (version_.version() == 5) {
        options.set_mqtt_version(MQTTVERSION_5);
        options.set_clean_start(true);
        mqtt::properties props;
        props.add(mqtt::property(mqtt::property::SESSION_EXPIRY_INTERVAL, 0));
        options.set_properties(props);
      } else {
        options.set_mqtt_version(MQTTVERSION_3_1_1);
        options.set_clean_session(true);
      }
      options.set_will(mqtt::will_options(kBridgeStatusTopic, BridgeStatusText(false), 1, true));
      options.set_keep_alive_interval(30);
      options.set_connect_timeout(4);
      options.set_automatic_reconnect(false);
      client_->connect(options, nullptr, connect_watch_);
    } catch (const std::exception& e) {
      connecting_ = false;
      RCLCPP_DEBUG(get_logger(), "MQTT connect: %s", e.what());
    }
  }

  void OnConnectFailed(int code, bool reachable, bool outer_next) {
    connecting_ = false;
    // The internal listener is not there (a broker before the login) or refused: the outer port next, the internal
    // one again after that. Any other failure tries the internal listener again: behind an armed login the outer
    // port gives the bridge no topic.
    internal_failed_ = on_internal_ && outer_next;
    if (on_internal_) {
      RCLCPP_DEBUG(get_logger(), "MQTT connect to the internal listener failed with %d", code);
      return;
    }
    const auto failure = MqttVersion::Classify(code, reachable);
    if (stopping_ || !version_.OnFailure(failure)) {
      RCLCPP_DEBUG(get_logger(), "MQTT connect failed with %d", code);
      return;
    }
    RCLCPP_WARN(get_logger(), "MQTT: the broker at %s:%ld %s MQTT 5, the bridge uses 3.1.1 until it restarts: answers "
                "go to rpc/response only", host_.c_str(), static_cast<long>(client_port_),
                failure == MqttVersion::Failure::kRefused ? "refused" : "twice dropped the connect of");
    MakeClient();
    retry_.Now();
  }

  void OnConnected() {
    if (stopping_) return;
    version_.OnConnected();
    Locked("connect", [&] {
      connected_ = true;
      for (const auto& topic : BridgeCore::CommandTopics()) {
        try {
          client_->subscribe(topic, 1);
        } catch (const mqtt::exception& e) {
          RCLCPP_WARN(get_logger(), "MQTT subscribe to %s: %s", topic.c_str(), e.what());
        }
      }
      core_.Connected(version_.version());
    });
  }

  void OnConnectionLost() {
    Locked("connection lost", [&] {
      connected_ = false;
      internal_failed_ = false;
      armed_at_outer_ = false;
      core_.ConnectionLost();
    });
  }

  // At the outer port behind an armed login the bridge reads and writes nothing, not even the stop that needs no
  // login: back to the internal listener as soon as it takes connections.
  void LeaveOuterPort() {
    if (!armed_at_outer_ || stopping_ || ReadKey().empty() || !TakesTcp(host_, internal_port_)) return;
    RCLCPP_WARN(get_logger(), "MQTT: the login is armed, from port %ld back to the internal listener",
                static_cast<long>(client_port_));
    try {
      client_->disconnect();
    } catch (const std::exception& e) {
      RCLCPP_DEBUG(get_logger(), "MQTT disconnect: %s", e.what());
    }
    OnConnectionLost();
    retry_.Now();
  }

  void ReportRestart() {
    ReportNote(kRestartNote, RestartWarning);
    ReportNote(kRollbackNote, RollbackWarning);
  }

  void ReportNote(const char* name, std::string (*warning)(std::string_view)) {
    if (const auto text = ReadNote(name)) RCLCPP_WARN(get_logger(), "%s", warning(*text).c_str());
  }

  // The text of a note in data_dir, null without it.
  std::optional<std::string> ReadNote(const char* name) const {
    const std::string path = JoinPath(data_dir_, name);
    if (path.empty()) return std::nullopt;
    std::ifstream in(path);
    if (!in) return std::nullopt;
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
  }

  // The key of the bridge for the internal listener, empty without the login.
  std::string ReadKey() const {
    if (key_file_.empty()) return "";
    std::ifstream in(key_file_);
    std::string key;
    if (!in || !std::getline(in, key) || key.size() > kMaxKeyBytes) return "";
    while (!key.empty() && std::isspace(static_cast<unsigned char>(key.back()))) key.pop_back();
    return key;
  }

  const std::string host_;
  const int64_t port_;
  const std::string client_id_ = RandomClientId();
  const std::string data_dir_;
  const std::string key_file_;
  const int64_t internal_port_;
  // The port of client_: the outer one, or the internal one of the login.
  int64_t client_port_ = port_;
  bool on_internal_ = false;
  bool internal_failed_ = false;
  // The status of the login came in armed over the outer port of this connection.
  bool armed_at_outer_ = false;
  std::mutex mutex_;
  Inbox inbox_;
  // Executor only.
  std::size_t inbox_dropped_ = 0;
  std::chrono::steady_clock::time_point dropped_told_{};
  BridgeCore core_;
  EventLog events_;
  MowTrack track_;
  bool events_failed_ = false;
  bool track_failed_ = false;
  PoseWindow window_;
  std::map<std::string, bool> text_sensors_;

  std::atomic<bool> stopping_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> connecting_{false};
  ConnectRetry retry_{kRetrySpacing};
  MqttVersion version_;
  ConnectWatch connect_watch_{*this};
  std::shared_ptr<Wakeup> wakeup_;
  std::unique_ptr<mqtt::async_client> client_;
  std::unique_ptr<mqtt::async_client> retired_client_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr teleop_pub_;
  rclcpp::Publisher<msg::RpcRequest>::SharedPtr request_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr route_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cellular_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr host_updated_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr host_event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr app_access_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr app_seen_pub_;
  rclcpp::Client<srv::RemoteStop>::SharedPtr stop_client_;
  // Stops sent to safety/stop, oldest first, and those that wait for it to be there, with the time they came.
  struct OpenStop {
    std::string client;
    int64_t request_id;
    std::chrono::steady_clock::time_point sent;
  };
  std::vector<OpenStop> open_stops_;
  std::vector<OpenStop> waiting_stops_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr position_timer_;
  rclcpp::TimerBase::SharedPtr save_timer_;
  rclcpp::TimerBase::SharedPtr providers_timer_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::Publisher<msg::SensorSpec>::SharedPtr sensor_info_pub_;
  rclcpp::Publisher<msg::SensorValue>::SharedPtr sensor_value_pub_;
  rclcpp::TimerBase::SharedPtr cpu_timer_;
  CpuUse cpu_use_;
  // For what the samples of the IMU go into; taken after mutex_, never before it.
  std::mutex motion_mutex_;
  ShockMeter shock_;
  LiveView live_;
  mowbite_localization::Tilt imu_mounting_;
  mowbite_localization::GravityFilter gravity_filter_;
  // m, of hw/capabilities.
  double wheel_distance_ = 0;
  rclcpp::TimerBase::SharedPtr live_timer_;
  bool shock_shown_ = false;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr shock_timer_;
  rclcpp::TimerBase::SharedPtr restart_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_bridge::BridgeNode)
