#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/hardware_capabilities.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/obstacle_action.hpp>
#include <mowbite_msgs/msg/obstacle_image.hpp>
#include <mowbite_msgs/msg/obstacle_status.hpp>
#include <mowbite_msgs/msg/obstacles.hpp>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/sensor_spec.hpp>
#include <mowbite_msgs/msg/sensor_value.hpp>
#include <mowbite_msgs/srv/camera_shot.hpp>
#include <limits>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <stdexcept>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_bridge/rpc_reply.h"
#include "mowbite_hold/file_writer.h"
#include "mowbite_obstacles/emergency_photos.h"
#include "mowbite_obstacles/local_tracker.h"
#include "mowbite_obstacles/obstacle_service.h"
#include "mowbite_obstacles/tracker.h"
#include "mowbite_watch/attach.h"

namespace mowbite_obstacles {

namespace {

constexpr auto kStatusPeriod = std::chrono::milliseconds(100);
constexpr auto kSlowPeriod = std::chrono::seconds(1);
// Questions to hw/camera_shot older than this leave the client; EmergencyConfig::answer_wait drops their answers.
constexpr auto kShotWait = std::chrono::seconds(3);
// Events kept while the bridge is not there yet.
constexpr size_t kMaxPendingEvents = 32;
// Above these the mower moves (m/s, rad/s); it moved lately while that is less than kMovedLatelyS ago.
constexpr double kStillSpeed = 0.02;
constexpr double kStillTurnRate = 0.05;
constexpr double kMovedLatelyS = 60.0;
constexpr char kSightSensor[] = "os_obstacle_sight";
// The folder of the photos of emergencies in data_dir; data_store.py keeps it out of backups by this name.
constexpr char kEmergencyFolder[] = "emergency_photos";

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

double Seconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

using mowbite_bridge::Dump;

static_assert(kMaxUnplaced == mowbite_msgs::msg::Obstacles::UNPLACED_MAX);

Frame ToFrame(const mowbite_msgs::msg::Obstacles& msg) {
  Frame frame;
  frame.source = msg.source;
  frame.stamp = Seconds(msg.header.stamp);
  frame.sight = msg.sight;
  frame.reason = msg.reason;
  frame.view = {msg.view_x, msg.view_y, msg.view_angle_left, msg.view_angle_right, msg.view_range_min,
                msg.view_range_max, msg.shape_range_max};
  for (const auto& obstacle : msg.obstacles) {
    Find find;
    // A kind the tracker does not know counts as a person, the most careful.
    if (!ParseKind(obstacle.kind, &find.kind)) find.kind = Kind::kPerson;
    find.class_name = obstacle.class_name;
    find.score = obstacle.score;
    find.x = obstacle.x;
    find.y = obstacle.y;
    find.radius = obstacle.radius;
    find.height = obstacle.height;
    find.cov_xx = obstacle.cov_xx;
    find.cov_xy = obstacle.cov_xy;
    find.cov_yy = obstacle.cov_yy;
    find.box_x = obstacle.box_x;
    find.box_y = obstacle.box_y;
    find.box_w = obstacle.box_w;
    find.box_h = obstacle.box_h;
    find.cut_bottom = obstacle.cut_bottom;
    frame.finds.push_back(find);
  }
  for (const auto& unplaced : msg.unplaced) {
    Bearing bearing;
    // As with a find: a kind the tracker does not know counts as a person.
    if (!ParseKind(unplaced.kind, &bearing.kind)) bearing.kind = Kind::kPerson;
    bearing.angle_left = unplaced.angle_left;
    bearing.angle_right = unplaced.angle_right;
    frame.unplaced.push_back(bearing);
  }
  frame.person = msg.person;
  return frame;
}

uint8_t ZoneOf(Zone zone) {
  switch (zone) {
    case Zone::kStop:
      return mowbite_msgs::msg::ObstacleTrack::ZONE_STOP;
    case Zone::kSlow:
      return mowbite_msgs::msg::ObstacleTrack::ZONE_SLOW;
    case Zone::kNone:
      break;
  }
  return mowbite_msgs::msg::ObstacleTrack::ZONE_NONE;
}

}  // namespace

// The obstacles the sensors of the platform report on hw/obstacles: tracks in the map with the sight of each sensor
// and the zones ahead on obstacles/status, and the list with photos for the app (vision.obstacles.*) where the
// platform has such a sensor. While the localization does not know the heading, what lies around the mower goes out on
// obstacles/local_status instead, for the alignment and the way off a station by the wheels. The logic holds the mower
// by the two; nothing here drives it.
class ObstaclesNode : public rclcpp::Node {
 public:
  explicit ObstaclesNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_obstacles", mowbite_component::StartupOnly(options)),
        config_(ReadConfig()),
        tracker_(config_),
        local_(config_) {
    const std::string data_dir = declare_parameter("data_dir", std::string());
    ServiceConfig service;
    if (!data_dir.empty()) service.dir = (std::filesystem::path(data_dir) / "obstacles").string();
    service.limits.entries = static_cast<size_t>(
        std::max<int64_t>(1, declare_parameter("list_entries", static_cast<int64_t>(service.limits.entries))));
    service.limits.bytes = static_cast<int64_t>(
        declare_parameter("list_max_mb", static_cast<double>(service.limits.bytes) / (1024.0 * 1024.0)) * 1024.0 *
        1024.0);
    service.limits.days = declare_parameter("list_days", service.limits.days);
    // The disk never holds up the status: files are written and removed in a thread of their own.
    writer_ = std::make_unique<mowbite_hold::FileWriter>(
        ObstacleService::DiskWork, [this](const mowbite_hold::FileWriter::Done& done) {
          const std::lock_guard<std::mutex> lock(done_mutex_);
          done_.push_back(done);
        });
    service_ = std::make_unique<ObstacleService>(
        service, [this](const std::string& text) { RCLCPP_WARN(get_logger(), "%s", text.c_str()); },
        [this](const std::string& path, std::string bytes) { writer_->Submit(path, std::move(bytes)); });
    service_->Load(Now());
    EmergencyConfig emergency;
    if (!data_dir.empty()) emergency.dir = (std::filesystem::path(data_dir) / kEmergencyFolder).string();
    emergency_writer_ = std::make_unique<mowbite_hold::FileWriter>(
        EmergencyPhotos::DiskWork,
        [this](const mowbite_hold::FileWriter::Done& done) {
          const std::lock_guard<std::mutex> lock(done_mutex_);
          done_.push_back(done);
        },
        false);
    emergency_ = std::make_unique<EmergencyPhotos>(
        emergency, [this](const std::string& text) { RCLCPP_WARN(get_logger(), "%s", text.c_str()); },
        [this](const std::string& path, std::string bytes) { emergency_writer_->Submit(path, std::move(bytes)); },
        [this](const std::string& source, double stamp) { return service_->FreeOfPeople(source, stamp); });
    emergency_->Load(Now());

    status_pub_ = create_publisher<mowbite_msgs::msg::ObstacleStatus>("obstacles/status", 10);
    local_pub_ = create_publisher<mowbite_msgs::msg::ObstacleStatus>("obstacles/local_status", 10);
    photos_pub_ = create_publisher<std_msgs::msg::Bool>("obstacles/photos_wanted", LatchedQos(1));
    people_pub_ = create_publisher<std_msgs::msg::Bool>("obstacles/photos_people", LatchedQos(1));
    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);
    FollowImages();
    capabilities_sub_ = create_subscription<mowbite_msgs::msg::HardwareCapabilities>(
        "hw/capabilities", LatchedQos(1),
        [this](const mowbite_msgs::msg::HardwareCapabilities& msg) {
          service_->SetModeMax(msg.obstacle_mode_max);
          service_->SetSensitivities(msg.obstacle_sensitivities);
          OnCapabilities(msg.obstacle_sources, msg.obstacle_watch_sources);
          OnCameraShots(msg.camera_shots);
        });
    action_sub_ = create_subscription<mowbite_msgs::msg::ObstacleAction>(
        "obstacles/action", 10, [this](const mowbite_msgs::msg::ObstacleAction& msg) {
          service_->OnAction(msg.track_id, msg.action, msg.keep_out_r, msg.left_out, msg.area_id, msg.area_name);
        });
    pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
        "localization/pose", 10, [this](const mowbite_msgs::msg::RobotPose& msg) {
          emergency_->OnSpeed(Seconds(msg.header.stamp), msg.speed);
          // Without its heading a pose would put the finds anywhere: frames then have no pose.
          if (msg.heading_valid) {
            tracker_.OnPose(
                {Seconds(msg.header.stamp), msg.x, msg.y, msg.heading, msg.position_accuracy, msg.heading_accuracy},
                Steady());
          }
          FrameResult taken;
          taken.confirmed = local_.OnHeading(msg.heading_valid, tracker_);
          if (!taken.confirmed.empty()) service_->OnFrame(tracker_, taken, Now());
        });
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", 10, [this](const nav_msgs::msg::Odometry& m) {
      local_.OnMotion(Seconds(m.header.stamp), m.twist.twist.linear.x, m.twist.twist.angular.z, Steady());
      if (std::abs(m.twist.twist.linear.x) > kStillSpeed || std::abs(m.twist.twist.angular.z) > kStillTurnRate) {
        moved_at_ = Steady();
      }
    });
    params_sub_ = create_subscription<std_msgs::msg::String>(
        "bridge/params", LatchedQos(50), [this](const std_msgs::msg::String& msg) { OnParams(msg.data); });
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](const mowbite_msgs::msg::RobotState& msg) {
          service_->OnRobotState(msg.current_state, msg.job_id);
          Publish();
        });
    status_timer_ = create_wall_timer(kStatusPeriod, [this] { OnStatus(); });
    slow_timer_ = create_wall_timer(kSlowPeriod, [this] { OnSlow(); });
    watch_ = mowbite_watch::Attach(*this);
  }

  ~ObstaclesNode() override {
    service_->Flush();
    emergency_->Flush();
    // Write what is queued; their reports come to nothing from here on.
    writer_.reset();
    emergency_writer_.reset();
  }

 private:
  TrackerConfig ReadConfig() {
    TrackerConfig c;
    c.min_score_person = declare_parameter("min_score_person", c.min_score_person);
    c.min_score_animal = declare_parameter("min_score_animal", c.min_score_animal);
    c.min_score_object = declare_parameter("min_score_object", c.min_score_object);
    c.confirm_hits = static_cast<int>(declare_parameter("confirm_hits", static_cast<int64_t>(c.confirm_hits)));
    c.confirm_frames = static_cast<int>(declare_parameter("confirm_frames", static_cast<int64_t>(c.confirm_frames)));
    c.match_distance = declare_parameter("match_distance", c.match_distance);
    c.match_max = declare_parameter("match_max", c.match_max);
    c.living_speed = declare_parameter("living_speed", c.living_speed);
    c.object_speed = declare_parameter("object_speed", c.object_speed);
    c.free_seen = declare_parameter("free_seen", c.free_seen);
    c.track_timeout = declare_parameter("track_timeout", c.track_timeout);
    c.passed_timeout = declare_parameter("passed_timeout", c.passed_timeout);
    c.candidate_timeout = declare_parameter("candidate_timeout", c.candidate_timeout);
    c.pose_gap = declare_parameter("pose_gap", c.pose_gap);
    c.stale = declare_parameter("stale", c.stale);
    c.watch_stale = mowbite_msgs::msg::Obstacles::WATCH_STALE_S;
    c.stop_living_ahead = declare_parameter("stop_living_ahead", c.stop_living_ahead);
    c.stop_living_margin = declare_parameter("stop_living_margin", c.stop_living_margin);
    c.stop_living_around = declare_parameter("stop_living_around", c.stop_living_around);
    c.stop_object_ahead = declare_parameter("stop_object_ahead", c.stop_object_ahead);
    c.stop_object_margin = declare_parameter("stop_object_margin", c.stop_object_margin);
    c.slow_ahead = declare_parameter("slow_ahead", c.slow_ahead);
    c.zone_sigma = declare_parameter("zone_sigma", c.zone_sigma);
    c.view_margin = declare_parameter("view_margin", c.view_margin);
    c.zone_release = declare_parameter("zone_release", c.zone_release);
    c.unknown_stops = declare_parameter("unknown_stops", c.unknown_stops);
    if (const std::string problem = c.Problem(); !problem.empty()) throw std::runtime_error(problem);
    return c;
  }

  // The time of day for the list and its events; the tracker counts ages on Steady().
  double Now() { return now().seconds(); }
  double Steady() { return steady_clock_.now().seconds(); }

  void OnCapabilities(const std::vector<std::string>& sources, const std::vector<std::string>& watch) {
    if (sources == tracker_.sources() && watch == tracker_.watch_sources()) return;
    tracker_.SetSources(sources, watch);
    local_.SetSources(sources, watch);
    if ((!sources.empty() || !watch.empty()) && !obstacles_sub_) {
      RCLCPP_INFO(get_logger(), "Obstacle sensors: %zu", sources.size());
      obstacles_sub_ = create_subscription<mowbite_msgs::msg::Obstacles>(
          "hw/obstacles", 10, [this](const mowbite_msgs::msg::Obstacles& msg) { OnObstacles(msg); });
      StartRpc();
      StartSensor();
    }
    FollowImages();
  }

  // os_obstacle_sight from the first obstacle sensor on, its value every second.
  void StartSensor() {
    sensor_info_pub_ = create_publisher<mowbite_msgs::msg::SensorSpec>("bridge/sensor_info", LatchedQos(10));
    sensor_value_pub_ = create_publisher<mowbite_msgs::msg::SensorValue>("bridge/sensor_value", 10);
    const double none = std::numeric_limits<double>::quiet_NaN();
    mowbite_msgs::msg::SensorSpec spec;
    spec.id = kSightSensor;
    spec.name = mowbite_api::FindSensor(kSightSensor)->name;
    spec.kind = mowbite_msgs::msg::SensorSpec::KIND_TEXT;
    spec.meaning = mowbite_msgs::msg::SensorSpec::MEANING_UNKNOWN;
    spec.min = none;
    spec.max = none;
    spec.critical_low = none;
    spec.critical_high = none;
    sensor_info_pub_->publish(spec);
    PublishSight();
  }

  void PublishSight() {
    if (!sensor_value_pub_) return;
    mowbite_msgs::msg::SensorValue value;
    value.sensor_id = kSightSensor;
    value.text = service_->SightText();
    sensor_value_pub_->publish(value);
  }

  // The methods are offered from the first obstacle sensor or camera_shots on.
  void StartRpc() {
    if (!methods_pub_) {
      methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
      response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
      error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
      request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
          "bridge/rpc/request", 100, [this](const mowbite_msgs::msg::RpcRequest& msg) { OnRequest(msg); });
    }
    PublishMethods();
  }

  // vision.obstacles.* with an obstacle sensor, emergency.image with camera_shots.
  void PublishMethods() {
    mowbite_msgs::msg::RpcMethods methods;
    methods.node_id = "mowbite_obstacles";
    if (!tracker_.sources().empty() || !tracker_.watch_sources().empty()) methods.methods = ObstacleService::Methods();
    if (emergency_->Offered()) {
      for (const std::string& method : EmergencyPhotos::Methods()) methods.methods.push_back(method);
    }
    methods_pub_->publish(methods);
  }

  // hw/camera_shot and the events it is asked on, while the platform offers it.
  void OnCameraShots(bool offered) {
    if (offered == emergency_->Offered()) return;
    emergency_->SetOffered(offered);
    if (offered) {
      RCLCPP_INFO(get_logger(), "Photos of emergencies from hw/camera_shot");
      shot_client_ = create_client<mowbite_msgs::srv::CameraShot>("hw/camera_shot");
      events_sub_ = create_subscription<mowbite_msgs::msg::MqttPublish>(
          "bridge/publish", 100, [this](const mowbite_msgs::msg::MqttPublish& msg) { OnPublished(msg); });
    } else {
      events_sub_.reset();
      shot_client_.reset();
    }
    StartRpc();
  }

  // Only the start of an emergency is read whole, the rest of bridge/publish passes by.
  void OnPublished(const mowbite_msgs::msg::MqttPublish& msg) {
    if (msg.topic != "events/json" || msg.payload.find("\"type\":\"EMERGENCY\"") == std::string::npos) return;
    // A photo never takes the container and the logic in it down.
    try {
      const Json event = Json::parse(msg.payload, nullptr, false);
      if (const auto ask = emergency_->OnEvent(event, Now())) Ask(*ask);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "No photo of an emergency: %s", e.what());
    }
  }

  // Never waits: the answer comes in its own callback, a question without one goes after answer_wait (Tick).
  void Ask(const ShotAsk& ask) {
    if (!shot_client_ || !shot_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "No photo of the emergency %s: hw/camera_shot is not there", ask.emergency_id.c_str());
      return;
    }
    auto request = std::make_shared<mowbite_msgs::srv::CameraShot::Request>();
    request->before = rclcpp::Time(static_cast<int64_t>(ask.before * 1e9), get_clock()->get_clock_type());
    request->direction = ask.direction;
    shot_client_->async_send_request(
        request, [this, serial = ask.serial](rclcpp::Client<mowbite_msgs::srv::CameraShot>::SharedFuture future) {
          try {
            const auto& r = *future.get();
            ShotAnswer answer{r.ok,  r.reason, r.source, Seconds(r.stamp), static_cast<int>(r.width),
                              static_cast<int>(r.height), std::string(r.jpeg.begin(), r.jpeg.end())};
            if (const auto again = emergency_->OnAnswer(serial, answer, Now())) Ask(*again);
          } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "No photo of an emergency: %s", e.what());
          }
          Publish();
        });
  }

  void OnParams(const std::string& text) {
    const Json value = Json::parse(text, nullptr, false);
    if (!value.is_object() || !value.contains("params") || !value["params"].is_object()) return;
    const std::string node = value.value("node", "");
    const Json& params = value["params"];
    const auto number = [&params](const char* name) -> std::optional<double> {
      const auto it = params.find(name);
      if (it == params.end() || !it->is_number()) return std::nullopt;
      return it->get<double>();
    };
    if (node == mowbite_api::kSettingsNode) {
      if (const auto mode = number("obstacle_mode")) service_->SetMode(static_cast<int>(*mode));
      if (const auto level = number("obstacle_sensitivity")) service_->SetSensitivity(static_cast<int>(*level));
      if (const auto photos = number("obstacle_photos")) service_->SetPhotos(*photos != 0.0);
      if (const auto people = number("obstacle_photos_people")) service_->SetPhotosPeople(*people != 0.0);
      if (const auto photos = number("emergency_photos")) emergency_->SetEnabled(*photos != 0.0);
      FollowImages();
    } else if (node == "/mowbite_geometry") {
      const auto front = number("robot_front"), rear = number("robot_rear"), width = number("robot_width");
      if (front && rear && width) {
        const Body body{*front, *rear, 0.5 * *width};
        tracker_.SetBody(body);
        local_.SetBody(body);
      }
    }
  }

  // Images are wanted, and taken, only while there is a sensor and the service wants them, so none reach this process
  // otherwise.
  void FollowImages() {
    const bool wanted = service_->PhotosWanted() && !tracker_.sources().empty();
    // Before the photos: a sensor that hears wanted first holds back images with persons.
    const bool people = service_->PhotosPeople();
    if (!photos_people_ || *photos_people_ != people) {
      photos_people_ = people;
      std_msgs::msg::Bool msg;
      msg.data = people;
      people_pub_->publish(msg);
    }
    if (!photos_wanted_ || *photos_wanted_ != wanted) {
      photos_wanted_ = wanted;
      std_msgs::msg::Bool msg;
      msg.data = wanted;
      photos_pub_->publish(msg);
    }
    if (!wanted) {
      images_sub_.reset();
      return;
    }
    if (images_sub_) return;
    images_sub_ = create_subscription<mowbite_msgs::msg::ObstacleImage>(
        "hw/obstacle_images", 2, [this](const mowbite_msgs::msg::ObstacleImage& msg) {
          service_->OnImage(tracker_,
                            {msg.source, Seconds(msg.header.stamp), static_cast<int>(msg.width),
                             static_cast<int>(msg.height), std::string(msg.jpeg.begin(), msg.jpeg.end())});
          Publish();
        });
  }

  void OnObstacles(const mowbite_msgs::msg::Obstacles& msg) {
    const Frame frame = ToFrame(msg);
    service_->OnSensorFrame(frame);
    emergency_->TryHeld(Now());
    const double now = Steady();
    local_.OnFrame(frame, now);
    const FrameResult result = tracker_.OnFrame(frame, now);
    if (result.no_pose) {
      no_pose_++;
      // A mower that stands indoors has no pose for hours and misses nothing.
      if (moved_at_ && now - *moved_at_ < kMovedLatelyS) {
        RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000, "Frames of %s without a pose (%llu left out so far)",
                             msg.source.c_str(), static_cast<unsigned long long>(no_pose_));
      }
    }
    if (result.late) {
      late_++;
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000, "Frames of %s came late (%llu left out so far)",
                           msg.source.c_str(), static_cast<unsigned long long>(late_));
    }
    if (result.unreadable) {
      unreadable_++;
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000,
                           "Frames of %s with numbers that cannot be read (%llu left out so far)", msg.source.c_str(),
                           static_cast<unsigned long long>(unreadable_));
    }
    service_->OnFrame(tracker_, result, Now());
    service_->OnEnded(result.ended);
    Publish();
  }

  // What the writer ended since the last status, in the thread of the node.
  void TakeWritten() {
    std::vector<mowbite_hold::FileWriter::Done> done;
    {
      const std::lock_guard<std::mutex> lock(done_mutex_);
      done.swap(done_);
    }
    for (const auto& file : done) {
      if (!emergency_->OnDisk(file.path, file.ok, file.error)) service_->OnDisk(file.path, file.ok, file.error);
    }
    if (!done.empty()) Publish();
  }

  void OnStatus() {
    TakeWritten();
    const double now = Steady();
    service_->OnEnded(tracker_.Tick(now));
    const Status status = tracker_.StatusAt(now);
    service_->SetSight(status.sight, status.reason, status.source, Now());
    for (const TrackView& view : status.tracks) {
      if (view.in_way) service_->OnInWay(view.track->id);
    }
    status_pub_->publish(ToMessage(status, "map", now));
    if (const auto local = local_.StatusAt(now)) local_pub_->publish(ToMessage(*local, "local", now));
  }

  mowbite_msgs::msg::ObstacleStatus ToMessage(const Status& status, const char* frame_id, double now) {
    mowbite_msgs::msg::ObstacleStatus msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = frame_id;
    msg.sight = status.sight;
    msg.reason = status.reason;
    msg.source = status.source;
    msg.watch_sight = status.watch_sight;
    msg.watch_reason = status.watch_reason;
    msg.watch_source = status.watch_source;
    msg.stop = status.stop;
    msg.stop_id = status.stop_id;
    msg.stop_kind = status.stop ? KindName(status.stop_kind) : "";
    msg.slow = status.slow;
    for (const TrackView& view : status.tracks) {
      const Track& track = *view.track;
      mowbite_msgs::msg::ObstacleTrack out;
      out.id = track.id;
      out.kind = KindName(track.kind);
      out.class_name = track.class_name;
      out.score = static_cast<float>(track.score);
      out.x = track.x;
      out.y = track.y;
      out.radius = static_cast<float>(track.radius);
      out.sigma = static_cast<float>(view.sigma);
      out.confirmed = track.confirmed;
      out.in_view = view.in_view;
      out.age = static_cast<float>(now - track.seen_at);
      out.ahead = static_cast<float>(view.ahead);
      out.aside = static_cast<float>(view.aside);
      out.behind = static_cast<float>(view.behind);
      out.zone = ZoneOf(view.zone);
      out.zone_behind = ZoneOf(view.zone_behind);
      msg.tracks.push_back(out);
    }
    return msg;
  }

  void OnSlow() {
    service_->Tick(Now());
    emergency_->Tick(Now());
    // Questions without an answer leave the client as well.
    if (shot_client_) {
      shot_client_->prune_requests_older_than(std::chrono::system_clock::now() - kShotWait);
    }
    Publish();
    PublishSight();
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    const auto& methods = ObstacleService::Methods();
    const auto& emergency = EmergencyPhotos::Methods();
    const bool photo = std::find(emergency.begin(), emergency.end(), request.method) != emergency.end();
    if (!photo && std::find(methods.begin(), methods.end(), request.method) == methods.end()) return;
    Json params = Json::object();
    if (!request.params.empty()) params = Json::parse(request.params, nullptr, false);
    const RpcOutcome outcome =
        params.is_discarded()
            ? mowbite_bridge::InvalidParams("The parameters are not valid JSON")
            : photo ? emergency_->Call(request.method, params) : service_->Call(request.method, params);
    if (!outcome.ok) RCLCPP_INFO(get_logger(), "%s refused: %s", request.method.c_str(), outcome.message.c_str());
    mowbite_bridge::PublishOutcome(request.id, outcome, *response_pub_, *error_pub_);
    Publish();
  }

  // Events for events/json, kept while the bridge is not there yet.
  void Publish() {
    const auto keep = [this](std::vector<std::pair<std::string, Json>> events) {
      for (auto& [type, details] : events) {
        if (pending_events_.size() >= kMaxPendingEvents) pending_events_.erase(pending_events_.begin());
        pending_events_.push_back(mowbite_bridge::BuildEvent(type, details, Now()));
      }
    };
    keep(service_->TakeEvents());
    keep(emergency_->TakeEvents());
    if (pending_events_.empty() || publish_pub_->get_subscription_count() == 0) return;
    for (const Json& event : pending_events_) {
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = "events/json";
      msg.payload = Dump(event);
      publish_pub_->publish(msg);
    }
    pending_events_.clear();
  }

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  const TrackerConfig config_;
  Tracker tracker_;
  LocalTracker local_;
  // When the odometry last showed a motion.
  std::optional<double> moved_at_;
  // Frames left out since the start, for the log.
  uint64_t no_pose_ = 0;
  uint64_t unreadable_ = 0;
  uint64_t late_ = 0;
  std::mutex done_mutex_;
  std::vector<mowbite_hold::FileWriter::Done> done_;
  std::unique_ptr<mowbite_hold::FileWriter> writer_;
  std::unique_ptr<ObstacleService> service_;
  std::unique_ptr<mowbite_hold::FileWriter> emergency_writer_;
  std::unique_ptr<EmergencyPhotos> emergency_;
  std::optional<bool> photos_wanted_;
  std::optional<bool> photos_people_;
  std::vector<Json> pending_events_;

  rclcpp::Publisher<mowbite_msgs::msg::ObstacleStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::ObstacleStatus>::SharedPtr local_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr photos_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr people_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr error_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorSpec>::SharedPtr sensor_info_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorValue>::SharedPtr sensor_value_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareCapabilities>::SharedPtr capabilities_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ObstacleAction>::SharedPtr action_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr params_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::Obstacles>::SharedPtr obstacles_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ObstacleImage>::SharedPtr images_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MqttPublish>::SharedPtr events_sub_;
  rclcpp::Client<mowbite_msgs::srv::CameraShot>::SharedPtr shot_client_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr slow_timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_obstacles

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_obstacles::ObstaclesNode)
