#include "tron_vision/stereo_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <utility>

#include <mowbite_msgs/blade.hpp>

#include "mowbite_serial/serial_port.h"
#include "tron_vision/encoder_library.h"
#include "tron_vision/marked_encoder.h"

namespace tron_vision {

namespace {

const char kStateSensor[] = "stereo_state";
constexpr char kRecordDir[] = "/run/mowbite-os/stereo-record";
const char kFpsSensor[] = "stereo_fps";
const char kObstaclesSensor[] = "stereo_obstacles";
// Loading the model takes at most this long.
constexpr double kLoadLimit = 20.0;
constexpr double kReportPeriod = 1.0;
// How often the standby is repeated while it lasts.
constexpr double kStandbyPeriod = 1.0;
// Silence of the loop thread or of the ROS thread that ends the process.
constexpr double kWatchLimit = 2.0;
constexpr auto kFailedWait = std::chrono::milliseconds(200);
constexpr double kListenRetryS = 5.0;
constexpr double kMovedLatelyS = 60.0;
// Values of the parameter model: the vendor's model of the files, the own one with its values under own., the vendor's
// with the own one beside it, which only reports, or both, where persons and animals of either are obstacles.
constexpr char kVendor[] = "vendor";
constexpr char kOwn[] = "own";
constexpr char kShadow[] = "shadow";
constexpr char kBoth[] = "both";
constexpr int64_t kMaxShadowPhotoMb = 200;

std::string StateText(const StereoStatus& status) {
  std::string text = StateName(status.state);
  if (!status.detail.empty()) text += ": " + status.detail;
  return text;
}

std::string Joined(const std::string& a, const std::string& b) {
  return a.empty() ? b : a + ", " + b;
}

// The model of the obstacles with its classes and scores under `prefix`: none for the vendor's, own. for the own one.
void ReadModel(rclcpp::Node& node, const std::string& prefix, ObstacleConfig& config) {
  config.model_path = node.declare_parameter(prefix + "model_path", config.model_path);
  config.labels_path = node.declare_parameter(prefix + "labels_path", config.labels_path);
  config.swap_rb = node.declare_parameter(prefix + "swap_rb", config.swap_rb);
  config.decode.score_threshold = static_cast<float>(
      node.declare_parameter(prefix + "score_threshold", static_cast<double>(config.decode.score_threshold)));
  for (size_t i = 0; i < kSensitivityNames.size(); ++i) {
    config.object_score[i] =
        node.declare_parameter(prefix + "object_score." + kSensitivityNames[i], config.object_score[i]);
  }
  config.kinds = ReadClassKinds(node, prefix);
  for (const std::string& entry : node.declare_parameter(prefix + "known_heights", std::vector<std::string>{})) {
    const size_t eq = entry.find('=');
    char* end = nullptr;
    const double height = eq == std::string::npos ? 0.0 : std::strtod(entry.c_str() + eq + 1, &end);
    if (eq == std::string::npos || eq == 0 || end == nullptr || *end != '\0' || !(height > 0.0 && height < 3.0)) {
      config.not_set_up = Joined(config.not_set_up, prefix + "known_heights needs class=metres, not " + entry);
    } else {
      config.known_height[entry.substr(0, eq)] = height;
    }
  }
}

// The own model beside the vendor's: its model, classes and score_threshold under own., its NPU core and the limit of
// its photos (MB, 0 off) under shadow. Where it counts, photos and lines on what the two see differently only with a
// limit in the files.
void ReadShadow(rclcpp::Node& node, bool counts, ShadowConfig& shadow) {
  ObstacleConfig own;
  ReadModel(node, std::string(kOwn) + ".", own);
  shadow.model_path = own.model_path;
  shadow.labels_path = own.labels_path;
  shadow.swap_rb = own.swap_rb;
  shadow.decode = own.decode;
  shadow.kinds = own.kinds;
  shadow.npu_core =
      static_cast<int>(node.declare_parameter("shadow.npu_core", static_cast<int64_t>(shadow.npu_core)));
  const int64_t photo_mb = node.declare_parameter("shadow.photo_max_mb", int64_t{counts ? 0 : 50});
  if (photo_mb < 0 || photo_mb > kMaxShadowPhotoMb) {
    RCLCPP_WARN(node.get_logger(), "No photos of the own model: shadow.photo_max_mb is not within 0..%ld",
                static_cast<long>(kMaxShadowPhotoMb));
  } else {
    shadow.photos.max_bytes = static_cast<size_t>(photo_mb) << 20;
  }
  shadow.counts = counts;
  shadow.tell = !counts || shadow.photos.max_bytes > 0;
  if (shadow.model_path.empty()) RCLCPP_WARN(node.get_logger(), "No own model beside the vendor's: no own.model_path");
}

// The parameters of the obstacles; what is missing goes to not_set_up.
void ReadObstacleConfig(rclcpp::Node& node, ObstacleConfig& config) {
  config.library_path = node.declare_parameter("library_path", config.library_path);
  config.npu_core = static_cast<int>(node.declare_parameter("npu_core", static_cast<int64_t>(config.npu_core)));
  const std::string model = node.declare_parameter("model", std::string(kVendor));
  if (model != kVendor && model != kOwn && model != kShadow && model != kBoth) {
    RCLCPP_WARN(node.get_logger(), "model %s is neither %s, %s, %s nor %s: the obstacles take the vendor's",
                model.c_str(), kVendor, kOwn, kShadow, kBoth);
  }
  ReadModel(node, model == kOwn ? std::string(kOwn) + "." : "", config);
  if (model == kShadow || model == kBoth) ReadShadow(node, model == kBoth, config.shadow);
  config.find_shapes = node.declare_parameter("find_shapes", config.find_shapes);
  config.shape.min_height = node.declare_parameter("shape_min_height", config.shape.min_height);
  config.rate = node.declare_parameter("obstacle_rate", config.rate);
  config.range_max = node.declare_parameter("range_max", config.range_max);
  config.calibration_path = node.declare_parameter("calibration_path", config.calibration_path);
  config.factory_calibration_path =
      node.declare_parameter("factory_calibration_path", config.factory_calibration_path);
  config.wheel_radius = node.declare_parameter("wheel_radius", 0.0);
  if (!(config.wheel_radius > 0.0 && config.wheel_radius < 0.5)) {
    config.not_set_up = Joined(config.not_set_up, "no wheel_radius");
  }
  // x, y, z (m) and yaw, pitch, roll (rad) of the left eye in base_link.
  const std::vector<double> mount = node.declare_parameter("mount", std::vector<double>{});
  bool finite = true;
  for (const double v : mount) finite = finite && std::isfinite(v);
  if (mount.size() == 6 && finite) {
    config.mount = {mount[0], mount[1], mount[2], mount[5], mount[4], mount[3]};
    config.have_mount = true;
  } else {
    config.not_set_up = Joined(config.not_set_up, mount.empty() ? "no camera mount" : "mount needs 6 numbers");
  }
}

}  // namespace

Availability StereoAvailability(StereoState state) {
  using mowbite_msgs::msg::Camera;
  switch (state) {
    case StereoState::kReady:
    case StereoState::kStreaming:
    // A viewer wakes it.
    case StereoState::kStandby: return {true, ""};
    case StereoState::kPausedBlade: return {false, Camera::REASON_BLADE_RUNNING};
    case StereoState::kPausedDriver: return {false, Camera::REASON_DRIVER_MISSING};
    case StereoState::kWaitingIdle:
    case StereoState::kSelftest: return {false, Camera::REASON_SELF_TEST};
    case StereoState::kWaitingSetup:
    case StereoState::kNotConfigured:
    case StereoState::kEncoderMissing: return {false, Camera::REASON_NOT_SET_UP};
    case StereoState::kLocked: return {false, Camera::REASON_LOCKED_AFTER_CRASH};
    case StereoState::kPausedHot: return {false, Camera::REASON_TOO_HOT};
    case StereoState::kOff:
    case StereoState::kNoFrames:
    case StereoState::kStalled:
    case StereoState::kEncoderError:
    case StereoState::kFailed: break;
  }
  return {false, Camera::REASON_NO_SIGNAL};
}

StereoNode::StereoNode(const rclcpp::NodeOptions& options, const StereoNodeSeams& seams)
    : rclcpp::Node("tron_stereo", options) {
  StereoConfig config;
  config.camera_id = declare_parameter("camera_id", config.camera_id);
  camera_id_ = config.camera_id;
  config.obstacles = declare_parameter("obstacles", config.obstacles);
  config.marker_dir = declare_parameter("crash_dir", config.marker_dir);
  config.max_rss_bytes =
      static_cast<size_t>(declare_parameter("max_rss_mb", static_cast<int64_t>(config.max_rss_bytes >> 20))) << 20;
  config.encoder.bitrate_bps =
      static_cast<int>(declare_parameter("bitrate_kbps", config.encoder.bitrate_bps / 1000)) * 1000;
  config.temp_file = FindThermalZone("/sys/class/thermal", "soc-thermal");
  if (config.temp_file.empty()) RCLCPP_WARN(get_logger(), "No soc-thermal zone: no pause when hot");
  // The platform decides it; the self-test waits for a standing mower with the blade off either way.
  config.stream_while_mowing = declare_parameter("stream_while_mowing", config.stream_while_mowing);
  if (config.stream_while_mowing) RCLCPP_WARN(get_logger(), "stream_while_mowing: the stream runs next to the blade");
  const std::string library = declare_parameter("encoder_library", DefaultEncoderLibrary());
  ReadRecordLimits(*this, kRecordDir, config.record);
  // A wrong value, also one of the wrong type, leaves the wish off and the camera goes on.
  const rclcpp::ParameterValue wish = AnyType(*this, "gain_wish_file", rclcpp::ParameterValue(std::string()));
  if (wish.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
    RCLCPP_WARN(get_logger(), "No gain wish: gain_wish_file is not a string");
  } else if (const std::string& file = wish.get<std::string>(); !file.empty() && !BelowRun(file)) {
    RCLCPP_WARN(get_logger(), "No gain wish: gain_wish_file %s is not below /run", file.c_str());
  } else if (!file.empty()) {
    config.gain_wish_file = file;
    RCLCPP_INFO(get_logger(), "Gain level wished for in %s", file.c_str());
  }

  StereoCameraConfig camera;
  camera.capture_device = declare_parameter("capture_device", camera.capture_device);
  camera.stream_name = declare_parameter("stream_name", camera.stream_name);
  camera.processes_using = mowbite_serial::ProcessesUsing;
  if (seams.adjust) seams.adjust(config, camera);
  if (config.obstacles) {
    ObstacleConfig obstacles;
    ReadObstacleConfig(*this, obstacles);
    obstacles.eye_width = config.encoder.width;
    obstacles.eye_height = config.encoder.height;
    if (seams.adjust_obstacles) seams.adjust_obstacles(obstacles);
    if (!config.stream_while_mowing) {
      RCLCPP_WARN(get_logger(), "Obstacles without stream_while_mowing: no sight while the blade runs");
    }
    shots_ = std::make_unique<ShotRing>(obstacles.eye_width, obstacles.eye_height);
    obstacles_ = std::make_unique<ObstacleCore>(std::move(obstacles), MonotonicSeconds);
    shot_tee_ = std::make_unique<ShotTee>(*shots_, *obstacles_);
  }

  RtspConfig rtsp;
  const int64_t port = declare_parameter("rtsp_port", static_cast<int64_t>(rtsp.port));
  if (port < 1 || port > 65535) throw std::invalid_argument("rtsp_port " + std::to_string(port) + " is no port");
  rtsp.port = static_cast<uint16_t>(port);
  rtsp.paths = {config.camera_id};

  using mowbite_msgs::msg::Camera;
  camera_entry_.id = config.camera_id;
  camera_entry_.name = "Stereo camera";
  // The name the start file gives stack.own_process, so the OS can tie an exit note to this camera.
  camera_entry_.process = declare_parameter("process", std::string("stereo"));
  camera_entry_.kind = Camera::KIND_STEREO;
  camera_entry_.position = Camera::POSITION_FRONT;
  camera_entry_.width = config.encoder.width;
  camera_entry_.height = config.encoder.height;
  camera_entry_.detections = false;
  camera_entry_.protocols = {Camera::PROTOCOL_WEBRTC};
  camera_entry_.source = "rtsp://127.0.0.1:" + std::to_string(rtsp.port) + "/" + config.camera_id;

  // The only publishers and subscriptions of this process; test_stereo_node checks the lists.
  sensor_info_pub_ = create_publisher<mowbite_msgs::msg::SensorSpec>(
      "bridge/sensor_info", rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local());
  sensor_value_pub_ = create_publisher<mowbite_msgs::msg::SensorValue>("bridge/sensor_value", 100);
  cameras_pub_ = create_publisher<Camera>("hw/cameras", rclcpp::QoS(rclcpp::KeepLast(4)).reliable().transient_local());
  using mowbite_msgs::msg::SensorSpec;
  sensor_info_pub_->publish(PlainSensor(kStateSensor, "Stereo Camera", SensorSpec::KIND_TEXT, ""));
  sensor_info_pub_->publish(PlainSensor(kFpsSensor, "Stereo Camera Rate", SensorSpec::KIND_NUMBER, "1/s"));
  if (obstacles_) {
    sensor_info_pub_->publish(PlainSensor(kObstaclesSensor, "Stereo Camera Obstacles", SensorSpec::KIND_TEXT, ""));
    obstacles_pub_ = create_publisher<mowbite_msgs::msg::Obstacles>("hw/obstacles", 10);
    images_pub_ = create_publisher<mowbite_msgs::msg::ObstacleImage>("hw/obstacle_images", 2);
    // Latched by the OS; without a message no photo leaves the process, and none of a person.
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    photos_sub_ = create_subscription<std_msgs::msg::Bool>(
        "obstacles/photos_wanted", latched,
        [this](const std_msgs::msg::Bool& msg) { obstacles_->SetPhotosWanted(msg.data); });
    photos_people_sub_ = create_subscription<std_msgs::msg::Bool>(
        "obstacles/photos_people", latched,
        [this](const std_msgs::msg::Bool& msg) { obstacles_->SetPhotosPeople(msg.data); });
    // Latched by the logic; without a message normal.
    sensitivity_sub_ = create_subscription<std_msgs::msg::String>(
        "hw/obstacle_sensitivity", latched, [this](const std_msgs::msg::String& msg) {
          const Sensitivity level = obstacles_->SetSensitivity(msg.data);
          RCLCPP_INFO(get_logger(), "Obstacle sensitivity %s (asked for %s)",
                      kSensitivityNames[static_cast<size_t>(level)], msg.data.c_str());
        });
    // hw/standby answers the request: true only while the camera is off for it.
    standby_pub_ = create_publisher<std_msgs::msg::Bool>("hw/standby", latched);
    PublishStandby(false);
    standby_request_ = std::make_unique<StandbyRequest>(*this);
    // Answered on the ROS thread from the ring, never waiting for the loop or a new frame.
    shot_srv_ = create_service<mowbite_msgs::srv::CameraShot>(
        "hw/camera_shot", [this](const std::shared_ptr<mowbite_msgs::srv::CameraShot::Request> request,
                                 std::shared_ptr<mowbite_msgs::srv::CameraShot::Response> response) {
          AnswerShot(*request, *response);
        });
  }

  camera_ = std::make_unique<TronStereoCamera>(std::move(camera), seams.device);
  encoder_ = std::make_unique<MarkedEncoder>(std::make_unique<MppEncoder>(library),
                                             config.marker_dir + "/encoder-" + camera_id_, config.boot_id_file);
  server_ = std::make_unique<RtspServer>(rtsp, MonotonicSeconds);
  guard_ = std::make_unique<CrashGuard>(config.marker_dir, seams.crash_flag, config.boot_id_file);
  waiting_config_ = std::move(config);
  rtsp_port_ = rtsp.port;
  TryListen();
  // Answered by the loop thread once the loop runs.
  unlock_srv_ = OfferUnlock(*this, camera_entry_.id, unlock_requests_, nullptr);

  // No feedback to the driver: a stalled process cannot slow tron_mcu down, and 10 Hz against 1 s bear losses.
  status_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
      "hw/status", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
      [this](const mowbite_msgs::msg::HardwareStatus& msg) { OnStatus(msg); });

  thread_ = std::thread([this] { Run(); });
  watch_ = mowbite_watch::Attach(*this, kWatchLimit);
}

StereoNode::~StereoNode() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

void StereoNode::OnStatus(const mowbite_msgs::msg::HardwareStatus& msg) {
  const MowerView mower{true, MonotonicSeconds(), mowbite_msgs::BladeMayTurn(msg), msg.moving};
  std::lock_guard<std::mutex> lock(mower_mutex_);
  mower_ = mower;
  if (mower.moving) moved_at_ = mower.received_at;
}

// The RTSP port is tried again until it is had. Without the obstacles the loop starts with it: until then the camera
// reports itself failed. With them the loop runs at once, only the picture waits for the port.
void StereoNode::TryListen() {
  const double now = MonotonicSeconds();
  if (!listening_ && now >= next_listen_) {
    next_listen_ = now + kListenRetryS;
    std::string error;
    listening_ = server_->Listen(error);
    if (!listening_) {
      failed_.state = StereoState::kFailed;
      failed_.detail = "RTSP port " + std::to_string(rtsp_port_) + ": " + error;
    }
  }
  if (loop_ || (!listening_ && !obstacles_)) return;
  loop_ = std::make_unique<StereoLoop>(std::move(*waiting_config_), *camera_, *encoder_, *server_, *guard_,
                                       MonotonicSeconds, shot_tee_.get());
  waiting_config_.reset();
}

void StereoNode::Run() {
  if (obstacles_) {
    {
      mowbite_watch::Watch load("tron_stereo_load", kLoadLimit);
      if (obstacles_->Load()) {
        RCLCPP_INFO(get_logger(), "Stereo calibration: %s", obstacles_->Status().calibration.c_str());
        // Only what is wrong with the shapes is told before the first frame.
        const std::string& shape = obstacles_->Status().shape;
        if (!shape.empty()) RCLCPP_WARN(get_logger(), "Shapes %s", shape.c_str());
      }
    }
  }
  // Signed after each step: a step that hangs in the camera, the encoder or the model ends the process.
  mowbite_watch::Watch watch("tron_stereo_loop", kWatchLimit);
  while (running_) {
    bool go_on = true;
    TryListen();
    if (loop_) {
      MowerView mower;
      {
        std::lock_guard<std::mutex> lock(mower_mutex_);
        mower = mower_;
      }
      loop_->SetMowerStatus(mower);
      if (standby_request_) loop_->SetStandby(standby_request_->Wanted());
      unlock_requests_.Serve([this](std::string& text) { return loop_->Unlock(text); });
      go_on = loop_->Step();
    } else {
      std::this_thread::sleep_for(kFailedWait);
    }
    watch.Sign();
    const StereoStatus& status = loop_ ? loop_->Status() : failed_;
    if (status.record_error != logged_record_) {
      logged_record_ = status.record_error;
      RCLCPP_WARN(get_logger(), "%s", logged_record_.c_str());
    }
    if (status.gain_level != logged_gain_) {
      logged_gain_ = status.gain_level;
      RCLCPP_INFO(get_logger(), "Gain level %s wished for, mean luma %.0f", logged_gain_.c_str(), status.luma);
    }
    if (status.gain_error != logged_gain_error_) {
      logged_gain_error_ = status.gain_error;
      if (!logged_gain_error_.empty()) RCLCPP_WARN(get_logger(), "Gain wish: %s", logged_gain_error_.c_str());
    }
    // Without the port nobody can watch, whatever the loop does.
    PublishCamera(listening_ ? status : failed_);
    if (standby_pub_) PublishStandby(status.state == StereoState::kStandby);
    const double now = MonotonicSeconds();
    if (obstacles_) {
      ObstacleReport report;
      if (obstacles_->Poll(now, status, report)) PublishObstacles(report, now);
      for (const std::string& line : obstacles_->TakeShadowLines()) RCLCPP_INFO(get_logger(), "%s", line.c_str());
      if (obstacles_->Status().exit_code != kExitNone && go_on) {
        exit_code_ = obstacles_->Status().exit_code;
        RCLCPP_ERROR(get_logger(), "Ending with code %d: %s", exit_code_.load(), obstacles_->Status().last.c_str());
        rclcpp::shutdown();
        return;
      }
    }
    Report(status, now);
    if (!go_on) {
      exit_code_ = status.exit_code;
      RCLCPP_ERROR(get_logger(), "Ending with code %d: %s", status.exit_code, status.detail.c_str());
      rclcpp::shutdown();
      return;
    }
  }
}

void StereoNode::Report(const StereoStatus& status, double now) {
  const std::string state = StateText(status);
  if (state != reported_state_) {
    int suppressed = 0;
    if (log_gate_.Allow(StateName(status.state), now, suppressed)) {
      const std::string more = suppressed > 0 ? " (" + std::to_string(suppressed) + " more since)" : "";
      RCLCPP_INFO(get_logger(), "%s%s", state.c_str(), more.c_str());
    }
    reported_state_ = state;
    next_report_ = now;
  }
  if (now < next_report_) return;
  next_report_ = now + kReportPeriod;
  mowbite_msgs::msg::SensorValue value;
  value.sensor_id = kStateSensor;
  value.text = state;
  sensor_value_pub_->publish(value);
  value.sensor_id = kFpsSensor;
  value.text.clear();
  value.value = status.state == StereoState::kStreaming ? status.fps : 0.0;
  sensor_value_pub_->publish(value);
  if (!obstacles_) return;
  value.sensor_id = kObstaclesSensor;
  value.value = 0.0;
  value.text = reported_obstacles_;
  sensor_value_pub_->publish(value);
}

void StereoNode::AnswerShot(const mowbite_msgs::srv::CameraShot::Request& request,
                            mowbite_msgs::srv::CameraShot::Response& response) {
  using mowbite_msgs::srv::CameraShot;
  response.source = camera_id_;
  if (request.direction != CameraShot::Request::DIRECTION_AHEAD) {
    // The rear camera is another process: behind is not offered here.
    response.reason = request.direction == CameraShot::Request::DIRECTION_BEHIND ? CameraShot::Response::REASON_OFF
                                                                                 : CameraShot::Response::REASON_INVALID;
    return;
  }
  // `before` on the host clock as the monotonic time of the driver, through the same offset as hw/obstacles.
  const double mono_now = MonotonicSeconds();
  const rclcpp::Time host_now = this->now();
  const double before = mono_now - (host_now - rclcpp::Time(request.before, host_now.get_clock_type())).seconds();
  Shot shot;
  std::string error;
  switch (shots_->Take(before, CameraShot::Request::MAX_AGE_S, shot, error)) {
    case ShotResult::kOk: break;
    case ShotResult::kOff: response.reason = CameraShot::Response::REASON_OFF; return;
    case ShotResult::kNoFrame: response.reason = CameraShot::Response::REASON_NO_FRAME; return;
    case ShotResult::kFailed:
      RCLCPP_WARN(get_logger(), "Camera shot: %s", error.c_str());
      response.reason = CameraShot::Response::REASON_FAILED;
      return;
  }
  response.ok = true;
  response.stamp = host_now - rclcpp::Duration::from_seconds(std::max(0.0, mono_now - shot.taken));
  response.width = shot.width;
  response.height = shot.height;
  response.jpeg = std::move(shot.jpeg);
}

bool StereoNode::MovedLately(double now) {
  std::lock_guard<std::mutex> lock(mower_mutex_);
  return moved_at_ && now - *moved_at_ < kMovedLatelyS;
}

void StereoNode::PublishObstacles(const ObstacleReport& report, double now) {
  // The frame was taken this long before now on the monotonic clock of the driver.
  const rclcpp::Time stamp = this->now() - rclcpp::Duration::from_seconds(std::max(0.0, now - report.taken));
  obstacles_pub_->publish(ObstaclesMessage(report, camera_id_, stamp));
  sent_stamps_.emplace_back(report.taken, stamp);
  while (sent_stamps_.size() > kSentStamps) sent_stamps_.pop_front();
  const ObstacleStatus& core = obstacles_->Status();
  // At most once a minute and only while the mower drives: how often the model saw a person or an animal the camera
  // could not place.
  if (core.unplaced > logged_unplaced_ && now - unplaced_logged_at_ >= 60.0 && MovedLately(now)) {
    RCLCPP_WARN(get_logger(), "%lu persons or animals seen without a place so far, the last: %s",
                static_cast<unsigned long>(core.unplaced), core.last.c_str());
    logged_unplaced_ = core.unplaced;
    unplaced_logged_at_ = now;
  }
  if (report.reason == SightReason::kNone) {
    char rate[48];
    std::snprintf(rate, sizeof(rate), " (%.1f/s, %.0f ms)", core.rate, core.infer_ms);
    reported_obstacles_ = core.last + rate + (core.shape.empty() ? "" : "; shapes " + core.shape) +
                          (core.second_off.empty() ? "" : "; own model off: " + core.second_off);
  } else {
    reported_obstacles_ = ObstacleReasonName(report.reason) + ": " + report.detail;
  }
  const ObstaclePhoto& photo = report.photo;
  if (photo.jpeg.empty()) return;
  // The stamp hw/obstacles gave the frame of the photo, else the OS cannot tie it to a find.
  const auto sent = std::find_if(sent_stamps_.rbegin(), sent_stamps_.rend(),
                                 [&photo](const auto& s) { return s.first == photo.taken; });
  if (sent == sent_stamps_.rend()) return;
  mowbite_msgs::msg::ObstacleImage image;
  image.header.stamp = sent->second;
  image.header.frame_id = "base_link";
  image.source = camera_id_;
  image.width = photo.width;
  image.height = photo.height;
  image.jpeg = photo.jpeg;
  images_pub_->publish(image);
}

void StereoNode::PublishStandby(bool standby) {
  const double now = MonotonicSeconds();
  if (standby_sent_ == standby && (!standby || now - standby_at_ < kStandbyPeriod)) return;
  standby_sent_ = standby;
  standby_at_ = now;
  std_msgs::msg::Bool msg;
  msg.data = standby;
  standby_pub_->publish(msg);
}

void StereoNode::PublishCamera(const StereoStatus& status) {
  if (!UpdateAvailability(camera_entry_, camera_published_, StereoAvailability(status.state), false)) return;
  camera_entry_.detail = camera_entry_.available ? "" : StateText(status);
  cameras_pub_->publish(camera_entry_);
}

}  // namespace tron_vision
