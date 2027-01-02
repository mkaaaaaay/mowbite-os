#include "tron_vision/rear_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "mowbite_serial/serial_port.h"
#include "tron_vision/obstacles_message.h"

namespace tron_vision {

namespace {

using mowbite_msgs::msg::DockMarker;

// Silence of the loop thread or of the ROS thread that ends the process.
constexpr double kWatchLimit = 2.0;
constexpr int kMaxPattern = 0xFFFF;
constexpr char kRecordDir[] = "/run/mowbite-os/rear-record";
// H.264 frames in turn, so that a write never meets one the encoder may still read.
constexpr uint32_t kVideoFrames = 3;

std::string Fixed(double value, const char* format = "%.2f") {
  char buf[32];
  std::snprintf(buf, sizeof(buf), format, value);
  return buf;
}

std::string Joined(const std::string& a, const std::string& b) {
  return a.empty() ? b : a + ", " + b;
}

// End of a log line after others of its kind were held back.
std::string More(int suppressed) {
  return suppressed > 0 ? " (" + std::to_string(suppressed) + " more since)" : "";
}

diagnostic_msgs::msg::KeyValue Value(const std::string& key, const std::string& value) {
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

const char* ResultName(MarkerResult result) {
  switch (result) {
    case MarkerResult::kFound: return "found";
    case MarkerResult::kNoMarker: return "no_marker";
    case MarkerResult::kClipped: return "clipped";
    case MarkerResult::kAmbiguous: return "ambiguous";
    case MarkerResult::kTooDark: return "too_dark";
    case MarkerResult::kTooBright: return "too_bright";
    case MarkerResult::kBlurred: return "blurred";
  }
  return "unknown";
}

// Calibration and marker from the parameters; what is missing goes to config.not_set_up, of lens and mount also to
// `optics`. None of them has a default.
void ReadCalibration(rclcpp::Node& node, RearConfig& config, std::string& optics) {
  const double none = std::numeric_limits<double>::quiet_NaN();
  // fx, fy, cx, cy in pixels of the full image, then k1, k2, p1, p2, k3 of plumb_bob.
  const std::vector<double> lens = node.declare_parameter("lens", std::vector<double>{});
  if (lens.size() == 9 && lens[0] > 0.0 && lens[1] > 0.0) {
    config.lens = {lens[0], lens[1], lens[2], lens[3], lens[4], lens[5], lens[6], lens[7], lens[8]};
  } else {
    optics = Joined(optics, lens.empty() ? "no lens" : "lens needs 9 numbers, fx and fy > 0");
  }
  // x, y, z in m and yaw, pitch, roll in rad, as CameraMount.
  const std::vector<double> mount = node.declare_parameter("mount", std::vector<double>{});
  if (mount.size() == 6) {
    config.mount = {mount[0], mount[1], mount[2], mount[3], mount[4], mount[5]};
  } else {
    optics = Joined(optics, mount.empty() ? "no camera mount" : "mount needs 6 numbers");
  }
  config.not_set_up = optics;
  config.marker_side = node.declare_parameter("marker_side", none);
  if (!(config.marker_side > 0.0)) config.not_set_up = Joined(config.not_set_up, "no marker side");
  const int64_t pattern = node.declare_parameter("marker_pattern", static_cast<int64_t>(-1));
  if (pattern >= 0 && pattern <= kMaxPattern) {
    config.marker.pattern = static_cast<uint16_t>(pattern);
  } else {
    config.not_set_up = Joined(config.not_set_up, "no marker pattern");
  }
}

// The watch: model, class lists and wheel radius as for the other cameras, lens and mount of the marker; what is
// missing goes to not_set_up.
RearWatchConfig ReadWatch(rclcpp::Node& node, const std::string& optics) {
  RearWatchConfig watch;
  watch.not_set_up = optics;
  watch.library_path = node.declare_parameter("library_path", watch.library_path);
  watch.model_path = node.declare_parameter("model_path", watch.model_path);
  watch.labels_path = node.declare_parameter("labels_path", watch.labels_path);
  watch.npu_core = static_cast<int>(node.declare_parameter("npu_core", static_cast<int64_t>(watch.npu_core)));
  watch.swap_rb = node.declare_parameter("swap_rb", watch.swap_rb);
  watch.decode.score_threshold = static_cast<float>(
      node.declare_parameter("score_threshold", static_cast<double>(watch.decode.score_threshold)));
  watch.rate = node.declare_parameter("watch_rate", watch.rate);
  watch.range_max = node.declare_parameter("range_max", watch.range_max);
  const std::string fit = node.declare_parameter("fit", std::string("pad"));
  if (fit == "pad" || fit == "crop") {
    watch.fit = fit == "pad" ? Fit::kPad : Fit::kCrop;
  } else {
    watch.not_set_up = Joined(watch.not_set_up, "fit is " + fit + ", not crop or pad");
  }
  watch.kinds = ReadClassKinds(node);
  watch.wheel_radius = node.declare_parameter("wheel_radius", 0.0);
  if (!(watch.wheel_radius > 0.0 && watch.wheel_radius < 0.5)) {
    watch.not_set_up = Joined(watch.not_set_up, "no wheel_radius");
  }
  // As long as a request of the marker: the logic asks both alike.
  watch.request_hold_s = DockMarker::REQUEST_HOLD_S;
  return watch;
}

}  // namespace

std::string DockReasonText(DockReason reason) {
  using mowbite_msgs::msg::Camera;
  switch (reason) {
    case DockReason::kNone: return "";
    case DockReason::kNoMarker: return DockMarker::REASON_NO_MARKER;
    case DockReason::kMarkerClipped: return DockMarker::REASON_MARKER_CLIPPED;
    case DockReason::kMarkerAmbiguous: return DockMarker::REASON_MARKER_AMBIGUOUS;
    case DockReason::kTooDark: return DockMarker::REASON_TOO_DARK;
    case DockReason::kTooBright: return DockMarker::REASON_TOO_BRIGHT;
    case DockReason::kBlurred: return DockMarker::REASON_BLURRED;
    case DockReason::kFitRejected: return DockMarker::REASON_FIT_REJECTED;
    case DockReason::kNoSignal: return Camera::REASON_NO_SIGNAL;
    case DockReason::kNotSetUp: return Camera::REASON_NOT_SET_UP;
    case DockReason::kLockedAfterCrash: return Camera::REASON_LOCKED_AFTER_CRASH;
    case DockReason::kTooHot: return Camera::REASON_TOO_HOT;
  }
  return Camera::REASON_NO_SIGNAL;
}

RearNode::RearNode(const rclcpp::NodeOptions& options, const RearNodeSeams& seams)
    : rclcpp::Node("tron_rear", options) {
  using mowbite_msgs::msg::Camera;
  RearConfig config;
  std::string optics;
  ReadCalibration(*this, config, optics);
  RearWatchConfig watch = ReadWatch(*this, optics);
  config.request_hold_s = DockMarker::REQUEST_HOLD_S;
  config.report_period_s = DockMarker::REPORT_PERIOD_S;
  config.eval_rate = declare_parameter("eval_rate", config.eval_rate);
  if (!(config.eval_rate > 0.0 && config.eval_rate <= 30.0)) {
    throw std::invalid_argument("eval_rate " + std::to_string(config.eval_rate) + " is not within 0..30");
  }
  config.max_exposure_s = declare_parameter("max_exposure_ms", config.max_exposure_s * 1000.0) / 1000.0;
  config.first_frame_s = declare_parameter("first_frame_s", config.first_frame_s);
  config.frame_gap_s = declare_parameter("frame_gap_s", config.frame_gap_s);
  // A longer gap would leave hw/dock_marker silent for longer than its period while measuring.
  if (!(config.frame_gap_s > 0.0 && config.frame_gap_s < config.report_period_s)) {
    throw std::invalid_argument("frame_gap_s " + std::to_string(config.frame_gap_s) + " is not within 0..1 s");
  }
  config.marker_dir = declare_parameter("crash_dir", config.marker_dir);
  config.max_rss_bytes =
      static_cast<size_t>(declare_parameter("max_rss_mb", static_cast<int64_t>(config.max_rss_bytes >> 20))) << 20;
  config.temp_file = FindThermalZone("/sys/class/thermal", "soc-thermal");
  if (config.temp_file.empty()) RCLCPP_WARN(get_logger(), "No soc-thermal zone: no pause when hot");
  config.view.max_rate = declare_parameter("jpeg_max_rate", config.view.max_rate);
  const auto max_kb = static_cast<int64_t>(config.view.max_bytes / 1024);
  config.view.max_bytes = static_cast<size_t>(declare_parameter("jpeg_max_kb", max_kb)) * 1024;
  ReadRecordLimits(*this, kRecordDir, config.record);

  RearCameraConfig camera;
  camera.device = declare_parameter("device", camera.device);
  camera.processes_using = mowbite_serial::ProcessesUsing;
  camera.control_retried = [this](const std::string& error, int tries, bool taken) {
    LogControl(error, tries, taken);
  };
  if (seams.adjust) seams.adjust(config, camera);
  camera.width = config.width;
  camera.height = config.height;
  watch.lens = config.lens;
  watch.mount = config.mount;
  watch.width = config.width;
  watch.height = config.height;
  if (seams.adjust_watch) seams.adjust_watch(watch);
  if (!watch.not_set_up.empty()) RCLCPP_WARN(get_logger(), "Watch not set up: %s", watch.not_set_up.c_str());
  video_ = std::make_unique<VideoOut>(*this, int64_t{8558}, ScaledSize(config.width, config.video_scale),
                                      ScaledSize(config.height, config.video_scale));
  video_->Configure(config.video);
  if (!config.not_set_up.empty()) RCLCPP_WARN(get_logger(), "Not set up: %s", config.not_set_up.c_str());
  camera_entry_.id = config.camera_id;
  camera_entry_.name = "Rear camera";
  // The name the start file gives stack.own_process, so the OS can tie an exit note to this camera.
  camera_entry_.process = declare_parameter("process", std::string("rear"));
  camera_entry_.kind = Camera::KIND_REAR;
  camera_entry_.position = Camera::POSITION_REAR;
  video_->SetJpegSize(ScaledSize(config.width, config.view_scale), ScaledSize(config.height, config.view_scale));
  camera_entry_.detections = false;
  camera_entry_.protocols = {Camera::PROTOCOL_MJPEG};

  // The only publishers and subscriptions of this process; test_rear_node checks the lists.
  const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  marker_pub_ = create_publisher<DockMarker>("hw/dock_marker", reliable);
  pixels_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "tron_rear/marker_pixels", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort());
  cameras_pub_ = create_publisher<Camera>("hw/cameras", rclcpp::QoS(rclcpp::KeepLast(4)).reliable().transient_local());
  picture_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("camera/" + camera_entry_.id + "/jpeg",
                                                                     rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  obstacles_pub_ = create_publisher<mowbite_msgs::msg::Obstacles>("hw/obstacles", 10);
  request_sub_ = create_subscription<std_msgs::msg::Empty>("hw/dock_marker_request", reliable,
                                                           [this](const std_msgs::msg::Empty&) { OnRequest(); });
  watch_request_sub_ = create_subscription<std_msgs::msg::Empty>(
      "hw/rear_watch_request", reliable, [this](const std_msgs::msg::Empty&) { OnWatchRequest(); });

  camera_ = std::make_unique<UvcRearCamera>(std::move(camera), seams.device);
  guard_ = std::make_unique<CrashGuard>(config.marker_dir, seams.crash_flag, kBootId);
  frames_ = std::make_unique<DmaFrames>(kSystemHeap, seams.heap);
  std::string error;
  if (!video_->Open(camera_entry_.id, config.marker_dir, error) ||
      (video_->Stream() != nullptr && !frames_->Open(config.video.encoder, kVideoFrames, error))) {
    RCLCPP_WARN(get_logger(), "No H.264, only JPEG: %s", error.c_str());
    video_->Close();
  }
  loop_ = std::make_unique<RearLoop>(
      std::move(config), *camera_, *guard_, MonotonicSeconds, [this] { return LastRequest(); },
      [this](double seconds) { WaitForRequest(seconds); }, [this](const DockReport& r) { Publish(r); },
      video_->Stream(), frames_.get());
  watch_core_ = std::make_unique<RearWatch>(std::move(watch), [this] { return LastWatchRequest(); });
  loop_->SetWatch(watch_core_.get());
  unlock_srv_ = OfferUnlock(*this, camera_entry_.id, unlock_requests_, [this] { OnWake(); });
  thread_ = std::thread([this] { Run(); });
  watch_ = mowbite_watch::Attach(*this, kWatchLimit);
}

RearNode::~RearNode() {
  running_ = false;
  request_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  // Before the members go: closing the camera may log a control it wrote more than once.
  loop_->Shutdown();
  // The encoder lets go of the frames before they are freed.
  loop_.reset();
  watch_core_.reset();
  video_->Close();
  frames_->Close();
}

void RearNode::OnRequest() {
  {
    std::lock_guard<std::mutex> lock(request_mutex_);
    last_request_ = MonotonicSeconds();
    requests_++;
  }
  request_cv_.notify_all();
}

void RearNode::OnWatchRequest() {
  {
    std::lock_guard<std::mutex> lock(request_mutex_);
    last_watch_request_ = MonotonicSeconds();
    requests_++;
  }
  request_cv_.notify_all();
}

// Ends the wait of the loop without counting as a request of the picture.
void RearNode::OnWake() {
  {
    std::lock_guard<std::mutex> lock(request_mutex_);
    requests_++;
  }
  request_cv_.notify_all();
}

double RearNode::LastRequest() {
  std::lock_guard<std::mutex> lock(request_mutex_);
  return last_request_;
}

double RearNode::LastWatchRequest() {
  std::lock_guard<std::mutex> lock(request_mutex_);
  return last_watch_request_;
}

void RearNode::WaitForRequest(double seconds) {
  std::unique_lock<std::mutex> lock(request_mutex_);
  const uint64_t seen = requests_;
  request_cv_.wait_for(lock, std::chrono::duration<double>(seconds),
                       [this, seen] { return requests_ != seen || !running_; });
}

void RearNode::Run() {
  // The model opens beside the loop: the marker does not wait for it.
  watch_core_->StartLoad();
  bool watch_ready = false;
  // Signed after each step: a step that hangs in the camera ends the process.
  mowbite_watch::Watch watch("tron_rear_loop", kWatchLimit);
  while (running_) {
    // The OS subscribes to the pictures only while a viewer watches.
    loop_->SetViewWanted(picture_pub_->get_subscription_count() > 0);
    unlock_requests_.Serve([this](std::string& text) { return loop_->Unlock(text); });
    const bool go_on = loop_->Step();
    const double now = MonotonicSeconds();
    ObstacleReport report;
    if (watch_core_->Poll(now, report)) PublishObstacles(report, now);
    if (watch_core_->Ready() != watch_ready) {
      watch_ready = !watch_ready;
      if (watch_ready) {
        RCLCPP_INFO(get_logger(), "Watch ready");
      } else {
        RCLCPP_WARN(get_logger(), "Watch stopped: %s", watch_core_->Status().last.c_str());
      }
    }
    if (loop_->Picture().Count() != published_pictures_) PublishPicture();
    PublishCamera();
    LogVideo();
    watch.Sign();
    if (!go_on) {
      exit_code_ = loop_->ExitCode();
      RCLCPP_ERROR(get_logger(), "Ending with code %d", loop_->ExitCode());
      rclcpp::shutdown();
      return;
    }
  }
}

void RearNode::Publish(const DockReport& report) {
  // The stamp on the ROS clock: the age on the monotonic clock taken from now.
  const double age = MonotonicSeconds() - report.stamp;
  const rclcpp::Time stamp = get_clock()->now() - rclcpp::Duration::from_seconds(age);
  DockMarker msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "base_link";
  switch (report.state) {
    case DockState::kOff: msg.state = DockMarker::STATE_OFF; break;
    case DockState::kStarting: msg.state = DockMarker::STATE_STARTING; break;
    case DockState::kMeasuring: msg.state = DockMarker::STATE_MEASURING; break;
    case DockState::kFault: msg.state = DockMarker::STATE_FAULT; break;
  }
  msg.valid = report.pose.valid && report.reason == DockReason::kNone;
  if (msg.valid) {
    msg.x = report.pose.x;
    msg.y = report.pose.y;
    msg.yaw_valid = report.pose.yaw_valid;
    msg.yaw = report.pose.yaw_valid ? report.pose.yaw : 0.0;
    for (size_t i = 0; i < msg.covariance.size(); i++) msg.covariance[i] = report.pose.covariance[i];
  }
  msg.reason = DockReasonText(report.reason);
  msg.detail = report.detail;
  marker_pub_->publish(msg);
  if (report.image) PublishPixels(report, msg.header.stamp);
  Log(report, report.stamp);
}

void RearNode::PublishObstacles(const ObstacleReport& report, double now) {
  // The frame was taken this long before now on the monotonic clock of the driver.
  const rclcpp::Time stamp = get_clock()->now() - rclcpp::Duration::from_seconds(std::max(0.0, now - report.taken));
  obstacles_pub_->publish(ObstaclesMessage(report, camera_entry_.id, stamp));
  // Sight and reason only, as for the marker.
  const std::string line =
      report.reason == SightReason::kNone ? "watch sees" : "watch " + ObstacleReasonName(report.reason);
  if (line == logged_watch_) return;
  logged_watch_ = line;
  int suppressed = 0;
  if (!log_gate_.Allow(line, now, suppressed)) return;
  const std::string detail = report.detail.empty() ? "" : ": " + report.detail;
  RCLCPP_INFO(get_logger(), "%s%s%s", line.c_str(), detail.c_str(), More(suppressed).c_str());
}

void RearNode::PublishPixels(const DockReport& report, const builtin_interfaces::msg::Time& stamp) {
  const MarkerDetection& d = report.detection;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "tron_rear";
  status.message = ResultName(d.result);
  std::string corners;
  for (const Point2& c : d.corners_px) corners += (corners.empty() ? "" : " ") + Fixed(c.x) + " " + Fixed(c.y);
  status.values = {Value("side_px", Fixed(d.side_px)),
                   Value("corners_px", corners),
                   Value("corner_sigma_px", Fixed(d.corner_sigma_px, "%.3f")),
                   Value("fit_error_px", Fixed(report.pose.fit_error_px, "%.3f")),
                   Value("widen", Fixed(report.pose.widen, "%.2f")),
                   Value("corner_yaw_sigma_deg", Fixed(report.pose.corner_yaw_sigma * 180.0 / M_PI, "%.2f")),
                   Value("edge_px", Fixed(d.edge_px)),
                   Value("white", Fixed(d.white, "%.1f")),
                   Value("black", Fixed(d.black, "%.1f")),
                   Value("saturated", Fixed(d.saturated, "%.3f")),
                   Value("image_mean", Fixed(d.image_mean, "%.1f")),
                   Value("image_saturated", Fixed(d.image_saturated, "%.4f")),
                   Value("manual_exposure", report.manual_exposure ? "true" : "false"),
                   Value("exposure", std::to_string(report.exposure.exposure)),
                   Value("gain", std::to_string(report.exposure.gain)),
                   Value("decode_ms", Fixed(report.decode_ms, "%.1f")),
                   Value("detect_ms", Fixed(report.detect_ms, "%.1f"))};
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = stamp;
  array.header.frame_id = "rear_camera";
  array.status.push_back(std::move(status));
  pixels_pub_->publish(array);
}

void RearNode::Log(const DockReport& report, double now) {
  // State and reason only: a measurement every image would flood the log.
  std::string line = DockStateName(report.state);
  const std::string reason = DockReasonText(report.reason);
  if (!reason.empty()) line += " " + reason;
  if (line == logged_) return;
  logged_ = line;
  int suppressed = 0;
  if (!log_gate_.Allow(line, now, suppressed)) return;
  const std::string detail = report.detail.empty() ? "" : ": " + report.detail;
  RCLCPP_INFO(get_logger(), "%s%s%s", line.c_str(), detail.c_str(), More(suppressed).c_str());
}

void RearNode::LogControl(const std::string& error, int tries, bool taken) {
  int suppressed = 0;
  if (!log_gate_.Allow(taken ? "control taken" : "control refused", MonotonicSeconds(), suppressed)) return;
  RCLCPP_WARN(get_logger(), "%s, %s on try %d%s", error.c_str(), taken ? "taken" : "failed", tries,
              More(suppressed).c_str());
}

void RearNode::PublishCamera() {
  const ViewAvailability now = loop_->Viewable();
  const std::string reason = DockReasonText(now.reason);
  const bool described = video_->Describe(loop_->VideoActive(), camera_entry_);
  if (!UpdateAvailability(camera_entry_, camera_published_, {now.available, reason}, described)) return;
  camera_entry_.detail = now.detail;
  cameras_pub_->publish(camera_entry_);
  int suppressed = 0;
  if (!log_gate_.Allow("camera " + reason, MonotonicSeconds(), suppressed)) return;
  const std::string why = now.available ? "available" : reason + ": " + now.detail;
  RCLCPP_INFO(get_logger(), "Camera %s%s", why.c_str(), More(suppressed).c_str());
}

void RearNode::LogVideo() {
  if (loop_->RecordError() != logged_record_) {
    logged_record_ = loop_->RecordError();
    RCLCPP_WARN(get_logger(), "%s", logged_record_.c_str());
  }
  if (loop_->VideoError() == logged_video_) return;
  logged_video_ = loop_->VideoError();
  int suppressed = 0;
  if (!log_gate_.Allow("video", MonotonicSeconds(), suppressed)) return;
  RCLCPP_WARN(get_logger(), "%s%s", logged_video_.c_str(), More(suppressed).c_str());
}

void RearNode::PublishPicture() {
  const BoundedJpeg& picture = loop_->Picture();
  published_pictures_ = picture.Count();
  sensor_msgs::msg::CompressedImage msg;
  msg.header.stamp = now();
  msg.header.frame_id = camera_entry_.id;
  msg.format = "jpeg";
  msg.data = picture.Jpeg();
  picture_pub_->publish(msg);
}

}  // namespace tron_vision
