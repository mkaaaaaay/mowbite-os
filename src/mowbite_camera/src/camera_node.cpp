#include <ament_index_cpp/get_package_prefix.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mowbite_msgs/blade.hpp>
#include <mowbite_msgs/msg/camera.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/srv/camera_shot.hpp>
#include <mowbite_msgs/srv/talk_seat.hpp>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <set>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_bridge/rpc_reply.h"
#include "mowbite_camera/alarm_photos.h"
#include "mowbite_camera/camera_service.h"
#include "mowbite_camera/http_server.h"
#include "mowbite_camera/report_picture.h"
#include "mowbite_camera/stream_config.h"
#include "mowbite_camera/stream_server.h"
#include "mowbite_camera/stream_supervisor.h"
#include "mowbite_hold/file_writer.h"
#include "mowbite_watch/attach.h"

namespace mowbite_camera {

namespace {

using mowbite_bridge::Dump;

// How long the HTTP thread waits in one round, in ms; it signs its watch after each.
constexpr int kPollMs = 500;
// How often effects are passed on and the picture topics follow the viewers, and how often the slow checks run.
constexpr auto kFastPeriod = std::chrono::milliseconds(100);
constexpr auto kSlowPeriod = std::chrono::seconds(1);
constexpr size_t kMaxNoteBytes = 4096;
constexpr size_t kMaxJpegBytes = 4u << 20;
// Events kept while the bridge is not there yet.
constexpr size_t kMaxPendingEvents = 16;
// The longest body of what the stream server asks: its fields with the query and the user agent of a viewer.
constexpr size_t kMaxAuthBytes = 4096;
constexpr char kAlarmFolder[] = "alarm_photos";
// hw/camera_shot for the photos of an alarm: asked again this long after the last question (s).
constexpr double kShotGapS = 1.0;
// A question without an answer is given up after this.
constexpr std::chrono::seconds kShotWait{5};

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

double SteadySeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double WallSeconds() {
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

// The image puts the stream server next to the packages, under <install>/mediamtx.
std::string DefaultMediaServer() {
  try {
    const std::filesystem::path prefix = ament_index_cpp::get_package_prefix("mowbite_camera");
    return (prefix.parent_path() / "mediamtx/mediamtx").string();
  } catch (const std::exception&) {
    return "";
  }
}

uint16_t Port(int64_t value, int64_t lowest, const char* name) {
  if (value < lowest || value > 65535) {
    throw std::runtime_error(std::string(name) + " is " + std::to_string(lowest) + " to 65535");
  }
  return static_cast<uint16_t>(value);
}

CameraEntry ToEntry(const mowbite_msgs::msg::Camera& msg) {
  CameraEntry entry;
  entry.id = msg.id;
  entry.name = msg.name;
  entry.process = msg.process;
  entry.kind = msg.kind;
  entry.position = msg.position;
  entry.width = msg.width;
  entry.height = msg.height;
  entry.detections = msg.detections;
  entry.protocols = msg.protocols;
  entry.source = msg.source;
  entry.available = msg.available;
  entry.reason = msg.reason;
  entry.detail = msg.detail;
  return entry;
}

}  // namespace

// The cameras of the platform for the app, in a process of its own: camera.list, camera.stream and camera.unlock
// through the bridge, CAMERA_CHANGED, and the pictures of camera/<id>/jpeg over HTTP to the viewers that hold a place.
// The HTTP server has a thread of its own, so a slow viewer never holds up the node. Cameras with webrtc go through a
// stream server, a child process this node starts, configures and answers when it asks who may watch. The photos of an
// alarm (AlarmPhotos) come from the same picture topics, those of a camera without one from hw/camera_shot; for its
// reports the newest of them go side by side to camera/alarm_report.
class CameraNode : public rclcpp::Node {
 public:
  explicit CameraNode(const rclcpp::NodeOptions& options) : rclcpp::Node("mowbite_camera", options) {
    data_dir_ = declare_parameter("data_dir", std::string());
    ServiceConfig config;
    config.public_host = declare_parameter("public_host", std::string());
    // 0 for mjpeg_port: any free one.
    const uint16_t mjpeg_port = Port(declare_parameter("mjpeg_port", int64_t{config.mjpeg_port}), 0, "mjpeg_port");
    stream_.webrtc_port = Port(declare_parameter("webrtc_port", int64_t{stream_.webrtc_port}), 1, "webrtc_port");
    stream_.ice_port = Port(declare_parameter("ice_port", int64_t{stream_.ice_port}), 1, "ice_port");
    stream_.api_port = Port(declare_parameter("media_api_port", int64_t{stream_.api_port}), 1, "media_api_port");
    config.talk_path = declare_parameter("talk_path", std::string());
    stream_.talk_path = config.talk_path;
    stream_.rtsp_port = Port(declare_parameter("talk_rtsp_port", int64_t{stream_.rtsp_port}), 1, "talk_rtsp_port");
    config.talk_rtsp_port = stream_.rtsp_port;
    std::string media_server = declare_parameter("media_server", std::string());
    if (media_server.empty()) media_server = DefaultMediaServer();

    server_ = std::make_unique<HttpServer>(
        [this](const HttpRequest& request) {
          return request.listener == auth_listener_ ? service_->OnAuth(request) : service_->OnViewer(request);
        },
        [this](uint64_t connection) { service_->OnViewerGone(connection); }, SteadySeconds);
    ListenerRules viewers;
    viewers.any_origin = true;
    std::string error;
    const int viewer_listener = server_->Listen("0.0.0.0", mjpeg_port, viewers, &error);
    if (viewer_listener < 0) throw std::runtime_error("cannot listen for viewers: " + error);
    // Only the stream server on this host asks here, on a port the configuration tells it.
    ListenerRules asking;
    asking.max_body = kMaxAuthBytes;
    auth_listener_ = server_->Listen("127.0.0.1", 0, asking, &error);
    if (auth_listener_ < 0) throw std::runtime_error("cannot listen for the stream server: " + error);
    stream_.auth_port = server_->Port(auth_listener_);
    config.mjpeg_port = server_->Port(viewer_listener);
    config.webrtc_port = stream_.webrtc_port;
    service_ = std::make_unique<CameraService>(config, Clocks{SteadySeconds, WallSeconds});
    api_ = {stream_.api_port, service_->api_user(), service_->api_password()};
    runtime_dir_ = RuntimeDir(declare_parameter("runtime_dir", std::string()), &runtime_problem_);
    if (runtime_dir_.empty()) RCLCPP_WARN(get_logger(), "No webrtc: %s", runtime_problem_.c_str());
    media_ = std::make_unique<MediaServer>(media_server, runtime_dir_);
    supervisor_ = std::make_unique<StreamSupervisor>(media_.get(), SteadySeconds);
    service_->SetWebrtc(supervisor_->reason(), supervisor_->detail());

    AlarmPhotosConfig alarm;
    if (!data_dir_.empty()) alarm.dir = (std::filesystem::path(data_dir_) / kAlarmFolder).string();
    photo_writer_ = std::make_unique<mowbite_hold::FileWriter>(
        AlarmPhotos::DiskWork,
        [this](const mowbite_hold::FileWriter::Done& done) {
          const std::lock_guard<std::mutex> lock(done_mutex_);
          done_.push_back(done);
        },
        false);
    alarm_photos_ = std::make_unique<AlarmPhotos>(
        alarm,
        [this](const std::string& text) {
          RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000, "%s", text.c_str());
        },
        [this](const std::string& path, std::string bytes) { photo_writer_->Submit(path, std::move(bytes)); });
    alarm_photos_->Load(WallSeconds());
    shot_client_ = create_client<mowbite_msgs::srv::CameraShot>("hw/camera_shot");
    report_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("camera/alarm_report", 1);

    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);
    cameras_sub_ = create_subscription<mowbite_msgs::msg::Camera>(
        "hw/cameras", LatchedQos(16),
        [this](const mowbite_msgs::msg::Camera::ConstSharedPtr& msg) { OnCamera(*msg); });
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](const mowbite_msgs::msg::RobotState::ConstSharedPtr& msg) {
          service_->OnRobotState(msg->current_state, msg->current_sub_state);
        });
    hardware_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
        "hw/status", 1, [this](const mowbite_msgs::msg::HardwareStatus::ConstSharedPtr& msg) {
          service_->OnBlade(mowbite_msgs::BladeMayTurn(*msg));
        });
    cellular_sub_ = create_subscription<std_msgs::msg::String>(
        "host/cellular", LatchedQos(1), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
          cellular_ = Json::parse(msg->data, nullptr, false);
          OnCellular();
        });
    alarm_sub_ = create_subscription<std_msgs::msg::String>(
        "logic/alarm", LatchedQos(1), [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
          const Json alarm = Json::parse(msg->data, nullptr, false);
          alarm_state_ = alarm.is_object() && alarm.contains("state") && alarm["state"].is_string()
                             ? alarm["state"].get<std::string>()
                             : "";
          alarm_photos_->OnAlarm(alarm, WallSeconds());
          report_pictures_.OnAlarm(alarm);
          OnCellular();
        });
    if (!config.talk_path.empty()) OfferTalk();
    watched_pub_ = create_publisher<std_msgs::msg::Bool>("camera/watched", LatchedQos(1));
    fast_timer_ = create_wall_timer(kFastPeriod, [this] { OnFast(); });
    slow_timer_ = create_wall_timer(kSlowPeriod, [this] { OnSlow(); });
    RCLCPP_INFO(get_logger(), "Pictures for viewers on port %d", config.mjpeg_port);
    thread_ = std::thread([this] { Serve(); });
    watch_ = mowbite_watch::Attach(*this);
  }

  ~CameraNode() override {
    media_->Stop();
    running_ = false;
    server_->Post([] {});
    if (thread_.joinable()) thread_.join();
  }

 private:
  void Serve() {
    mowbite_watch::Watch watch("mowbite_camera_http", mowbite_watch::kLimit);
    while (running_) {
      server_->Poll(kPollMs);
      watch.Sign();
    }
  }

  void OnCellular() {
    const bool blocked = CellularBlocks(cellular_, alarm_state_);
    if (blocked != cellular_blocked_) {
      RCLCPP_INFO(get_logger(), "Live picture over the modem %s", blocked ? "held back" : "free");
    }
    cellular_blocked_ = blocked;
    service_->SetCellular(blocked);
    Apply();
  }

  void OnCamera(const mowbite_msgs::msg::Camera& msg) {
    const std::string problem = service_->OnCamera(ToEntry(msg));
    if (!problem.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000, "hw/cameras: %s", problem.c_str());
    }
    if (!methods_pub_ && service_->HasCameras()) StartRpc();
    Apply();
  }

  // camera/talk_seat for mowbite_sound, and camera/talk with what became of the place.
  void OfferTalk() {
    talk_pub_ = create_publisher<std_msgs::msg::String>("camera/talk", 10);
    talk_service_ = create_service<mowbite_msgs::srv::TalkSeat>(
        "camera/talk_seat", [this](const std::shared_ptr<mowbite_msgs::srv::TalkSeat::Request> request,
                                   std::shared_ptr<mowbite_msgs::srv::TalkSeat::Response> response) {
          // The answer does not wait for the kicks: the next OnFast passes them on.
          if (!request->open) {
            service_->CloseTalk();
            return;
          }
          const TalkSeat seat = service_->OpenTalk(request->tls);
          response->refused = seat.refused;
          response->message = seat.message;
          response->url = seat.url;
          response->expires = seat.expires;
          response->source = seat.source;
          response->key = seat.key;
          response->number = seat.number;
          if (seat.refused.empty()) {
            RCLCPP_INFO(get_logger(), "Place %lu for the talk of the app", static_cast<unsigned long>(seat.number));
          } else {
            RCLCPP_INFO(get_logger(), "No place for the talk: %s", seat.message.c_str());
          }
        });
  }

  // The methods are offered from the first camera on.
  void StartRpc() {
    methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
    response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
    error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
    request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
        "bridge/rpc/request", 100,
        [this](const mowbite_msgs::msg::RpcRequest::ConstSharedPtr& msg) { OnRequest(*msg); });
    mowbite_msgs::msg::RpcMethods methods;
    methods.node_id = "mowbite_camera";
    methods.methods = CameraService::Methods();
    if (!data_dir_.empty()) {
      const auto& photos = AlarmPhotos::Methods();
      methods.methods.insert(methods.methods.end(), photos.begin(), photos.end());
    }
    methods_ = methods.methods;
    methods_pub_->publish(methods);
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    // A method of another node, which answers it; its params are not parsed here.
    if (std::find(methods_.begin(), methods_.end(), request.method) == methods_.end()) return;
    Json params = Json::object();
    if (!request.params.empty()) params = Json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      Answer(request.method, request.id, mowbite_bridge::InvalidParams("The parameters are not valid JSON"));
      return;
    }
    if (request.method == "camera.unlock") {
      BeginUnlock(request.id, params);
      return;
    }
    const std::optional<RpcOutcome> outcome = service_->Call(request.method, params);
    Answer(request.method, request.id, outcome ? *outcome : alarm_photos_->Call(request.method, params));
  }

  void Answer(const std::string& method, const std::string& id, const RpcOutcome& outcome) {
    if (!outcome.ok) RCLCPP_INFO(get_logger(), "%s refused: %s", method.c_str(), outcome.message.c_str());
    mowbite_bridge::PublishOutcome(id, outcome, *response_pub_, *error_pub_);
  }

  // camera.unlock calls camera/<id>/unlock of the process that owns the camera once that service is there, and
  // answers when it did or after kUnlockSeconds.
  void BeginUnlock(const std::string& request_id, const Json& params) {
    std::string camera;
    const std::optional<RpcOutcome> refused = service_->BeginUnlock(request_id, params, &camera);
    if (refused) {
      Answer("camera.unlock", request_id, *refused);
      return;
    }
    auto& client = unlock_clients_[camera];
    if (!client) client = create_client<std_srvs::srv::Trigger>("/camera/" + camera + "/unlock");
    RCLCPP_WARN(get_logger(), "Camera %s: the app asks to delete its lock after a crash", camera.c_str());
    SendUnlocks();
  }

  void SendUnlocks() {
    const auto ready = [this](const std::string& camera) { return unlock_clients_.at(camera)->service_is_ready(); };
    for (const UnlockCall& call : service_->SendUnlocks(ready)) {
      unlock_clients_.at(call.camera)
          ->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
                               [this, key = call.key](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                                 const auto response = future.get();
                                 const UnlockReply reply{UnlockReply::Kind::kAnswered, response->success,
                                                         response->message};
                                 const std::optional<UnlockAnswer> answer = service_->AnswerUnlock(key, reply);
                                 if (answer) {
                                   EndUnlock(*answer);
                                 } else {
                                   RCLCPP_WARN(get_logger(), "Late answer of an unlock service: success %d, %s",
                                               reply.success, reply.message.c_str());
                                 }
                               });
    }
    for (const UnlockAnswer& answer : service_->ExpiredUnlocks()) EndUnlock(answer);
  }

  void EndUnlock(const UnlockAnswer& answer) {
    if (answer.outcome.ok) {
      RCLCPP_WARN(get_logger(), "Camera %s unlocked by the app; its lock said: %s", answer.camera.c_str(),
                  answer.outcome.result.value("reason", "").c_str());
    }
    Answer("camera.unlock", answer.request_id, answer.outcome);
  }

  void Queue(const std::string& type, Json details) {
    RCLCPP_INFO(get_logger(), "%s: %s", type.c_str(), Dump(details).c_str());
    if (pending_events_.size() >= kMaxPendingEvents) pending_events_.erase(pending_events_.begin());
    pending_events_.emplace_back(type, std::move(details));
  }

  // What the service left to do: events for the bridge, connections and sessions to end.
  void Apply() {
    Effects effects = service_->TakeEffects();
    for (Json& event : effects.events) Queue("CAMERA_CHANGED", std::move(event));
    for (Json& event : alarm_photos_->TakeEvents()) Queue("ALARM_PHOTOS", std::move(event));
    for (const uint64_t connection : effects.close) {
      server_->Post([this, connection] { server_->Close(connection); });
    }
    for (const TalkNews& news : effects.talk) {
      RCLCPP_INFO(get_logger(), "Talk %lu: %s", static_cast<unsigned long>(news.number), news.state.c_str());
      std_msgs::msg::String msg;
      msg.data = Dump(Json{{"number", news.number}, {"state", news.state}});
      talk_pub_->publish(msg);
    }
    for (const std::string& session : effects.kick) {
      if (supervisor_->Up() && !KickStreamSession(api_, session)) {
        RCLCPP_WARN(get_logger(), "The stream server did not end session %s, asked again", session.c_str());
        kick_again_.Failed(session);
      }
    }
  }

  void OnFast() {
    SendUnlocks();
    TakePhotos();
    TellReport();
    Apply();
    if (!pending_events_.empty() && publish_pub_->get_subscription_count() > 0) {
      for (const auto& [type, details] : pending_events_) {
        mowbite_msgs::msg::MqttPublish msg;
        msg.topic = "events/json";
        msg.payload = Dump(mowbite_bridge::BuildEvent(type, details, now().seconds()));
        publish_pub_->publish(msg);
      }
      pending_events_.clear();
    }
    FollowViewers();
    TellWatched();
  }

  void TellWatched() {
    const bool watched = service_->Watched();
    if (watched == watched_) return;
    watched_ = watched;
    std_msgs::msg::Bool msg;
    msg.data = watched;
    watched_pub_->publish(msg);
  }

  // What the writer ended since the last time, and the cameras without a picture topic that are due for a photo.
  void TakePhotos() {
    std::vector<mowbite_hold::FileWriter::Done> done;
    {
      const std::lock_guard<std::mutex> lock(done_mutex_);
      done.swap(done_);
    }
    for (const auto& file : done) alarm_photos_->OnDisk(file.path, file.ok, file.error);
    if (!alarm_photos_->Wanted()) return;
    using Shot = mowbite_msgs::srv::CameraShot;
    shot_client_->prune_requests_older_than(std::chrono::system_clock::now() - kShotWait);
    const double now = SteadySeconds();
    for (const CameraEntry& camera : service_->Cameras()) {
      const bool front = camera.position == mowbite_msgs::msg::Camera::POSITION_FRONT;
      if (HasPictures(camera) || (!front && camera.position != mowbite_msgs::msg::Camera::POSITION_REAR) ||
          !alarm_photos_->Due(camera.id, now) || now < next_shot_[camera.id] || !shot_client_->service_is_ready()) {
        continue;
      }
      next_shot_[camera.id] = now + kShotGapS;
      auto request = std::make_shared<Shot::Request>();
      request->before = this->now();
      request->direction = front ? Shot::Request::DIRECTION_AHEAD : Shot::Request::DIRECTION_BEHIND;
      shot_client_->async_send_request(request, [this, id = camera.id](rclcpp::Client<Shot>::SharedFuture future) {
        const auto shot = future.get();
        if (!shot->ok || shot->source != id) return;
        OnAlarmPicture(id, std::string(shot->jpeg.begin(), shot->jpeg.end()));
      });
    }
  }

  void OnAlarmPicture(const std::string& camera_id, std::string jpeg) {
    report_pictures_.OnPicture(camera_id, jpeg, SteadySeconds());
    alarm_photos_->OnPicture(camera_id, std::move(jpeg), SteadySeconds(), WallSeconds());
  }

  // The picture of the next report of an alarm, once it is due.
  void TellReport() {
    std::vector<std::string> cameras;
    for (const CameraEntry& camera : service_->Cameras()) {
      if (camera.available) cameras.push_back(camera.id);
    }
    const std::vector<std::string> jpegs = report_pictures_.Take(cameras, SteadySeconds());
    if (jpegs.empty()) return;
    std::string error;
    const std::optional<std::string> picture = SideBySide(jpegs, &error);
    if (!picture) {
      RCLCPP_WARN(get_logger(), "No picture for the report of the alarm: %s", error.c_str());
      return;
    }
    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp = now();
    msg.format = "jpeg";
    msg.data.assign(picture->begin(), picture->end());
    report_pub_->publish(msg);
  }

  static bool HasPictures(const CameraEntry& camera) {
    return std::find(camera.protocols.begin(), camera.protocols.end(), kMjpeg) != camera.protocols.end();
  }

  // A picture topic is subscribed only while a viewer of that view is connected or photos of an alarm are taken: the
  // camera makes pictures only for subscribers.
  void FollowViewers() {
    std::vector<std::string> watched = service_->MjpegCameras();
    photo_views_.clear();
    if (alarm_photos_->Wanted()) {
      for (const CameraEntry& camera : service_->Cameras()) {
        if (!HasPictures(camera)) continue;
        photo_views_.insert(camera.id);
        if (std::find(watched.begin(), watched.end(), camera.id) == watched.end()) watched.push_back(camera.id);
      }
    }
    for (auto it = picture_subs_.begin(); it != picture_subs_.end();) {
      it = std::find(watched.begin(), watched.end(), it->first) == watched.end() ? picture_subs_.erase(it) : ++it;
    }
    for (const std::string& view : watched) {
      if (picture_subs_.count(view)) continue;
      picture_subs_[view] = create_subscription<sensor_msgs::msg::CompressedImage>(
          PictureTopic(view), rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
          [this, view](const sensor_msgs::msg::CompressedImage::ConstSharedPtr& msg) {
            if (msg->format != "jpeg" || msg->data.empty() || msg->data.size() > kMaxJpegBytes) return;
            if (photo_views_.count(view) > 0 && alarm_photos_->Due(view, SteadySeconds())) {
              OnAlarmPicture(view, std::string(msg->data.begin(), msg->data.end()));
            }
            server_->Post([this, view, jpeg = std::string(msg->data.begin(), msg->data.end())] {
              server_->Push(view, jpeg);
            });
          });
    }
  }

  void OnSlow() {
    service_->Tick();
    alarm_photos_->Tick(WallSeconds());
    ReadExitNotes();
    Supervise();
    Apply();
  }

  // The stream server follows the cameras with webrtc: its configuration, its start, and what its API tells about
  // its sessions while some hold a place. The calls of the API block this thread for kStreamApiSeconds at most.
  void Supervise() {
    const std::map<std::string, std::string> sources = service_->WebrtcSources();
    std::string problem = runtime_problem_;
    if (problem.empty() && !sources.empty() && sources != stream_.sources) {
      StreamConfig next = stream_;
      next.sources = sources;
      if (ReplaceFile(runtime_dir_, kStreamConfigFile, StreamConfigText(next), &problem)) stream_ = next;
    }
    if (supervisor_->Tick(!sources.empty() && sources == stream_.sources)) service_->OnStreamServerGone();
    std::vector<std::string> sessions;
    if (supervisor_->Starting()) {
      kick_again_.Clear();
      if (StreamSessions(api_, &sessions)) supervisor_->Answered();
    } else if (supervisor_->Up() && (!service_->WebrtcSessions().empty() || !kick_again_.empty())) {
      const bool answered = StreamSessions(api_, &sessions);
      if (answered) {
        service_->OnSessions(sessions);
        kick_again_.Retry(sessions, [this](const std::string& id) { return KickStreamSession(api_, id); });
      }
      // An API that stops answering would keep every place taken.
      if (supervisor_->Asked(answered)) service_->OnStreamServerGone();
    } else if (!supervisor_->Up()) {
      kick_again_.Clear();
    }
    service_->SetStreamUp(problem.empty() && supervisor_->Up());
    const std::string reason = problem.empty() ? supervisor_->reason() : kNotSetUp;
    const std::string& detail = problem.empty() ? supervisor_->detail() : problem;
    service_->SetWebrtc(reason, detail);
    const std::string state = reason.empty() ? "up" : reason + ": " + detail;
    if (!sources.empty() && state != stream_state_) {
      RCLCPP_INFO(get_logger(), "Stream server %s", state.c_str());
      stream_state_ = state;
    }
  }

  // The launch leaves <data_dir>/<process>_exit.json when a process of its own ended.
  void ReadExitNotes() {
    if (data_dir_.empty()) return;
    for (const std::string& process : service_->Processes()) {
      std::ifstream file(std::filesystem::path(data_dir_) / (process + "_exit.json"), std::ios::binary);
      if (!file) continue;
      std::string text(kMaxNoteBytes, '\0');
      file.read(text.data(), static_cast<std::streamsize>(text.size()));
      text.resize(static_cast<size_t>(file.gcount()));
      double mono = 0;
      bool down = false;
      if (ParseExitNote(text, &mono, &down)) service_->OnProcessEnded(process, mono, down);
    }
  }

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  std::string data_dir_;
  std::unique_ptr<HttpServer> server_;
  int auth_listener_ = -1;
  std::unique_ptr<CameraService> service_;
  std::unique_ptr<AlarmPhotos> alarm_photos_;
  ReportPictures report_pictures_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr report_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr watched_pub_;
  // The last camera/watched, for the standby of the logic; told once after the start.
  std::optional<bool> watched_;
  rclcpp::Client<mowbite_msgs::srv::CameraShot>::SharedPtr shot_client_;
  // When hw/camera_shot may be asked for a camera again (steady s).
  std::map<std::string, double> next_shot_;
  // The picture topics the photos of an alarm come from: each camera once, not its view without boxes as well.
  std::set<std::string> photo_views_;
  std::mutex done_mutex_;
  std::vector<mowbite_hold::FileWriter::Done> done_;
  // After what its thread reports to, so that it ends first.
  std::unique_ptr<mowbite_hold::FileWriter> photo_writer_;
  // The stream server: what its configuration file holds, how the node calls its API, where its files are (empty
  // with the reason in runtime_problem_), and the last state logged.
  StreamConfig stream_;
  LocalServer api_;
  std::string runtime_dir_;
  std::string runtime_problem_;
  std::unique_ptr<MediaServer> media_;
  std::unique_ptr<StreamSupervisor> supervisor_;
  std::string stream_state_;
  KickAgain kick_again_;
  std::atomic<bool> running_{true};
  std::thread thread_;
  // Type and details.
  std::vector<std::pair<std::string, Json>> pending_events_;
  std::vector<std::string> methods_;
  // The unlock service of each camera camera.unlock was called for.
  std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> unlock_clients_;

  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr talk_pub_;
  rclcpp::Service<mowbite_msgs::srv::TalkSeat>::SharedPtr talk_service_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr error_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::Camera>::SharedPtr cameras_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr hardware_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cellular_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr alarm_sub_;
  // The last host/cellular and the state of logic/alarm, for CellularBlocks.
  Json cellular_;
  std::string alarm_state_;
  bool cellular_blocked_ = false;
  std::map<std::string, rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr> picture_subs_;
  rclcpp::TimerBase::SharedPtr fast_timer_;
  rclcpp::TimerBase::SharedPtr slow_timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_camera

// Ends with 1 when the node cannot start (a port in use, a parameter), which the launch notes before it tries again.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<mowbite_camera::CameraNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("mowbite_camera"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
