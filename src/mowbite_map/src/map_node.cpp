#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/map_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/robot_pose.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/srv/add_area.hpp>
#include <mowbite_msgs/srv/replace_map.hpp>
#include <mowbite_msgs/srv/set_datum.hpp>
#include <mowbite_msgs/srv/set_dock.hpp>
#include <mowbite_msgs/srv/set_recorded_body.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <utility>
#include <vector>

#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/rpc_reply.h"
#include "mowbite_map/map_service.h"
#include "mowbite_watch/attach.h"

namespace mowbite_map {

namespace {

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

uint8_t ToMsg(DatumState state) {
  switch (state) {
    case DatumState::kUnknown: return mowbite_msgs::msg::MapStatus::DATUM_UNKNOWN;
    case DatumState::kEmpty: return mowbite_msgs::msg::MapStatus::DATUM_EMPTY;
    case DatumState::kMatch: return mowbite_msgs::msg::MapStatus::DATUM_MATCH;
    case DatumState::kMismatch: return mowbite_msgs::msg::MapStatus::DATUM_MISMATCH;
    case DatumState::kUnbound: return mowbite_msgs::msg::MapStatus::DATUM_UNBOUND;
  }
  return mowbite_msgs::msg::MapStatus::DATUM_UNKNOWN;
}

// robot_state comes once a second: older than this (s) the mower does not count as resting.
constexpr double kStateMaxAge = 3.0;
// A position on the station with a GNSS fix older than this (s) says nothing about its place.
constexpr double kFixMaxAge = 2.0;

}  // namespace

// Keeps the map: map/json for the app and the planner, the RPC methods of MapService through the
// bridge, services for the logic and the planner and the status that says whether the map fits the datum.
class MapNode : public rclcpp::Node {
 public:
  explicit MapNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_map", mowbite_component::StartupOnly(options)), service_(LoadConfig()) {
    map_pub_ = create_publisher<std_msgs::msg::String>("map/json", LatchedQos(1));
    status_pub_ = create_publisher<mowbite_msgs::msg::MapStatus>("map/status", LatchedQos(1));
    methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
    response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
    error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
    // The datum of the garden (datum.json) for the GNSS drivers, which work in it once it is there.
    garden_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("map/datum", LatchedQos(1));
    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);

    request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
        "bridge/rpc/request", 100, [this](mowbite_msgs::msg::RpcRequest::ConstSharedPtr msg) { OnRequest(*msg); });
    // The methods other nodes offer: with planner.settings the app is told that the map keeps the planner's settings.
    methods_sub_ = create_subscription<mowbite_msgs::msg::RpcMethods>(
        "bridge/rpc/methods", LatchedQos(50), [this](mowbite_msgs::msg::RpcMethods::ConstSharedPtr msg) {
          if (msg->node_id == "mowbite_map") return;
          offers_planner_[msg->node_id] =
              std::find(msg->methods.begin(), msg->methods.end(), "planner.settings") != msg->methods.end();
          bool any = false;
          for (const auto& [_, offered] : offers_planner_) any = any || offered;
          service_.SetPlannerSettingsOffered(any);
        });
    // The hold of an update, from the logic: no change of the map while it lasts.
    hold_sub_ = create_subscription<std_msgs::msg::Int64>(
        "logic/hold", LatchedQos(1), [this](std_msgs::msg::Int64::ConstSharedPtr msg) { service_.SetHold(msg->data); });
    // IDLE with a sub state drives by hand, calibrates or runs the setup.
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](mowbite_msgs::msg::RobotState::ConstSharedPtr msg) {
          rests_ = msg->current_state == "IDLE" && msg->current_sub_state.empty() && !msg->starting;
          state_at_ = std::chrono::steady_clock::now();
        });
    datum_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "gps/datum", LatchedQos(1), [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
          service_.SetDatum({msg->latitude, msg->longitude, msg->altitude});
          Flush();
        });
    add_area_srv_ = create_service<mowbite_msgs::srv::AddArea>(
        "map/add_area", [this](const std::shared_ptr<mowbite_msgs::srv::AddArea::Request> request,
                               std::shared_ptr<mowbite_msgs::srv::AddArea::Response> response) {
          std::vector<Point> outline;
          for (const auto& p : request->outline) outline.push_back({p.x, p.y});
          std::vector<std::vector<Point>> obstacles;
          for (const auto& ring : request->obstacles) {
            obstacles.emplace_back();
            for (const auto& p : ring.points) obstacles.back().push_back({p.x, p.y});
          }
          const EditResult result = service_.AddArea(request->type, request->name, outline, obstacles,
                                                     request->recorded_body, request->obstacles_recorded_body);
          response->success = result.ok;
          response->id = result.id;
          response->message = result.message;
          response->code = result.code;
          Flush();
        });
    recorded_body_srv_ = create_service<mowbite_msgs::srv::SetRecordedBody>(
        "map/set_recorded_body", [this](const std::shared_ptr<mowbite_msgs::srv::SetRecordedBody::Request> request,
                                        std::shared_ptr<mowbite_msgs::srv::SetRecordedBody::Response> response) {
          int areas = 0;
          const EditResult result = service_.SetRecordedBody(request->by, request->recorded_body, &areas);
          response->success = result.ok;
          response->areas = areas;
          response->message = result.message;
          response->code = result.code;
          Flush();
        });
    set_dock_srv_ = create_service<mowbite_msgs::srv::SetDock>(
        "map/set_dock", [this](const std::shared_ptr<mowbite_msgs::srv::SetDock::Request> request,
                               std::shared_ptr<mowbite_msgs::srv::SetDock::Response> response) {
          const EditResult result = service_.SetDock({request->x, request->y}, request->heading);
          response->success = result.ok;
          response->id = result.id;
          response->message = result.message;
          response->code = result.code;
          Flush();
        });

    set_datum_srv_ = create_service<mowbite_msgs::srv::SetDatum>(
        "map/set_datum", [this](const std::shared_ptr<mowbite_msgs::srv::SetDatum::Request> request,
                                std::shared_ptr<mowbite_msgs::srv::SetDatum::Response> response) {
          const MapService::GardenAnswer answer =
              service_.TakeGardenDatum({request->latitude, request->longitude, request->height});
          response->success = answer.success;
          response->state = answer.state;
          response->message = answer.message;
          response->code = answer.code;
          Flush();
        });

    // map.replace for nodes of the stack (the planner), with a version check and an answer of its own.
    replace_srv_ = create_service<mowbite_msgs::srv::ReplaceMap>(
        "map/replace", [this](const std::shared_ptr<mowbite_msgs::srv::ReplaceMap::Request> request,
                              std::shared_ptr<mowbite_msgs::srv::ReplaceMap::Response> response) {
          const RpcOutcome outcome = service_.ReplaceChecked(request->map, request->expected_sha256);
          response->success = outcome.ok;
          response->code = outcome.code;
          response->message = outcome.ok ? outcome.result.get<std::string>() : outcome.message;
          Flush();
        });

    mowbite_msgs::msg::RpcMethods methods;
    methods.node_id = "mowbite_map";
    methods.methods = MapService::Methods();
    methods_pub_->publish(methods);
    Flush();
    // Events wait until the bridge listens, and go out once a second at the latest.
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      LookAtDock();
      Flush();
    });
    watch_ = mowbite_watch::Attach(*this);
  }

 private:
  MapService::Config LoadConfig() {
    MapService::Config config;
    config.data_dir = declare_parameter("data_dir", ".");
    config.max_bytes = static_cast<size_t>(declare_parameter("max_map_bytes", static_cast<int64_t>(config.max_bytes)));
    config.datum_tolerance_m = declare_parameter("datum_tolerance", config.datum_tolerance_m);
    config.datum_keep_m = declare_parameter("datum_keep", config.datum_keep_m);
    return config;
  }

  bool AtRest() const {
    return rests_ && std::chrono::steady_clock::now() - state_at_ < std::chrono::duration<double>(kStateMaxAge);
  }

  // Once a second while a docking station waits for its answer: the mower on its contacts knows which place is right.
  void LookAtDock() {
    if (!service_.DockFrameOpen()) {
      pose_sub_.reset();
      hardware_sub_.reset();
      params_sub_.reset();
      return;
    }
    if (!pose_sub_) {
      docked_ = false;
      pose_.reset();
      pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
          "localization/pose", 10, [this](mowbite_msgs::msg::RobotPose::ConstSharedPtr msg) { pose_ = msg; });
      params_sub_ = create_subscription<std_msgs::msg::String>(
          "bridge/params", LatchedQos(50), [this](std_msgs::msg::String::ConstSharedPtr msg) { OnParams(msg->data); });
      hardware_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
          "hw/status", 10, [this](mowbite_msgs::msg::HardwareStatus::ConstSharedPtr msg) {
            docked_ = msg->dock_contact && !msg->moving;
          });
      return;
    }
    const auto pose = std::exchange(pose_, nullptr);
    // After a start the heading is unknown: base_link may lie anywhere around the antenna, which position_accuracy
    // leaves out.
    const bool turned = pose && pose->heading_valid;
    if (!pose || !docked_ || pose->rtk_float || !pose->gnss_recent || !(pose->fix_age <= kFixMaxAge) ||
        (!turned && !antenna_lever_)) {
      service_.NotDocked();
      return;
    }
    service_.SetAtRest(AtRest());
    service_.OnDocked({pose->x, pose->y}, pose->position_accuracy, turned ? 0.0 : 2.0 * *antenna_lever_);
  }

  // The antenna from base_link, as the localization publishes the one it works with.
  void OnParams(const std::string& text) {
    const json parsed = json::parse(text, nullptr, false);
    if (!parsed.is_object() || parsed.value("node", json()) != "/xbot_positioning") return;
    const json params = parsed.value("params", json());
    if (!params.is_object()) return;
    const json x = params.value("antenna_offset_x", json()), y = params.value("antenna_offset_y", json());
    if (x.is_number() && y.is_number()) antenna_lever_ = std::hypot(x.get<double>(), y.get<double>());
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    json params;
    if (!request.params.empty()) params = json::parse(request.params, nullptr, false);
    std::optional<RpcOutcome> outcome;
    if (params.is_discarded()) {
      if (std::find(MapService::Methods().begin(), MapService::Methods().end(), request.method) !=
          MapService::Methods().end()) {
        outcome = mowbite_bridge::InvalidParams("The parameters are not valid JSON");
      }
    } else {
      service_.SetAtRest(AtRest());
      outcome = service_.Call(request.method, params);
    }
    // A method of another node, which answers it.
    if (!outcome) return;
    // map/json before the answer: the client needs its text for the next one.
    Flush();
    mowbite_bridge::PublishOutcome(request.id, *outcome, *response_pub_, *error_pub_);
  }

  // Sends what the service collected: log lines, the map, the status and, once the bridge listens, the events.
  void Flush() {
    for (const auto& notice : service_.TakeNotices()) {
      switch (notice.level) {
        case Notice::Level::kInfo: RCLCPP_INFO(get_logger(), "%s", notice.text.c_str()); break;
        case Notice::Level::kWarn: RCLCPP_WARN(get_logger(), "%s", notice.text.c_str()); break;
        case Notice::Level::kError: RCLCPP_ERROR(get_logger(), "%s", notice.text.c_str()); break;
      }
    }
    if (service_.TakeChanged()) {
      std_msgs::msg::String msg;
      msg.data = service_.map_text();
      map_pub_->publish(msg);
    }
    if (service_.TakeStatusChanged()) PublishStatus();
    if (service_.TakeGardenChanged()) {
      const Datum& datum = *service_.garden_datum();
      sensor_msgs::msg::NavSatFix msg;
      msg.header.stamp = now();
      msg.header.frame_id = "map";
      msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
      msg.latitude = datum.lat;
      msg.longitude = datum.lon;
      msg.altitude = datum.height;
      msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      garden_pub_->publish(msg);
    }
    for (auto& event : service_.TakeEvents()) pending_events_.push_back(std::move(event));
    if (!pending_events_.empty() && publish_pub_->get_subscription_count() > 0) {
      for (const auto& event : pending_events_) {
        mowbite_msgs::msg::MqttPublish msg;
        msg.topic = "events/json";
        msg.payload = mowbite_bridge::BuildEvent(event.type, event.details, now().seconds()).dump();
        publish_pub_->publish(msg);
      }
      pending_events_.clear();
    }
  }

  void PublishStatus() {
    const Status& status = service_.status();
    mowbite_msgs::msg::MapStatus msg;
    msg.datum_state = ToMsg(status.datum);
    msg.mowing_allowed = status.mowing_allowed;
    msg.reason = status.reason;
    msg.areas = static_cast<uint32_t>(status.areas);
    msg.docking_stations = static_cast<uint32_t>(status.docking_stations);
    msg.frame_open = status.frame_open;
    status_pub_->publish(msg);
  }

  MapService service_;
  std::vector<Event> pending_events_;
  std::map<std::string, bool> offers_planner_;
  bool rests_ = false;
  std::chrono::steady_clock::time_point state_at_;
  // Of the mower on the station, only while its place waits for an answer.
  bool docked_ = false;
  mowbite_msgs::msg::RobotPose::ConstSharedPtr pose_;
  std::optional<double> antenna_lever_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MapStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr error_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr garden_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr datum_sub_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr hold_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr hardware_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr params_sub_;
  rclcpp::Service<mowbite_msgs::srv::AddArea>::SharedPtr add_area_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetRecordedBody>::SharedPtr recorded_body_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetDock>::SharedPtr set_dock_srv_;
  rclcpp::Service<mowbite_msgs::srv::SetDatum>::SharedPtr set_datum_srv_;
  rclcpp::Service<mowbite_msgs::srv::ReplaceMap>::SharedPtr replace_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_map

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_map::MapNode)
