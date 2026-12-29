// Docking at the node: the legs for the follower, and docking by the dock marker (hw/dock_marker,
// localization/dock_pose, follower/dock_cmd_vel).
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <mowbite_msgs/msg/dock_hint.hpp>
#include <mowbite_msgs/msg/dock_marker.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include "logic_node.h"

namespace mowbite_logic {

using DockMarkerMsg = mowbite_msgs::msg::DockMarker;

void LogicNode::SetUpDocking() {
  // Latched by mowbite_sound and sent again once a second; without it docking does not start again by itself.
  docking_tone_sub_ = create_subscription<std_msgs::msg::Bool>(
      "sound/docking_tone", LatchedQos(1), [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        core_.Call<&LogicCore::OnDockingTone>(msg->data);
      });
  const bool by_wheels = core_.View().UndocksByWheels();
  if (by_wheels) {
    dock_pose_start_client_ = create_client<std_srvs::srv::Trigger>("localization/start_at_contacts");
  }
  if (core_.View().MarkerSource() || by_wheels) SetUpStationFrame();
  if (!core_.View().MarkerSource()) return;
  const auto volatile_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  marker_request_pub_ = create_publisher<std_msgs::msg::Empty>("hw/dock_marker_request", volatile_qos);
  hint_pub_ = create_publisher<mowbite_msgs::msg::DockHint>("logic/dock_hint", volatile_qos);
  // Measurements reach the core only while it wants them, so the journal stays small.
  marker_sub_ = create_subscription<DockMarkerMsg>(
      "hw/dock_marker", volatile_qos, [this](const DockMarkerMsg::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!core_.View().MarkerWanted()) return;
        DockMarkerSample sample;
        sample.time = MonotonicSeconds();
        sample.state = msg->state;
        sample.valid = msg->valid;
        sample.yaw_valid = msg->yaw_valid;
        sample.reason = msg->reason;
        core_.Call<&LogicCore::OnDockMarker>(sample);
      });
  marker_request_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { RequestMarker(); });
}

// The pose in the station frame for the core, only while it wants it, and the follower there.
void LogicNode::SetUpStationFrame() {
  dock_pose_sub_ = create_subscription<mowbite_msgs::msg::RobotPose>(
      "localization/dock_pose", 10, [this](const mowbite_msgs::msg::RobotPose::ConstSharedPtr& msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!core_.View().DockPoseWanted()) return;
          DockPoseSample pose;
          pose.time = MonotonicSeconds();
          pose.x = msg->x;
          pose.y = msg->y;
          pose.heading = msg->heading;
          pose.heading_valid = msg->heading_valid;
          pose.position_accuracy = msg->position_accuracy;
          pose.heading_accuracy = msg->heading_accuracy;
          pose.speed = msg->speed;
          core_.Call<&LogicCore::OnDockPose>(pose);
        }
        Step();
      });
  // The follower in the station frame reaches safety/drive only while the core drives a leg there.
  dock_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "follower/dock_cmd_vel", 10, [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
        bool active;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          active = core_.View().DockFollowerActive();
        }
        if (active) SendDrive(mowbite_msgs::msg::DriveCommand::SOURCE_DOCK, *msg);
      });
}

// Asks the localization for the pose in the station frame from the contacts. Called with the mutex held.
void LogicNode::SendStartDockPose() {
  const uint64_t seq = ++dock_pose_start_seq_;
  if (!dock_pose_start_client_ || !dock_pose_start_client_->service_is_ready()) {
    core_.Call<&LogicCore::OnDockPoseStarted>(false, "The localization does not offer localization/start_at_contacts");
    return;
  }
  dock_pose_start_sent_ = MonotonicSeconds();
  dock_pose_start_id_ = dock_pose_start_client_
                            ->async_send_request(
                                std::make_shared<std_srvs::srv::Trigger::Request>(),
                                [this, seq](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
                                  {
                                    std::lock_guard<std::mutex> lock(mutex_);
                                    // A late answer after the timeout is not the current one any more.
                                    if (seq != dock_pose_start_seq_ || !dock_pose_start_sent_) return;
                                    dock_pose_start_sent_.reset();
                                    const auto& r = f.get();
                                    core_.Call<&LogicCore::OnDockPoseStarted>(r->success, r->message);
                                  }
                                  Step();
                                })
                            .request_id;
}

// Called with the mutex held.
void LogicNode::ExpireStartDockPose(double now) {
  if (!dock_pose_start_sent_ || now - *dock_pose_start_sent_ <= dock_check_timeout_s_) return;
  dock_pose_start_client_->remove_pending_request(dock_pose_start_id_);
  dock_pose_start_sent_.reset();
  core_.Call<&LogicCore::OnDockPoseStarted>(false,
                                            "No answer from the localization (localization/start_at_contacts)");
}

// Asks for measurements every REQUEST_PERIOD_S while the core wants them, the first at once, each with the hint for
// the start of the estimate where the core has one.
void LogicNode::RequestMarker() {
  bool wanted;
  std::optional<DockStartHint> hint;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    wanted = core_.View().MarkerWanted();
    hint = core_.View().StartHint();
  }
  const double now = MonotonicSeconds();
  if (!wanted) {
    marker_requested_.reset();
    return;
  }
  if (marker_requested_ && now - *marker_requested_ < DockMarkerMsg::REQUEST_PERIOD_S) return;
  marker_requested_ = now;
  marker_request_pub_->publish(std_msgs::msg::Empty());
  if (!hint) return;
  mowbite_msgs::msg::DockHint msg;
  msg.heading_valid = hint->heading.has_value();
  msg.heading = hint->heading.value_or(0.0);
  msg.position_valid = hint->position.has_value();
  if (hint->position) {
    msg.x = hint->position->x;
    msg.y = hint->position->y;
    msg.position_accuracy = static_cast<float>(hint->position_accuracy);
  }
  hint_pub_->publish(msg);
}

// Whether rpc.methods lists a command: docking.start only with charging contacts, docking.test also with a marker.
bool LogicNode::Offered(const std::string& command) const {
  if (command == "docking.start" || command == "undocking.start") return core_.View().CanDock();
  if (command == "docking.test") return core_.View().CanDock() && core_.View().MarkerSource();
  if (command.rfind("manual_mowing.", 0) == 0) return core_.View().ManualOffered();
  return true;
}

// What drives a line without the planner needs, as docking.test: the follower, free of the last way. Called with the
// mutex held.
Reason LogicNode::FollowProblemLocked() const {
  if (!follow_client_->action_server_is_ready()) return Reason("FOLLOWER_MISSING", "The follower is not running");
  if (drive_.active || job_plan_.active || job_cut_.active) {
    return Reason("STILL_STOPPING", "The last drive is still stopping, try again in a moment");
  }
  return {};
}

// The next leg of docking, once nothing else is on its way. Called with the mutex held.
void LogicNode::PumpDocking() {
  if (drive_.active || job_plan_.active || job_cut_.active) return;
  if (auto leg = core_.Call<&LogicCore::TakeDockingLeg>()) SendDockingLeg(*leg);
}

// The way to the docking station over the drivable areas, or a line for the follower: besides the drivable areas
// base_link may be in the corridor along it, if it has one. In the station frame the corridor is all there is.
// Called with the mutex held.
void LogicNode::SendDockingLeg(const DockingLeg& leg) {
  if (leg.kind == DockingLeg::Kind::kApproach) {
    const Reason why = PlanWay(Purpose::kDock, WayGoal{leg.goal.x, leg.goal.y, leg.goal.heading});
    if (!why.empty()) {
      core_.Call<&LogicCore::OnDockingLegEnded>(LegEnd::kFailed, why);
      return;
    }
    RCLCPP_INFO(get_logger(), "Docking: the way to (%.2f, %.2f) in front of the docking station", leg.goal.x,
                leg.goal.y);
    return;
  }
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  const bool station = leg.frame == LegFrame::kDock;
  if (!station) {
    // Getting free starts where the mower stands, the other legs lead onto the station or off it.
    const bool free = leg.kind == DockingLeg::Kind::kEscape;
    planner_.TransitAreas(&drivable, &obstacles, "", &hard, free ? OutOfHere() : OutOfStation());
  }
  FollowPath::Goal goal;
  goal.frame = station ? FollowPath::Goal::FRAME_DOCK : FollowPath::Goal::FRAME_MAP;
  for (const auto& p : leg.poses) goal.poses.push_back(PoseAt(p.x, p.y, p.heading));
  goal.start_index = 0;
  ToFollowAreas(drivable, obstacles, hard).PutInto(&goal);
  if (!leg.corridor.empty()) goal.allowed_areas.push_back(ToPolygon(leg.corridor));
  goal.max_speed = static_cast<float>(leg.speed);
  goal.stall_time = static_cast<float>(leg.stall_time);
  goal.straight = leg.straight;
  goal.reverse = leg.reverse;
  goal.end_tolerance = static_cast<float>(leg.end_tolerance);
  goal.max_cross_track = static_cast<float>(leg.max_cross_track);
  drive_ = Drive();
  drive_.purpose = Purpose::kDock;
  drive_.seq = ++drive_seq_;
  drive_.active = true;
  drive_.sent = MonotonicSeconds();
  const auto& from = leg.poses.front();
  const auto& to = leg.poses.back();
  // A leg without a speed of its own drives at the follower's.
  char speed[24] = "";
  if (leg.speed > 0) std::snprintf(speed, sizeof(speed), " at %.2f m/s", leg.speed);
  char text[128];
  std::snprintf(text, sizeof(text), "%s, %.2f m %s to (%.2f, %.2f)%s%s", DockingLegName(leg.kind),
                std::hypot(to.x - from.x, to.y - from.y), leg.reverse ? "backwards" : "forwards", to.x, to.y, speed,
                station ? " in the station frame" : "");
  SendFollow(goal, text);
}

// What docking learned from before the restart; a file that cannot be read starts with nothing learned.
void LogicNode::RestoreDockLearner() {
  if (data_dir_.empty()) return;
  dock_learner_path_ = data_dir_ + "/" + DockLearner::kFile;
  std::string text;
  std::string error;
  const mowbite_hold::FileRead read = mowbite_hold::ReadSmallFile(dock_learner_path_, 16384, &text, &error);
  if (read == mowbite_hold::FileRead::kMissing) return;
  if (read != mowbite_hold::FileRead::kText) {
    RCLCPP_ERROR(get_logger(), "%s cannot be read%s", dock_learner_path_.c_str(),
                 error.empty() ? "" : (": " + error).c_str());
    return;
  }
  core_.Call<&LogicCore::RestoreDockLearner>(json::parse(text, nullptr, false));
  dock_learner_saved_ = core_.View().DockLearnerNow().version();
}

// docking_learned.json follows the learner of the core; a write that failed is queued again. Without the mutex.
void LogicNode::SaveDockLearnerIfChanged() {
  if (dock_learner_path_.empty() || !writer_) return;
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const DockLearner& learner = core_.View().DockLearnerNow();
    if (learner.version() == dock_learner_saved_ && !dock_learner_failed_.exchange(false)) return;
    dock_learner_saved_ = learner.version();
    text = learner.ToJson().dump();
  }
  writer_->Submit(dock_learner_path_, std::move(text));
}

// docking.history {limit?: 1 to 50, default 50}: the newest tries, oldest first.
void LogicNode::OnDockingHistory(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!ReadMethodParams(request, &params)) return;
  int64_t limit = static_cast<int64_t>(DockingHistory::kMaxTries);
  if (params.contains("limit")) {
    if (!params["limit"].is_number_integer() || params["limit"].get<int64_t>() < 1 ||
        params["limit"].get<int64_t>() > static_cast<int64_t>(DockingHistory::kMaxTries)) {
      PublishRpcError(request.id, mowbite_msgs::msg::RpcError::ERROR_INVALID_PARAMS, "limit is 1 to 50");
      return;
    }
    limit = params["limit"].get<int64_t>();
  }
  json tries = json::array();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& all = core_.View().DockingHistoryNow().tries();
    const size_t skip = all.size() > static_cast<size_t>(limit) ? all.size() - static_cast<size_t>(limit) : 0;
    for (size_t i = skip; i < all.size(); i++) tries.push_back(all[i]);
  }
  mowbite_msgs::msg::RpcResponse msg;
  msg.id = request.id;
  msg.result = json{{"tries", std::move(tries)}}.dump();
  rpc_response_pub_->publish(msg);
}

void LogicNode::OnDockingLearned(const mowbite_msgs::msg::RpcRequest& request) {
  mowbite_msgs::msg::RpcResponse msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.result = core_.View().DockingLearned().dump();
  }
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

void LogicNode::OnDockingLearnedReset(const mowbite_msgs::msg::RpcRequest& request) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::ResetDockLearner>();
  }
  RCLCPP_INFO(get_logger(), "docking.learned_reset: what docking learned at the station is forgotten");
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = json::object().dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
  Step();
}

}  // namespace mowbite_logic
