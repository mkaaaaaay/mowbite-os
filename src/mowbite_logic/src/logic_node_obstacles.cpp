// The hold for obstacles at the node: obstacles/status and obstacles/local_status into the core, logic/drive_gate for
// the follower and obstacles/action for the list of mowbite_obstacles; driving around objects.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <mowbite_msgs/msg/dock_marker.hpp>
#include <std_msgs/msg/empty.hpp>

#include "logic_node.h"

namespace mowbite_logic {

namespace {

// The gate goes out this often; the follower stands once it is older than its gate_timeout.
constexpr auto kGatePeriod = std::chrono::milliseconds(100);

using DockMarkerMsg = mowbite_msgs::msg::DockMarker;

ObstacleSample ToSample(const mowbite_msgs::msg::ObstacleStatus& msg) {
  ObstacleSample sample;
  sample.sight = msg.sight;
  sample.slow = msg.slow;
  sample.watch_sight = msg.watch_sight;
  sample.watch_reason = msg.watch_reason;
  sample.watch_source = msg.watch_source;
  for (const auto& track : msg.tracks) {
    sample.tracks.push_back({track.id, track.kind, track.confirmed, track.in_view, static_cast<double>(track.ahead),
                             track.zone, track.x, track.y, static_cast<double>(track.radius),
                             static_cast<double>(track.sigma), static_cast<double>(track.behind),
                             track.zone_behind});
  }
  return sample;
}

}  // namespace

void LogicNode::SetUpObstacles() {
  gate_pub_ = create_publisher<mowbite_msgs::msg::DriveGate>("logic/drive_gate", 10);
  obstacle_action_pub_ = create_publisher<mowbite_msgs::msg::ObstacleAction>("obstacles/action", 10);
  obstacle_sensitivity_pub_ = create_publisher<std_msgs::msg::String>("hw/obstacle_sensitivity", LatchedQos(1));
  TellObstacleSensitivityLocked();
  obstacle_sub_ = create_subscription<mowbite_msgs::msg::ObstacleStatus>(
      "obstacles/status", 10, [this](const mowbite_msgs::msg::ObstacleStatus& msg) { OnObstacleStatus(msg); });
  local_obstacles_sub_ = create_subscription<mowbite_msgs::msg::ObstacleStatus>(
      "obstacles/local_status", 10, [this](const mowbite_msgs::msg::ObstacleStatus& msg) { OnLocalObstacles(msg); });
  // From the timer of this node: while the logic hangs, no gate goes out and the follower stands.
  gate_timer_ = create_wall_timer(kGatePeriod, [this] {
    std::lock_guard<std::mutex> lock(mutex_);
    PublishGateLocked();
    RequestWatchLocked();
  });
  const auto volatile_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  watch_request_pub_ = create_publisher<std_msgs::msg::Empty>("hw/rear_watch_request", volatile_qos);
}

// hw/rear_watch_request every REQUEST_PERIOD_S of DockMarker.msg while the core wants the watch sensors, the first at
// once. Called with the mutex held.
void LogicNode::RequestWatchLocked() {
  if (!core_.View().WatchWanted()) {
    watch_requested_.reset();
    return;
  }
  const double now = MonotonicSeconds();
  if (watch_requested_ && now - *watch_requested_ < DockMarkerMsg::REQUEST_PERIOD_S) return;
  watch_requested_ = now;
  watch_request_pub_->publish(std_msgs::msg::Empty());
}

void LogicNode::OnObstacleStatus(const mowbite_msgs::msg::ObstacleStatus& msg) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::OnObstacleStatus>(ToSample(msg), MonotonicSeconds());
    PublishGateLocked();
  }
  Step();
}

// The next tick of the alignment counts with it; off a station by the wheels it moves the gate.
void LogicNode::OnLocalObstacles(const mowbite_msgs::msg::ObstacleStatus& msg) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.Call<&LogicCore::OnLocalObstacles>(ToSample(msg), MonotonicSeconds());
    PublishGateLocked();
  }
  Step();
}

// Called with the mutex held.
void LogicNode::PublishGateLocked() {
  mowbite_msgs::msg::DriveGate msg;
  msg.header.stamp = now();
  msg.go = core_.View().GateGo();
  msg.slow = core_.View().GateSlow();
  msg.back = core_.View().GateBack();
  msg.on = core_.View().GateOn();
  gate_pub_->publish(msg);
}

// Called without the mutex.
void LogicNode::PublishObstacleNotes(const std::vector<Effect>& effects) {
  for (const auto& effect : effects) {
    const auto* note = std::get_if<ObstacleNote>(&effect);
    if (!note) continue;
    mowbite_msgs::msg::ObstacleAction msg;
    msg.track_id = note->track_id;
    msg.action = note->action;
    msg.keep_out_r = static_cast<float>(note->keep_out_r);
    msg.left_out = static_cast<float>(note->left_out);
    msg.area_id = note->area_id;
    msg.area_name = note->area_name;
    obstacle_action_pub_->publish(msg);
  }
}

// Called with the mutex held, or before the node runs.
void LogicNode::ApplyObstacleModeLocked() {
  core_.Call<&LogicCore::SetObstacleMode>(static_cast<int>(logic_params_.Get("obstacle_mode")), obstacle_mode_max_);
}

// Called with the mutex held, or before the node runs.
void LogicNode::TellObstacleSensitivityLocked() {
  if (!obstacle_sensitivity_pub_) return;
  std_msgs::msg::String msg;
  msg.data = mowbite_api::EffectiveObstacleSensitivity(static_cast<int>(logic_params_.Get("obstacle_sensitivity")),
                                                       obstacle_sensitivities_);
  if (msg.data == obstacle_sensitivity_told_) return;
  obstacle_sensitivity_told_ = msg.data;
  obstacle_sensitivity_pub_->publish(msg);
}

// Called with the mutex held.
LogicNode::FollowPath::Goal LogicNode::Gated(const FollowPath::Goal& goal) const {
  FollowPath::Goal gated = goal;
  gated.gate = core_.View().GateWanted();
  gated.ask_back = core_.View().Mowing();
  return gated;
}

std::vector<geometry_msgs::msg::Polygon> LogicNode::CirclePolygons(bool inner) const {
  std::vector<geometry_msgs::msg::Polygon> rings;
  for (const auto& circle : core_.View().Circles()) rings.push_back(ToPolygon(KeepOutRing(circle, inner)));
  return rings;
}

void LogicNode::Detour(const JobStep& step) {
  WayGoal goal{step.goal.x, step.goal.y, step.goal.heading};
  goal.only_area = step.area_id;
  goal.max_speed = core_.View().AvoidSpeed();
  Reason why = PlanWay(Purpose::kApproach, goal);
  if (!why.empty()) {
    if (why.code == "TRANSIT_FAILED") why.code = "APPROACH_FAILED";
    core_.Call<&LogicCore::OnLegEnded>(LegEnd::kFailed, 0, why);
    return;
  }
  RCLCPP_INFO(get_logger(), "Mowing: around the obstacle to (%.2f, %.2f), the blade %s", step.goal.x, step.goal.y,
              step.area_id.empty() ? "off" : "on");
}

// Straight along the heading of the path: backwards out of where a path of the job got stuck (kBack), or ahead or back
// to get free for a turn (kEscape; backwards when the path leads behind its heading, on an arc ahead when its poses
// turn). G41: at most the docking speed,
// stands no longer than undock_stall_time; within the drivable areas, kept out of what the path kept out of. Called
// with the mutex held.
void LogicNode::BackOut(const JobPath& path, Purpose purpose) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  const Reason why = planner_.TransitAreas(&drivable, &obstacles, "", &hard, OutOfHere());
  if (!why.empty()) {
    core_.Call<&LogicCore::OnLegEnded>(LegEnd::kFailed, 0, why);
    return;
  }
  FollowPath::Goal goal;
  for (const JobPose& p : path.poses) goal.poses.push_back(PoseAt(p.x, p.y, p.heading));
  goal.start_index = 0;
  ToFollowAreas(drivable, obstacles, hard).PutInto(&goal);
  const auto circles = CirclePolygons(true);
  goal.obstacles.insert(goal.obstacles.end(), circles.begin(), circles.end());
  const double speed = core_.View().BackSpeed();
  goal.max_speed = static_cast<float>(speed);
  goal.stall_time = static_cast<float>(core_.View().BackStallTime());
  const JobPose& first = path.poses.front();
  const JobPose& end = path.poses.back();
  // An arc to get free steers along its poses; the rest goes straight along the heading.
  const double turned = std::atan2(std::sin(end.heading - first.heading), std::cos(end.heading - first.heading));
  goal.straight = std::fabs(turned) < 1e-6;
  goal.reverse = (end.x - first.x) * std::cos(first.heading) + (end.y - first.y) * std::sin(first.heading) < 0;
  drive_ = Drive();
  drive_.purpose = purpose;
  drive_.seq = ++drive_seq_;
  drive_.active = true;
  drive_.sent = MonotonicSeconds();
  char text[96];
  const char* way = goal.straight ? (goal.reverse ? "straight back" : "straight ahead")
                                  : (turned > 0 ? "on an arc to the left" : "on an arc to the right");
  std::snprintf(text, sizeof(text), "%.2f m %s to (%.2f, %.2f) at %.2f m/s", std::hypot(end.x - first.x, end.y - first.y),
                way, end.x, end.y, speed);
  SendFollow(goal, text);
}

// Asks the follower for the ways to get unstuck from the pose of step, kept out of what a leg to get free keeps out
// of (BackOut); its answer goes to the core, also when it fails or does not come (ExpirePlans). Called with the mutex
// held.
void LogicNode::AskStuckWays(const JobStep& step) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  Reason why = planner_.TransitAreas(&drivable, &obstacles, "", &hard, OutOfHere());
  if (why.empty() && !ways_out_client_->service_is_ready()) {
    why = Reason("FOLLOWER_MISSING", "the follower is not running");
  }
  if (!why.empty()) {
    StuckWaysAnswer failed;
    failed.message = why.message;
    core_.Call<&LogicCore::OnStuckWays>(failed);
    return;
  }
  auto ask = std::make_shared<WaysOut::Request>();
  ask->pose = PoseAt(step.goal.x, step.goal.y, step.goal.heading);
  ToFollowAreas(drivable, obstacles, hard).PutInto(ask.get());
  ask->obstacles = CirclePolygons(true);
  Ring body;
  for (const auto& p : geometry_.BodyOutline()) body.push_back({p[0], p[1]});
  ask->body = ToPolygon(body);
  ask->stuck_m = static_cast<float>(core_.View().BackDistance());
  stuck_ask_ = StuckAsk();
  stuck_ask_.active = true;
  stuck_ask_.seq = ++drive_seq_;
  stuck_ask_.sent = MonotonicSeconds();
  const uint64_t seq = stuck_ask_.seq;
  stuck_ask_.request_id = ways_out_client_
                               ->async_send_request(ask,
                                                    [this, seq](rclcpp::Client<WaysOut>::SharedFuture f) {
                                                      OnStuckWays(seq, *f.get());
                                                    })
                               .request_id;
}

void LogicNode::OnStuckWays(uint64_t seq, const WaysOut::Response& response) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stuck_ask_.active || seq != stuck_ask_.seq) return;
    stuck_ask_ = StuckAsk();
    StuckWaysAnswer answer;
    answer.ok = response.success;
    answer.message = response.message;
    if (response.escape.size() != response.escape_curve.size()) {
      answer.ok = false;
      answer.message = "the ways and their curves do not go together";
    }
    for (size_t i = 0; answer.ok && i < response.escape.size(); ++i) {
      answer.ways.push_back({response.escape[i], response.escape_curve[i]});
    }
    if (answer.ok) {
      RCLCPP_INFO(get_logger(), "Mowing: %zu way(s) to get unstuck", answer.ways.size());
    } else {
      RCLCPP_WARN(get_logger(), "Mowing: no ways to get unstuck: %s", answer.message.c_str());
    }
    core_.Call<&LogicCore::OnStuckWays>(answer);
  }
  Step();
}

void LogicNode::CutJobPlan(const JobStep& step) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  Reason why = planner_.TransitAreas(&drivable, &obstacles, step.area_id);
  if (why.empty() && !cut_client_->service_is_ready()) why = PlannerMissing();
  if (!why.empty()) {
    CutAnswer failed;
    failed.code = why.code;
    failed.message = why.message;
    core_.Call<&LogicCore::OnCutAnswer>(failed);
    return;
  }
  const RobotStateData state = core_.View().RobotState();
  auto request = std::make_shared<CutPlan::Request>();
  request->start = PoseAt(state.pose_x, state.pose_y, state.pose_heading);
  request->path.header.frame_id = "map";
  job_cut_ = JobCut();
  // Each path a section: no piece goes across the end of one.
  for (const auto& path : step.paths) {
    job_cut_.offsets.push_back(request->path.poses.size());
    request->section_start.push_back(static_cast<uint32_t>(request->path.poses.size()));
    for (const auto& p : path.poses) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.pose = PoseAt(p.x, p.y, p.heading);
      request->path.poses.push_back(pose);
    }
  }
  request->from_pose = static_cast<uint32_t>(step.start_index);
  for (const auto& ring : drivable) request->drivable_areas.push_back(ToPolygon(ring));
  for (const auto& ring : obstacles) request->obstacles.push_back(ToPolygon(ring));
  // The way around keeps out of the outer circles, a lane passing straight only of the inner ones.
  for (const auto& circle : step.circles) {
    request->temporary_obstacles.push_back(ToPolygon(KeepOutRing(circle)));
    request->temporary_passing.push_back(ToPolygon(KeepOutRing(circle, true)));
  }
  request->max_outside = transit_max_outside_;
  job_cut_.active = true;
  job_cut_.seq = ++drive_seq_;
  job_cut_.sent = MonotonicSeconds();
  const uint64_t seq = job_cut_.seq;
  job_cut_.request_id =
      cut_client_
          ->async_send_request(request,
                               [this, seq](rclcpp::Client<CutPlan>::SharedFuture f) { OnCutPlan(seq, *f.get()); })
          .request_id;
  RCLCPP_INFO(get_logger(), "Mowing: cutting the plan by %zu obstacles", step.circles.size());
}

void LogicNode::OnCutPlan(uint64_t seq, const CutPlan::Response& response) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!job_cut_.active || seq != job_cut_.seq) return;
    const std::vector<size_t> offsets = job_cut_.offsets;
    job_cut_ = JobCut();
    CutAnswer answer;
    answer.ok = response.success;
    answer.code = response.code;
    answer.message = response.message;
    // Back to the paths: the number from the first one of the request and the poses in it.
    for (size_t i = 0; i < response.piece_first.size() && i < response.piece_last.size(); ++i) {
      const size_t first = response.piece_first[i];
      const auto section = std::upper_bound(offsets.begin(), offsets.end(), first) - offsets.begin() - 1;
      if (section < 0) continue;
      const size_t at = offsets[static_cast<size_t>(section)];
      answer.pieces.push_back({static_cast<int>(section), first - at, response.piece_last[i] - at});
    }
    if (answer.ok) {
      RCLCPP_INFO(get_logger(), "Mowing: the plan cut: %s", response.message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Mowing: cutting the plan failed: %s (%s)", response.code.c_str(),
                  response.message.c_str());
    }
    core_.Call<&LogicCore::OnCutAnswer>(answer);
  }
  Step();
}

}  // namespace mowbite_logic
