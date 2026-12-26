// Plans at the node: the request for a coverage plan and its answer, the answer for a way (PlanTransit) with the
// follower's ways to get free where the planner refuses the start, and those that wait too long.
#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "logic_node.h"

namespace mowbite_logic {

namespace {

// An override for the planner, typed by its value (int an integer, double a double).
template <typename T>
rcl_interfaces::msg::Parameter Override(const std::string& name, T value) {
  return rclcpp::Parameter(name, value).to_parameter_msg();
}

// s the follower has for the ways to get free (WaysOut) before the refusal of the planner counts as it came.
constexpr double kWaysOutTimeoutS = 5.0;

// TRANSIT_FAILED with the code of the planner as cause and what the user can do about it.
Reason TransitFailed(const std::string& code, const std::string& message) {
  std::string remedy;
  if (code == "NO_WAY") remedy = ": record the areas or a navigation area wider where it drives, obstacle areas off it";
  if (code == "START_OUTSIDE") remedy = ": drive the mower into an area";
  if (code == "GOAL_OUTSIDE") remedy = ": record the area or a navigation area up to the goal, around a docking station";
  Reason why("TRANSIT_FAILED", "Transit planning failed: " + message + remedy);
  if (!code.empty()) why.With("cause", code);
  return why;
}

}  // namespace

// The straight ways off and onto the station may cross an inactive area the station stands in.
TransitRules LogicNode::OutOfStation() const {
  TransitRules rules;
  if (const std::optional<DockPose> dock = planner_.Dock()) rules.out_of = Point2{dock->x, dock->y};
  return rules;
}

// Off an inactive area the mower stands on.
TransitRules LogicNode::OutOfHere() const {
  TransitRules rules;
  const RobotStateData state = core_.View().RobotState();
  if (core_.View().OnInactive()) rules.out_of = Point2{state.pose_x, state.pose_y};
  return rules;
}

Reason LogicNode::StandsOnInactive() {
  return Reason("TRANSIT_FAILED", "The mower stands on an inactive area without a way off it: drive the mower into an "
                                  "area, or set the area to active")
      .With("cause", "START_OUTSIDE");
}

// Plans the way to the goal over the drivable areas, which the follower then drives (OnTransit): a drive of the user,
// the approach to a path of the job or to the docking station. From an inactive area it first goes to the nearest place
// beside it and is planned anew there (EndDrive). Empty, or why not. Called with the mutex held.
Reason LogicNode::PlanWay(Purpose purpose, const WayGoal& goal) {
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  const RobotStateData state = core_.View().RobotState();
  TransitRules rules = OutOfHere();
  rules.blade = !goal.only_area.empty();
  const bool leave = rules.out_of.has_value();
  Reason why = planner_.TransitAreas(&drivable, &obstacles, goal.only_area, &hard, rules);
  if (!why.empty()) return why;
  if (!transit_client_->service_is_ready()) return PlannerMissing();
  Drive drive;
  if (leave) {
    std::vector<Ring> keep_out = obstacles;
    if (Ring station = StationRing(); !station.empty()) keep_out.push_back(std::move(station));
    for (const auto& circle : core_.View().Circles()) keep_out.push_back(KeepOutRing(circle));
    if (!goal.left_inactive) {
      drive.exits = ExitPoints(state.pose_x, state.pose_y, planner_.InactiveAreas(), drivable, keep_out,
                               geometry_.TurningRadius());
    }
    if (drive.exits.empty()) return StandsOnInactive();
    drive.onward = goal;
    drive.onward->left_inactive = true;
  }
  drive.purpose = purpose;
  drive.max_speed = static_cast<float>(goal.max_speed);
  drive.active = true;
  drive.in_area = rules.blade;
  drive.start = PoseAt(state.pose_x, state.pose_y, state.pose_heading);
  drive.start_heading = state.pose_heading;
  drive.areas = ToFollowAreas(drivable, obstacles, hard);
  auto plan = TransitQuestion(drive.start, PoseAt(goal.x, goal.y, goal.heading), drivable, obstacles);
  plan->use_goal_heading = goal.use_heading;
  if (rules.blade) MowsOnTheWay(plan.get());
  // The way home alone may first go on along the lane the mower stands on, where the core allows it.
  if (purpose == Purpose::kDock && !leave) {
    for (const JobPose& pose : core_.View().DriveOnPoses()) {
      plan->drive_on.push_back(PoseAt(pose.x, pose.y, pose.heading));
    }
  }
  drive.drive_on = !plan->drive_on.empty();
  drive_ = std::move(drive);
  AddKeepOuts(plan.get());
  drive_.asked = MonotonicSeconds();
  if (leave) {
    drive_.exit_plan = plan;
    AskNextExit();
  } else {
    AskTransit(plan);
  }
  return {};
}

std::shared_ptr<LogicNode::PlanTransit::Request> LogicNode::TransitQuestion(const geometry_msgs::msg::Pose& start,
                                                                            const geometry_msgs::msg::Pose& goal,
                                                                            const std::vector<Ring>& drivable,
                                                                            const std::vector<Ring>& obstacles) const {
  auto plan = std::make_shared<PlanTransit::Request>();
  plan->start = start;
  plan->goal = goal;
  plan->use_goal_heading = true;
  for (const auto& ring : drivable) plan->drivable_areas.push_back(ToPolygon(ring));
  for (const auto& ring : obstacles) plan->obstacles.push_back(ToPolygon(ring));
  plan->max_outside = transit_max_outside_;
  return plan;
}

// Sends the question for the way of the current drive to the planner. Called with the mutex held.
void LogicNode::AskTransit(const std::shared_ptr<PlanTransit::Request>& plan) {
  drive_.seq = ++drive_seq_;
  drive_.planning = true;
  drive_.sent = MonotonicSeconds();
  const uint64_t seq = drive_.seq;
  drive_.request_id =
      transit_client_
          ->async_send_request(plan,
                               [this, seq](rclcpp::Client<PlanTransit>::SharedFuture f) { OnTransit(seq, *f.get()); })
          .request_id;
}

// Asks for the way to the next place beside the inactive area the mower stands on; false when none is left. Called with
// the mutex held.
bool LogicNode::AskNextExit() {
  if (drive_.exits.empty()) return false;
  const Point2 exit = drive_.exits.front();
  drive_.exits.erase(drive_.exits.begin());
  auto plan = std::make_shared<PlanTransit::Request>(*drive_.exit_plan);
  plan->goal = PoseAt(exit.x, exit.y, 0.0);
  plan->use_goal_heading = false;
  AskTransit(plan);
  RCLCPP_INFO(get_logger(), "%s: off the inactive area to (%.2f, %.2f) first", PurposeName(drive_.purpose), exit.x,
              exit.y);
  return true;
}

void LogicNode::OnTransit(uint64_t seq, const PlanTransit::Response& response) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (seq != drive_.seq || !drive_.planning) return;
    drive_.planning = false;
    if (!response.success && drive_.onward) {
      // Another place beside the inactive area may be reached where this one is not.
      if (response.code == "NOT_READY" || !AskNextExit()) {
        const Reason why =
            response.code == "NOT_READY" ? TransitFailed(response.code, response.message) : StandsOnInactive();
        EndDrive(false, why, FollowPath::Result::REASON_INVALID, 0);
      }
    } else if (!response.success) {
      drive_.no_way = NoWayThere(response.code, drive_.in_area);
      const Reason refused = TransitFailed(response.code, response.message);
      // A start refused on a way of the job or home: the follower's answer ends the drive (OnWaysOut).
      if (response.code != "START_OUTSIDE" || !AskWaysOut(refused)) {
        EndDrive(false, refused, FollowPath::Result::REASON_INVALID, 0);
      }
    } else if (!DriveOnAnswerFits(response.drive_on_length, drive_.drive_on && core_.View().DriveOnAllowed())) {
      // Never driven: only the core allows a drive-on, by the poses of the request and still when the answer comes.
      char text[96];
      std::snprintf(text, sizeof(text), "a drive-on of %.2f m that is not allowed", response.drive_on_length);
      EndDrive(false, TransitFailed("INTERNAL", text), FollowPath::Result::REASON_INVALID, 0);
    } else if (const std::string station = StationProblem(response, drive_.station, drive_.start_heading);
               !station.empty()) {
      // G67, never driven: the way is checked here again, whatever the planner made of the station.
      EndDrive(false, TransitFailed("INTERNAL", "a way into the docking station, " + station),
               FollowPath::Result::REASON_INVALID, 0);
    } else if (response.path.poses.empty()) {
      // Already there; the planner says so in its message.
      RespondDrive(drive_.header, true, "already there: " + response.message);
      drive_.header.reset();
      EndDrive(true, Reason("ALREADY_THERE", "Already there"), FollowPath::Result::REASON_DONE, 0);
    } else {
      FollowPath::Goal goal;
      for (const auto& pose : response.path.poses) goal.poses.push_back(pose.pose);
      drive_.areas.PutInto(&goal);
      goal.obstacles = drive_.obstacles;
      goal.max_speed = drive_.max_speed;
      char text[96];
      if (response.drive_on_length > 0) {
        std::snprintf(text, sizeof(text), "driving %.1f m, the first %.2f m on along the lane", response.path_length,
                      response.drive_on_length);
      } else {
        std::snprintf(text, sizeof(text), "driving %.1f m", response.path_length);
      }
      SendFollow(goal, text);
    }
  }
  Step();
}

// Where the planner refused the start of the current way (START_OUTSIDE), asks the follower whether the body is out
// of its room there and for the ways back into it; its answer ends the drive (OnWaysOut). False when it is not asked:
// a drive of the user (drive_to gets nobody free), no follower. Called with the mutex held.
bool LogicNode::AskWaysOut(const Reason& refused) {
  if (drive_.purpose != Purpose::kApproach && drive_.purpose != Purpose::kDock) return false;
  if (!ways_out_client_->service_is_ready()) return false;
  auto ask = std::make_shared<WaysOut::Request>();
  ask->pose = drive_.start;
  drive_.areas.PutInto(ask.get());
  ask->obstacles = drive_.obstacles;
  Ring body;
  for (const auto& p : geometry_.BodyOutline()) body.push_back({p[0], p[1]});
  ask->body = ToPolygon(body);
  drive_.refused = refused;
  drive_.sent = MonotonicSeconds();
  const uint64_t seq = drive_.seq;
  drive_.request_id =
      ways_out_client_
          ->async_send_request(ask, [this, seq](rclcpp::Client<WaysOut>::SharedFuture f) { OnWaysOut(seq, *f.get()); })
          .request_id;
  return true;
}

// Ends the drive the planner refused the start of: with the follower's ways to get free where it found the body out
// of its room, else as the planner refused it.
void LogicNode::OnWaysOut(uint64_t seq, const WaysOut::Response& response) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (seq != drive_.seq || !drive_.refused) return;
    Reason why = *drive_.refused;
    if (response.success && response.outside) AddStartWays(&why, response.escape, response.escape_curve);
    if (!response.success) {
      RCLCPP_WARN(get_logger(), "No ways to get free from the follower: %s", response.message.c_str());
    }
    EndDrive(false, why, FollowPath::Result::REASON_INVALID, 0);
  }
  Step();
}

void LogicNode::OnMowingPlan(const mowbite_msgs::msg::RpcRequest& request) {
  json params;
  if (!request.params.empty()) {
    params = json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      PublishRpcError(request.id, kPlanInvalidParams, "The parameters are not valid JSON");
      return;
    }
  }
  PlanQuestion question;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    question = planner_.Prepare(params);
  }
  if (!question.ok) {
    PublishRpcError(request.id, question.code, question.message);
    return;
  }
  if (!plan_client_->service_is_ready()) {
    PublishRpcError(request.id, kPlanInternal, "The planner is not running");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const uint64_t seq = ++plan_seq_;
  auto& pending = pending_plans_[seq];
  pending.rpc_id = request.id;
  pending.question = question;
  SendPlan(seq, pending);
  pending.retry.first = pending.sent;
}

void LogicNode::SendPlan(uint64_t seq, PendingPlan& pending) {
  pending.sent = MonotonicSeconds();
  pending.retry.retry_at = 0;
  auto plan = ToServiceRequest(pending.question.request);
  // An outline of the request is no area of the map: the planner shows it with the stored settings, nothing mows it.
  if (pending.question.area_id.empty()) plan->overrides.push_back(Override("preview", true));
  pending.request_id =
      plan_client_
          ->async_send_request(
              plan, [this, seq](rclcpp::Client<mowbite_planner_interfaces::srv::PlanCoverage>::SharedFuture f) {
                OnPlanAnswer(seq, *f.get());
              })
          .request_id;
}

void LogicNode::OnPlanAnswer(uint64_t seq, const mowbite_planner_interfaces::srv::PlanCoverage::Response& response) {
  PendingPlan pending;
  const CoverageAnswer answer = ToAnswer(response);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = pending_plans_.find(seq);
    // Late: the request has timed out and was answered with an error.
    if (it == pending_plans_.end()) return;
    if (it->second.retry.Wait(answer, MonotonicSeconds())) {
      if (it->second.sent == it->second.retry.first) {
        RCLCPP_INFO(get_logger(), "mowing.plan: the planner is not ready (%s), asking again every %.0f s",
                    answer.message.c_str(), kNotReadyRetryS);
      }
      return;
    }
    pending = std::move(it->second);
    pending_plans_.erase(it);
  }
  if (!answer.success) {
    RCLCPP_WARN(get_logger(), "mowing.plan: the planner failed: %s", answer.message.c_str());
    PublishRpcError(pending.rpc_id, kPlanInternal, "coverage planning failed: " + answer.message);
    return;
  }
  const json result = planner_.Result(pending.question, answer);
  RCLCPP_INFO(get_logger(), "mowing.plan %s: %zu paths from %zu poses in %.1f s", pending.question.area_id.c_str(),
              result["paths"].size(), answer.poses.size(), MonotonicSeconds() - pending.sent);
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = result.dump();
  msg.id = pending.rpc_id;
  rpc_response_pub_->publish(msg);
}

// first: when the area was first asked for, below 0 for now. Called with the mutex held.
void LogicNode::PlanJobArea(const std::string& area_id, double first) {
  PlanQuestion question = planner_.Prepare(json{{"area_id", area_id}});
  question.request.angle_offset_deg = core_.View().PlanAngle();
  if (!question.ok) {
    core_.Call<&LogicCore::OnJobPlanFailed>(Reason("PLANNING_FAILED", question.message));
    return;
  }
  if (!plan_client_->service_is_ready()) {
    core_.Call<&LogicCore::OnJobPlanFailed>(PlannerMissing());
    return;
  }
  if (first < 0) RCLCPP_INFO(get_logger(), "Mowing: planning area %s", area_id.c_str());
  const uint64_t seq = ++plan_seq_;
  job_plan_.active = true;
  job_plan_.seq = seq;
  job_plan_.sent = MonotonicSeconds();
  job_plan_.area_id = area_id;
  job_plan_.retry = {first < 0 ? job_plan_.sent : first, 0};
  job_plan_.request_id =
      plan_client_
          ->async_send_request(
              ToServiceRequest(question.request),
              [this, seq](rclcpp::Client<mowbite_planner_interfaces::srv::PlanCoverage>::SharedFuture f) {
                OnJobPlan(seq, *f.get());
              })
          .request_id;
}

// A question the planner does not answer in time is dropped: plan_timeout for a way or a cut, area_plan_timeout
// for the plan of an area, which takes longer.
void LogicNode::ExpirePlans() {
  std::vector<std::string> expired;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = MonotonicSeconds();
    if (drive_.planning && t - drive_.sent > plan_timeout_s_) {
      CancelDrive(Reason("PLANNER_TIMEOUT",
                         "No answer from the planner in " + std::to_string(static_cast<int>(plan_timeout_s_)) + " s"));
    }
    if (drive_.refused && t - drive_.sent > kWaysOutTimeoutS) {
      // The follower did not answer: the refusal of the planner as it came.
      ways_out_client_->remove_pending_request(drive_.request_id);
      const Reason refused = *drive_.refused;
      EndDrive(false, refused, FollowPath::Result::REASON_INVALID, 0);
    }
    if (stuck_ask_.active && t - stuck_ask_.sent > kWaysOutTimeoutS) {
      ways_out_client_->remove_pending_request(stuck_ask_.request_id);
      stuck_ask_ = StuckAsk();
      StuckWaysAnswer late;
      late.message = "no answer from the follower in " + std::to_string(static_cast<int>(kWaysOutTimeoutS)) + " s";
      core_.Call<&LogicCore::OnStuckWays>(late);
    }
    if (ahead_ask_.active && t - ahead_ask_.sent > plan_timeout_s_) {
      transit_client_->remove_pending_request(ahead_ask_.request_id);
      AheadWayAnswer late;
      late.id = ahead_ask_.id;
      late.code = "PLANNER_TIMEOUT";
      ahead_ask_ = AheadAsk();
      core_.Call<&LogicCore::OnAheadWay>(late);
    }
    if (job_cut_.active && t - job_cut_.sent > plan_timeout_s_) {
      cut_client_->remove_pending_request(job_cut_.request_id);
      job_cut_ = JobCut();
      CutAnswer late;
      late.code = "PLANNER_TIMEOUT";
      late.message = "No answer from the planner in " + std::to_string(static_cast<int>(plan_timeout_s_)) + " s";
      core_.Call<&LogicCore::OnCutAnswer>(late);
    }
    if (job_plan_.active) {
      if (job_plan_.retry.retry_at > 0) {
        if (t >= job_plan_.retry.retry_at) {
          const JobPlan waiting = std::exchange(job_plan_, JobPlan());
          PlanJobArea(waiting.area_id, waiting.retry.first);
        }
      } else if (t - job_plan_.sent > area_plan_timeout_s_) {
        plan_client_->remove_pending_request(job_plan_.request_id);
        job_plan_ = JobPlan();
        core_.Call<&LogicCore::OnJobPlanFailed>(
            Reason("PLANNER_TIMEOUT",
                   "No answer from the planner in " + std::to_string(static_cast<int>(area_plan_timeout_s_)) + " s"));
      }
    }
    for (auto it = pending_plans_.begin(); it != pending_plans_.end();) {
      if (it->second.retry.retry_at > 0) {
        if (t >= it->second.retry.retry_at) SendPlan(it->first, it->second);
        ++it;
      } else if (t - it->second.sent > area_plan_timeout_s_) {
        plan_client_->remove_pending_request(it->second.request_id);
        expired.push_back(it->second.rpc_id);
        it = pending_plans_.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (const auto& id : expired) {
    RCLCPP_WARN(get_logger(), "mowing.plan: no answer from the planner in %.0f s", area_plan_timeout_s_);
    PublishRpcError(id, kPlanInternal,
                    "No answer from the planner in " + std::to_string(static_cast<int>(area_plan_timeout_s_)) + " s");
  }
}

std::shared_ptr<mowbite_planner_interfaces::srv::PlanCoverage::Request> LogicNode::ToServiceRequest(
    const CoverageRequest& r) {
  auto request = std::make_shared<mowbite_planner_interfaces::srv::PlanCoverage::Request>();
  request->boundary = ToPolygon(r.boundary);
  for (const auto& ring : r.obstacles) request->obstacles.push_back(ToPolygon(ring));
  for (const auto& ring : r.drivable_areas) request->drivable_areas.push_back(ToPolygon(ring));
  request->perimeter_passes = r.perimeter_passes;
  request->use_angle = r.use_angle;
  request->angle = r.angle;
  if (r.lane_overlap_passes) request->overrides.push_back(Override("lane_overlap_passes", *r.lane_overlap_passes));
  if (r.perimeter_offset) request->overrides.push_back(Override("perimeter_offset", *r.perimeter_offset));
  if (r.angle_offset_deg) request->overrides.push_back(Override("angle_offset_deg", *r.angle_offset_deg));
  return request;
}

CoverageAnswer LogicNode::ToAnswer(const mowbite_planner_interfaces::srv::PlanCoverage::Response& r) {
  CoverageAnswer answer;
  answer.success = r.success;
  answer.message = r.message;
  answer.code = r.code;
  answer.angle = r.angle;
  answer.fingerprint = r.fingerprint;
  answer.poses.reserve(r.path.poses.size());
  for (const auto& pose : r.path.poses) {
    answer.poses.push_back({pose.pose.position.x, pose.pose.position.y});
    answer.headings.push_back(Yaw(pose.pose.orientation));
  }
  answer.section_start = r.section_start;
  answer.segment_start = r.segment_start;
  answer.segment_end = r.segment_end;
  answer.segment_type = r.segment_type;
  answer.segment_reverse = r.segment_reverse;
  return answer;
}

}  // namespace mowbite_logic
