// robot.geometry.* at the node: the dimensions and the outline, saved before they count.
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include <mowbite_msgs/align.hpp>

#include "logic_node.h"

namespace mowbite_logic {

void LogicNode::PublishGeometry() {
  json params;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    params = geometry_.Params();
  }
  std_msgs::msg::String msg;
  msg.data = json{{"node", kGeometryNode}, {"params", params}}.dump();
  geometry_pub_->publish(msg);
}

void LogicNode::OnGeometryGet(const mowbite_msgs::msg::RpcRequest& request) {
  json answer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answer = geometry_.Get();
  }
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = answer.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

// Only in IDLE and all or nothing; a change counts once it is saved. The answer is the new robot.geometry.get.
void LogicNode::OnGeometrySet(const mowbite_msgs::msg::RpcRequest& request) {
  using mowbite_msgs::msg::RpcError;
  json params;
  if (!request.params.empty()) {
    params = json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      PublishRpcError(request.id, RpcError::ERROR_INVALID_PARAMS, "The parameters are not valid JSON");
      return;
    }
  }
  GeometryChange change;
  json answer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (RefuseGeometryNowLocked(request.id)) return;
    Geometry changed = geometry_;
    change = changed.Set(params, static_cast<double>(WallSeconds()));
    if (change.ok) {
      if (auto problem = StationKeepsSide(geometry_, changed, planner_.WithoutStation())) {
        change.ok = false;
        change.problem = std::move(*problem);
      }
      // The paths of the job are spaced for the blade it began with.
      const auto& keys = change.changed;
      if (core_.View().JobOpen() && std::find(keys.begin(), keys.end(), "mower_width") != keys.end()) {
        change.ok = false;
        change.problem = GeometryProblem();
        change.problem.reason = "JOB_OPEN";
        change.problem.key = "mower_width";
        change.problem.message = "An unfinished job is planned for the blade of now: finish or discard it first";
      }
    }
    if (!change.ok) {
      PublishGeometryRefusal(request.id, change);
      return;
    }
    std::string error;
    if (change.stored && !CommitGeometryLocked(std::move(changed), change, &error)) {
      RCLCPP_ERROR(get_logger(), "robot.geometry.set: %s", error.c_str());
      PublishRpcError(request.id, RpcError::ERROR_INTERNAL, "Cannot save the dimensions: " + error);
      return;
    }
    answer = geometry_.Get();
  }
  if (change.stored) {
    RCLCPP_INFO(get_logger(), "robot.geometry.set: version %d, changed %zu key(s)", answer["version"].get<int>(),
                change.changed.size());
    PublishGeometry();
    Step();
  }
  mowbite_msgs::msg::RpcResponse msg;
  msg.result = answer.dump();
  msg.id = request.id;
  rpc_response_pub_->publish(msg);
}

bool LogicNode::RefuseGeometryNowLocked(const std::string& id) {
  if (core_.View().HoldUntil() > 0) {
    PublishHoldRefusal(id, "The dimensions change after it");
    return true;
  }
  if (!core_.View().Idle()) {
    PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_REQUEST,
                    "The dimensions change only in IDLE, not while recording, driving or mowing",
                    json{{"reason", "BUSY"}}.dump());
    return true;
  }
  return false;
}

// -32602 with the reason, message, key and data of the problem.
void LogicNode::PublishGeometryRefusal(const std::string& id, const GeometryChange& change) {
  json data = json::object();
  data["reason"] = change.problem.reason;
  data["message"] = change.problem.message;
  if (!change.problem.key.empty()) data["key"] = change.problem.key;
  for (const auto& item : change.problem.data.items()) data[item.key()] = item.value();
  PublishRpcError(id, mowbite_msgs::msg::RpcError::ERROR_INVALID_PARAMS, change.problem.message, data.dump());
}

void LogicNode::TellBody() {
  core_.Call<&LogicCore::SetTurningRadius>(geometry_.TurningRadius());
  core_.Call<&LogicCore::SetBodyWidth>(geometry_.Value("robot_width"));
  core_.Call<&LogicCore::SetBlade>(geometry_.Value("blade_ahead"), geometry_.Value("blade_offset"));
  core_.Call<&LogicCore::SetDockContactX>(geometry_.Value("dock_contact_x"));
  core_.Call<&LogicCore::SetAlignBeyond>(
      mowbite_msgs::AlignBeyond(geometry_.Value("antenna_x"), geometry_.Value("antenna_y")));
}

// Saves changed and makes it the geometry, with what follows from it; false with why when it cannot be saved. Called
// with the mutex held.
bool LogicNode::CommitGeometryLocked(Geometry changed, const GeometryChange& change, std::string* error) {
  const json body_before = geometry_.RecordedBody();
  if (!SaveGeometry(changed, error)) return false;
  geometry_ = std::move(changed);
  TellBody();
  if (core_.View().GeometryLost()) core_.Call<&LogicCore::SetGeometryLost>("");
  if (geometry_.RecordedBody() != body_before) SendRecordedBody();
  // Only a value that is another now is news; a key entered with the platform's own value is not.
  if (!change.changed.empty()) {
    json outside = json::array();
    for (const ShapeOver& over : change.outside_shape) {
      outside.push_back({{"part", over.part}, {"by", std::round(over.by * 1000.0) / 1000.0}});
    }
    core_.Call<&LogicCore::SetShapeOutside>(outside.dump());
    core_.Call<&LogicCore::GeometryChanged>(change.changed, change.below_default, geometry_.version());
  }
  return true;
}

bool LogicNode::SaveGeometry(const Geometry& geometry, std::string* error) {
  const std::string path = GeometryPath();
  return path.empty() || mowbite_hold::WriteFileSafely(path, geometry.Text(), error);
}

}  // namespace mowbite_logic
