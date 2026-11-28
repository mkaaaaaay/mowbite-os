// ALIGNING: straight ahead until the heading comes, then the command of the user that waited for it.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>

#include "mowbite_api/catalog.h"
#include "mowbite_logic/align_part.h"
#include "mowbite_logic/logic_core.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

namespace {

double DistanceToRing(const Ring& ring, double x, double y) {
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < ring.size(); i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % ring.size()];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length2 = dx * dx + dy * dy;
    const double t = length2 > 0 ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(x - (a.x + t * dx), y - (a.y + t * dy)));
  }
  return best;
}

Reason NoHeading(const char* align, const std::string& message) {
  return Reason("NO_HEADING", "The heading is not known yet: " + message).With("align", align);
}

}  // namespace

bool AlignPart::Wanted(CoreFacts core) {
  return core.state() == State::kIdle && core.Busy().empty() && core.pose() && !core.pose()->orientation_valid &&
         !core.DockContact();
}

Reason AlignPart::RoomProblem(CoreFacts core) const {
  const PoseSnapshot& pose = *core.pose();
  char text[200];
  const double limit = core.DockAccuracyLimit();
  if (!(pose.position_accuracy <= limit)) {
    std::snprintf(text, sizeof(text),
                  "to align itself the mower needs RTK fixed (%.3f m, %.3f m needed); wait for it or drive the mower "
                  "1 to 2 m straight ahead by hand",
                  pose.position_accuracy, limit);
    return NoHeading("ACCURACY", text).With("accuracy", pose.position_accuracy).With("limit", limit);
  }
  if (!(body_radius_ > 0)) {
    return NoHeading("BODY", "the size of the body is not loaded yet; drive the mower 1 to 2 m straight ahead by hand");
  }
  const double needed = body_radius_ + kAlignDistance + kAlignMargin;
  bool clear = true;
  for (const Ring& ring : core.obstacles()) {
    if (InsideRing(ring, pose.x, pose.y) || DistanceToRing(ring, pose.x, pose.y) < needed) clear = false;
  }
  double room = 0;
  for (const Ring& ring : core.drivable()) {
    if (InsideRing(ring, pose.x, pose.y)) room = std::max(room, DistanceToRing(ring, pose.x, pose.y));
  }
  if (clear && room >= needed) return {};
  std::snprintf(text, sizeof(text),
                "too little room to align here (%.1f m all around needed, %s); drive the mower 1 to 2 m straight "
                "ahead by hand",
                needed, clear ? "the edge of the area is nearer" : "an obstacle is nearer");
  return NoHeading("ROOM", text).With("needed", needed).With("room", clear ? room : 0.0);
}

void AlignPart::Begin(CoreAccess core, const std::string& command, json params) {
  command_ = command;
  params_ = std::move(params);
  start_x_ = core.pose()->x;
  start_y_ = core.pose()->y;
  since_.reset();
  core.SetState(State::kAligning);
  core.Notify("Aligning for " + command + ": straight ahead until the heading is known");
}

bool AlignPart::Tick(CoreAccess core, double now_s) {
  if (core.state() != State::kAligning) return false;
  if (!since_) since_ = now_s;
  const auto& pose = core.pose();
  Reason why = core.Unsafe();
  if (why.empty()) why = core.HoldProblem();
  if (why.empty() && !pose) why = Reason("NO_POSITION", "No position from the localization");
  if (why.empty() && pose->orientation_valid) {
    core.SetState(State::kIdle);
    core.effects().push_back(AlignDone{command_, params_});
    core.Notify("Aligned: " + command_ + " goes on");
    return true;
  }
  char text[160];
  if (why.empty() && !(pose->position_accuracy <= core.DockAccuracyLimit())) {
    std::snprintf(text, sizeof(text), "the position became worse than RTK fixed (%.3f m) while aligning",
                  pose->position_accuracy);
    why = NoHeading("ACCURACY", text);
  }
  const double driven = pose ? std::hypot(pose->x - start_x_, pose->y - start_y_) : 0.0;
  if (why.empty() && (driven >= kAlignDistance || now_s - *since_ >= kAlignMaxMove - kAlignTimeReserve)) {
    std::snprintf(text, sizeof(text),
                  "%.1f m straight ahead brought none; drive the mower 1 to 2 m straight ahead by hand", driven);
    why = NoHeading("FAILED", text).With("driven", driven);
  }
  if (why.empty()) return false;
  Fail(core, why);
  return true;
}

void AlignPart::Fail(CoreAccess core, const Reason& why) {
  if (!Stop(core, why.message)) return;
  core.RefuseCommand(command_, why);
}

bool AlignPart::Stop(CoreAccess core, const std::string& message) {
  if (core.state() != State::kAligning) return false;
  core.SetState(State::kIdle);
  core.Notify("Aligning stopped: " + message);
  return true;
}

bool LogicCore::TickAlign(double now_s) {
  return align_.Tick(CoreAccess(*this), now_s);
}

bool LogicCore::AlignActive() const {
  return state_ == State::kAligning && !emergency_;
}

void LogicCore::RefuseCommand(const std::string& command, const Reason& why) {
  if (command == "mowing.start") {
    RefuseStart(why);
  } else if (command == "calibration.start") {
    calibration_.RefuseCalibration(CoreAccess(*this), why);
  } else {
    RefuseDrive(why);
  }
}

bool LogicCore::AlignInstead(const std::string& name, const json& params, const StartRequest& start,
                             const Reason& node_problem, std::ptrdiff_t events_before, CommandOutcome* out) {
  if (state_ == State::kAligning && (name == "mowing.abort" || name == "docking.abort")) {
    align_.Stop(CoreAccess(*this), "by the app");
    client_.clear();
    out->accepted = true;
    out->result = CommandAnswer({});
    return true;
  }
  if ((name != "mowing.start" && name != "docking.start") || !AlignPart::Wanted(CoreFacts(*this))) return false;
  assume_heading_ = true;
  Reason why = name == "mowing.start" ? StartProblem(start.tasks) : DockingProblem();
  assume_heading_ = false;
  if (why.empty()) why = node_problem;
  // Another reason against it goes before the heading; else the room for the alignment.
  if (why.empty()) why = align_.RoomProblem(CoreFacts(*this));
  if (why.empty()) {
    align_.Begin(CoreAccess(*this), name, params);
    client_.clear();
    out->accepted = true;
    out->result = CommandAnswer({});
    return true;
  }
  RefuseCommand(name, why);
  client_.clear();
  Refuse(out, why, events_before, mowbite_api::FindCommand(name)->refused);
  return true;
}

}  // namespace mowbite_logic
