// ALIGNING: straight ahead until the heading comes, then the command of the user that waited for it.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <utility>

#include "mowbite_logic/align_part.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

namespace {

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
  if (!DockAccurate(pose, limit)) {
    std::snprintf(text, sizeof(text),
                  "to align itself the mower needs RTK fixed (%.3f m, %.3f m needed); wait for it or drive the mower "
                  "1 to 2 m straight ahead by hand",
                  pose.position_accuracy, limit);
    return NoHeading("ACCURACY", text).With("accuracy", pose.position_accuracy).With("limit", limit);
  }
  if (!(body_radius_ > 0)) {
    return NoHeading("BODY", "the size of the body is not loaded yet; drive the mower 1 to 2 m straight ahead by hand");
  }
  const double needed = body_radius_ + beyond_ + kAlignDistance + kAlignMargin;
  const auto in = [&pose](const Ring& ring) { return InsideRing(ring, pose.x, pose.y); };
  const auto away = [&pose](const Ring& ring) { return DistanceToRing(ring, pose.x, pose.y); };
  bool clear = true;
  double room = 0;
  for (const Ring& ring : core.obstacles()) {
    if (in(ring) || away(ring) < needed) clear = false;
  }
  for (const Ring& ring : core.drivable()) {
    if (in(ring)) room = std::max(room, away(ring));
  }
  // On an inactive area it aligns too: without a heading it never gets off it.
  for (const Ring& ring : core.inactive()) {
    if (in(ring)) room = std::max(room, away(ring));
    else if (away(ring) < needed) clear = false;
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
  waits_since_.reset();
  since_.reset();
  map_new_ = false;
  core.SetState(State::kAligning);
  core.Notify("Aligning for " + command + ": straight ahead until the heading is known");
}

bool AlignPart::Tick(CoreAccess core, double now_s) {
  if (core.state() != State::kAligning) return false;
  if (!waits_since_) waits_since_ = now_s;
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
  // logic/drive_gate does not reach this drive: a thing that holds the mower ends it.
  const ObstaclePart& ahead = core.local_obstacles();
  if (why.empty() && core.obstacle_part().Holding()) why = core.obstacle_part().Why();
  if (why.empty() && ahead.Holding()) why = ahead.Why();
  char text[160];
  // Between two fixes the position grows worse with every m into the unknown direction.
  if (why.empty() && !DockAccurate(*pose, kAlignAccuracy)) {
    std::snprintf(text, sizeof(text), "the position became worse than RTK fixed (%.3f m%s) while aligning",
                  pose->position_accuracy, pose->rtk_float ? ", RTK float" : "");
    why = NoHeading("ACCURACY", text);
  }
  const double driven = pose ? std::hypot(pose->x - start_x_, pose->y - start_y_) : 0.0;
  if (why.empty() && map_new_) {
    why = NoHeading("FAILED", "the map changed while aligning; send the command again").With("driven", driven);
  }
  if (why.empty() && !since_) {
    const bool sees = !ahead.Armed() || ahead.SeesFor(kAlignLook, now_s);
    if (!sees && now_s - *waits_since_ < kAlignSightWait) return false;
    if (!sees) core.Notify("Aligning without sight ahead: the obstacle sensors do not see");
    since_ = now_s;
  }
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

}  // namespace mowbite_logic
