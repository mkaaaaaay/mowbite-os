#ifndef MOWBITE_LOGIC_ALIGN_PART_H
#define MOWBITE_LOGIC_ALIGN_PART_H

#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

// The alignment drive, as mowbite_safety lets it pass (SOURCE_ALIGN, the values of DriveCommand): straight forwards at
// kAlignMaxLinear m/s while the heading is not known, kAlignDistance m from its start at most.
constexpr double kAlignMaxLinear = 0.2;
constexpr double kAlignDistance = 1.0;
constexpr double kAlignMargin = 0.2;
constexpr double kAlignMaxMove = 5.3;
// The accuracy under way (m), as S2 checks it.
constexpr double kAlignAccuracy = 0.5;
// The logic gives up this much before S2 would stop it (s).
constexpr double kAlignTimeReserve = 0.3;
// With obstacle_mode stop the drive begins once the sensors ahead have seen this long (s), at most kAlignSightWait s
// after the command: then it goes without them, as mowing does.
constexpr double kAlignLook = 1.0;
constexpr double kAlignSightWait = 5.0;

// ALIGNING of the logic (IDLE with that sub state): a command of the user that needs the heading (mowing.start,
// docking.start, docking.test, calibration.start) found none, so the mower drives straight ahead until it comes and the
// node runs the command again (AlignDone). Only RTK fixed, with the body known and a circle of the body radius +
// kAlignDistance + kAlignMargin around the mower inside one drivable area and clear of the obstacles; otherwise the
// command is refused with NO_HEADING and why (field align: ACCURACY, BODY, ROOM; FAILED when no heading came or the map
// changed). Under way the accuracy has to stay within kAlignAccuracy and RTK fixed; the time keeps the mower in the
// circle even where the position goes wrong under way. With obstacle_mode stop a thing that holds the mower refuses or
// ends it with OBSTACLE, as the drive goes forwards (LogicCore::AlignProblem, Tick): one placed in the map before the
// heading was lost, or one of obstacles/local_status, which tells what stands ahead without it.
class AlignPart {
 public:
  // The command waits for an alignment: idle with a pose without a heading, off the station.
  static bool Wanted(CoreFacts core);
  // Empty when an alignment may begin here, else NO_HEADING with why and what the user can do.
  Reason RoomProblem(CoreFacts core) const;
  void Begin(CoreAccess core, const std::string& command, json params);
  // Every 100 ms: the heading, the distance, the time and the position; true when ALIGNING ended now.
  bool Tick(CoreAccess core, double now_s);
  // In ALIGNING: the drive has begun.
  bool Driving() const {
    return since_.has_value();
  }
  // Ends ALIGNING; why goes out as the refusal of the command.
  void Fail(CoreAccess core, const Reason& why);
  // Ends ALIGNING without the command (the user stopped it); false when it was not ALIGNING.
  bool Stop(CoreAccess core, const std::string& message);
  void SetBodyRadius(double radius) {
    body_radius_ = radius;
  }
  // m the antenna adds to the circle (mowbite_msgs::AlignBeyond).
  void SetBeyond(double beyond) {
    beyond_ = beyond;
  }
  // The circle was checked on the map before: ALIGNING ends with the next tick.
  void OnMap() {
    map_new_ = true;
  }

 private:
  std::string command_;
  json params_;
  double start_x_ = 0;
  double start_y_ = 0;
  // The first tick, and the one the drive begins with.
  std::optional<double> waits_since_;
  std::optional<double> since_;
  double body_radius_ = 0;
  double beyond_ = 0;
  bool map_new_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_ALIGN_PART_H
