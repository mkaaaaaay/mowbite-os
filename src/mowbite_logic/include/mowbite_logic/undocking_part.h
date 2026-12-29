#ifndef MOWBITE_LOGIC_UNDOCKING_PART_H
#define MOWBITE_LOGIC_UNDOCKING_PART_H

#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"
#include "mowbite_logic/marker_dock.h"

namespace mowbite_logic {

// s a mower off the station waits for a good position before its start is refused.
constexpr double kUndockPositionWait = 120.0;
// m of a way out by the wheels at most: after a longer one the estimate is too coarse for the way back
// (wheel_noise and wheel_way in dock_estimator.h).
constexpr double kWheelsWay = 1.0;

// The reference check on the docking station and UNDOCKING after it, for mowing or a drive. The calls are those of
// LogicCore with the same names.
class UndockingPart {
 public:
  void OnGnssFix(CoreAccess core, double x, double y);
  void BeginDockCheck(CoreAccess core, DockCheck purpose);
  void CheckDockBeforeDrive(CoreAccess core, double x, double y);
  bool DockCheckPending() const;
  // Ends the check on its way and gives what it was for, kNone without one.
  DockCheck TakeDockCheck(CoreAccess core);
  Reason OnDockCheck(CoreAccess core, bool ok, double x, double y, float accuracy, const std::string& message);
  Reason RefuseDockCheck(CoreAccess core, const Reason& why);
  // Undocking from base_link at (x, y) for mowing or the drive: charging off first.
  void StartUndocking(CoreAccess core, DockCheck purpose, double x, double y, bool by_wheels = false);
  bool UndockingForDrive(CoreFacts core) const;
  // The answer to ChargeOff while undocking waits for it.
  void OnChargeOff(CoreAccess core, bool ok, const std::string& message);
  // Stops the follower on its way out; undocking ends once it stopped, with UNDOCKING_FAILED if failure is set.
  void StopUndocking(CoreAccess core, const std::optional<Reason>& failure, const Reason& why);
  void AbortUndocking(CoreAccess core, const Reason& why);
  // undocking.start: the check and the way out as for a drive, then the mower stands there, held from the same moment.
  // From away it is announced first; any stop until it left drops it for good.
  Reason RequestLeave(CoreAccess core, const json& params, const Reason& node_problem, CommandOutcome* out);
  // undocking.abort, also during the check of undocking.start.
  Reason RequestAbort(CoreAccess core);
  // Ends the check of undocking.start; false without one.
  bool StopLeaveCheck(CoreAccess core, const Reason& why);
  // It ended before the mower stood in front of the station.
  void EndLeave(const Reason& why);
  const std::optional<LeaveData>& leave() const {
    return leave_;
  }
  void OnUndockEnded(CoreAccess core, LegEnd end, const Reason& reason);
  // At the end of the way out: undocked once the contact ended, and mowing once the position is good.
  void OnHardwareStatus(CoreAccess core);
  void EndUndocking(CoreAccess core, const std::optional<Reason>& failure, const Reason& why);
  void Undocked(CoreAccess core);
  // Why the mower may not leave the station without RTK fixed there, by the wheels and the gyro in the frame of the
  // station (undock_wheel_noise); empty when it may. RTK fixed then has to come outside and agree with the station
  // within dock_reference_limit and a part of the way, else it drives the same way back onto the contacts.
  Reason WheelsProblem(CoreFacts core) const;
  // Why no start by itself again so soon after a way out that led back; empty with RTK fixed on the station.
  Reason WheelsAgainProblem(CoreFacts core) const;
  bool ByWheels(CoreFacts core) const {
    return core.state() == State::kUndocking && by_wheels_;
  }
  // The answer to a ReferenceCheck outside of the station is on its way.
  bool ChecksOutside(CoreFacts core) const {
    return ByWheels(core) && undock_step_ == UndockStep::kReference;
  }
  // The follower drives in the frame of the station.
  bool DockFollowerActive(CoreFacts core) const;
  void OnDockPose(CoreFacts core, const DockPoseSample& pose);
  // The answer to StartDockPose.
  void OnDockPoseStarted(CoreAccess core, bool ok, const std::string& message);
  DockCheck dock_check() const {
    return dock_check_;
  }
  DockCheck undock_for() const {
    return undock_for_;
  }
  // The follower drives the way out, or back.
  bool Leaving() const {
    return (undock_step_ == UndockStep::kDrive || undock_step_ == UndockStep::kReturn) && !undock_stopping_;
  }
  // By the wheels, off the station: it waits for the check, or drives back.
  bool MayReturn() const {
    return by_wheels_ && (undock_step_ == UndockStep::kPosition || undock_step_ == UndockStep::kReference ||
                          undock_step_ == UndockStep::kReturnWait || undock_step_ == UndockStep::kReturn ||
                          undock_step_ == UndockStep::kReturnEnd);
  }
  // Off the station, it stands until the position is good enough to mow.
  bool WaitsForPosition() const {
    return undock_step_ == UndockStep::kPosition;
  }

 private:
  // The parts of a way out by the wheels: its start, the wait for RTK fixed and the check outside, the way back and
  // the refusal on the contacts.
  void StartByWheels(CoreAccess core, DockCheck purpose);
  // The way out of the platform, distance m long.
  static UndockConfig Out(CoreFacts core, double distance);
  static UndockPath InStationFrame(CoreFacts core, UndockPath path);
  void WaitOutside(CoreAccess core);
  void TickOutside(CoreAccess core);
  void OnOutsideCheck(CoreAccess core, bool ok, double x, double y, float accuracy);
  // A pose in the station frame the check outside and the way back may count on.
  bool DockPoseGood(CoreFacts core) const;
  void GoBack(CoreAccess core, const Reason& why);
  void Return(CoreAccess core);
  void StayOutside(CoreAccess core, const std::string& text);
  void StationGone(CoreAccess core);
  void TickReturn(CoreAccess core);
  void Returned(CoreAccess core);
  // The path for the follower once charging is off, or first the pose from the contacts.
  void Leave(CoreAccess core);
  // What speaks against undocking.start besides the position.
  Reason LeaveProblem(CoreAccess core) const;
  // What keeps the mower off the station from mowing or its drive, and the wait there until the position is good.
  Reason OnwardsProblem(CoreAccess core) const;
  void TickPosition(CoreAccess core);
  // Mowing, the drive or its refusal once the mower is off the station.
  void GoOn(CoreAccess core, const Reason& why);
  // MOWING_REFUSED and the end of a run, or DRIVE_REFUSED.
  void RefuseFor(CoreAccess core, DockCheck purpose, const Reason& why);
  // The reference check on its way and what for.
  DockCheck dock_check_ = DockCheck::kNone;
  // The goal of a drive from the station, for after undocking.
  double drive_x_ = 0;
  double drive_y_ = 0;
  // Undocking: what for, where it started and the way it faces, and once it is stopping, whether that ends in
  // UNDOCKING_FAILED.
  // kContactEnd: the way out is done, the contact with the station is still reported. kPosition: WaitsForPosition().
  // By the wheels: kDockPose waits for the answer to StartDockPose, kReference for the check outside, kReturnWait for
  // sight behind the mower, kReturn drives back onto the station, and kReturnEnd waits there for the contact.
  enum class UndockStep {
    kChargeOff,
    kDrive,
    kContactEnd,
    kPosition,
    kDockPose,
    kReference,
    kReturnWait,
    kReturn,
    kReturnEnd
  };
  DockCheck undock_for_ = DockCheck::kNone;
  // The last undocking.start since the start of the logic.
  std::optional<LeaveData> leave_;
  UndockStep undock_step_ = UndockStep::kChargeOff;
  double undock_x_ = 0;
  double undock_y_ = 0;
  double undock_heading_ = 0;
  // The way out from where it started (UndockDistance).
  double undock_distance_ = 0;
  std::optional<Point2> undock_fix_start_;
  // s of the hardware status when kContactEnd, kReturnWait or kReturnEnd began.
  double contact_wait_since_ = 0;
  // The same for kPosition.
  double position_wait_since_ = 0;
  bool undock_stopping_ = false;
  std::optional<Reason> undock_failure_;
  Reason undock_stop_why_;
  // The way out stopped on the course of the GNSS antenna, and it left once more after that already.
  bool course_stopped_ = false;
  bool course_retried_ = false;
  std::optional<Reason> course_failure_;
  // By the wheels: the last pose in the station frame, the last check outside (s), why it drives back and why the
  // follower ended that way, the follower stopped at the first contact there, and when a way out last led back (s).
  bool by_wheels_ = false;
  std::optional<DockPoseSample> dock_pose_;
  std::optional<double> checked_s_;
  Reason return_why_;
  std::string return_end_;
  bool return_hold_ = false;
  std::optional<double> wheels_back_s_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_UNDOCKING_PART_H
