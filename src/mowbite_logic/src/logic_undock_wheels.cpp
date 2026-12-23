// Leaving a station without RTK fixed, as under a roof: out by the wheels and the gyro in the frame of the station, the
// reference check outside, and the same way back onto the contacts where it does not pass.
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "mowbite_logic/docking.h"
#include "mowbite_logic/undocking_part.h"

namespace mowbite_logic {

namespace {
// m of the way out at least: on a shorter one the check outside would not notice a station turned by 10 degrees.
constexpr double kWheelsWayLeast = 0.8;
// The limits of the accuracy in the station frame the way of kWheelsWay was worked out with (dock_estimator.h).
constexpr double kWheelsAccuracy = 0.03;
constexpr double kWheelsAccuracyPerM = 0.09;
// m a position, even a coarse one, may be from the station, and how accurate it has to be to say so.
constexpr double kWheelsPlace = 1.0;
// rad the heading, where it is known this well, may be off the one of the docked mower: beyond it stands askew.
constexpr double kWheelsHeading = 5.0 * M_PI / 180.0;
constexpr double kWheelsHeadingKnown = 3.0 * M_PI / 180.0;
// s a start by itself waits after a way out that led back.
constexpr double kWheelsAgain = 3600.0;
// Part of the way by the wheels the reference check outside allows more.
constexpr double kWheelsWayError = 0.05;
// s between two checks outside.
constexpr double kCheckAgain = 1.0;
// rad off the way the mower faces on the station from which on it does not go back by itself.
constexpr double kReturnAskew = 10.0 * M_PI / 180.0;
// s a pose in the station frame counts for the way back.
constexpr double kDockPoseFresh = 1.0;
}  // namespace

Reason UndockingPart::WheelsProblem(CoreFacts core) const {
  const auto no = [](const std::string& text) { return Reason("POSITION_ACCURACY", text); };
  const LogicConfig& config = core.config();
  if (!config.undock.by_wheels) return no("leaving without RTK fixed is not released on this platform");
  if (!core.DockContact() || !core.dock()) return no("the mower is not on the docking station");
  if (config.dock_max_position_accuracy < kWheelsAccuracy - 1e-9 ||
      config.dock_accuracy_per_m < kWheelsAccuracyPerM - 1e-9) {
    return no("leaving without RTK fixed needs the usual limits of the accuracy at the docking station");
  }
  if (!core.DocksWithoutFix() && !core.DockedLast()) {
    return no("leaving without RTK fixed needs a docking at this station that worked before");
  }
  if (core.pose()) {
    const PoseSnapshot& pose = *core.pose();
    const double away = std::hypot(pose.x - core.dock()->x, pose.y - core.dock()->y);
    if (pose.position_accuracy <= kWheelsPlace && away > kWheelsPlace) {
      return no("the position is " + Metres(away) + " m from the docking station");
    }
    const double askew = std::abs(std::remainder(pose.heading - core.DockedHeading(), 2 * M_PI));
    if (pose.orientation_valid && pose.orientation_accuracy <= kWheelsHeadingKnown && askew > kWheelsHeading) {
      return no("the mower stands " + Degrees(askew) + " deg askew on the docking station");
    }
  }
  const std::optional<double> way = core.UndockDistance(core.dock()->x, core.dock()->y, kWheelsWay);
  if (!way) return core.UndockEndProblem(core.dock()->x, core.dock()->y, kWheelsWay);
  if (*way < kWheelsWayLeast - 1e-9) {
    return no("leaving without RTK fixed needs a way out of at least " + Metres(kWheelsWayLeast) + " m, it is " +
              Metres(*way) + " m");
  }
  return {};
}

Reason UndockingPart::WheelsAgainProblem(CoreFacts core) const {
  if (!wheels_back_s_ || core.hw().time_s - *wheels_back_s_ >= kWheelsAgain) return {};
  const Reason why = core.DockPositionProblem();
  return why.empty() ? why
                     : Reason("POSITION_ACCURACY", why.message + ", and the last way out led back onto the station");
}

bool UndockingPart::DockFollowerActive(CoreFacts core) const {
  return ByWheels(core) && Leaving() && !return_hold_ && !core.emergency();
}

void UndockingPart::OnDockPose(CoreFacts core, const DockPoseSample& pose) {
  if (ByWheels(core)) dock_pose_ = pose;
}

void UndockingPart::StartByWheels(CoreAccess core, DockCheck purpose) {
  StartUndocking(core, purpose, core.dock()->x, core.dock()->y, true);
  core.Notify("No RTK fixed on the docking station: out by the wheels, the position is checked outside");
}

void UndockingPart::OnDockPoseStarted(CoreAccess core, bool ok, const std::string& message) {
  if (!ByWheels(core) || undock_step_ != UndockStep::kDockPose) return;
  if (!ok || !core.DockContact()) {
    const std::string text = "Undocking failed: no pose from the contacts (" +
                             (ok ? std::string("the contact with the docking station ended") : message) + ")";
    EndUndocking(core, Reason("path_failed", text), Reason("STOPPED", text));
    return;
  }
  undock_step_ = UndockStep::kDrive;
  core.obstacle_part().TurnTo(!core.ContactsBack());
  core.effects().Replace(InStationFrame(
      core, PlanLeave(0, 0, core.ContactsBack() ? M_PI : 0.0, !core.ContactsBack(), Out(core, undock_distance_),
                      core.config().dock)));
}

UndockPath UndockingPart::InStationFrame(CoreFacts core, UndockPath path) {
  path.frame = LegFrame::kDock;
  path.max_cross_track = core.config().marker.cross_track;
  return path;
}

bool UndockingPart::DockPoseGood(CoreFacts core) const {
  if (!dock_pose_ || !dock_pose_->heading_valid || core.hw().time_s - dock_pose_->time >= kDockPoseFresh) return false;
  // As follower and safety filter in the station frame.
  const LogicConfig& config = core.config();
  return dock_pose_->position_accuracy <= config.dock_max_position_accuracy +
                                              config.dock_accuracy_per_m * std::hypot(dock_pose_->x, dock_pose_->y);
}

void UndockingPart::WaitOutside(CoreAccess core) {
  // The way back is the one to look at now.
  core.obstacle_part().TurnTo(core.ContactsBack());
  undock_step_ = UndockStep::kPosition;
  position_wait_since_ = core.hw().time_s;
  core.Notify("Outside of the docking station: waiting for RTK fixed to check the position");
}

void UndockingPart::StationGone(CoreAccess core) {
  const Reason failure("path_failed", "Undocking stopped: the docking station is not on the map any more");
  EndUndocking(core, failure, failure);
}

void UndockingPart::TickOutside(CoreAccess core) {
  // A map without a station may come while the mower waits.
  if (!core.dock()) return StationGone(core);
  const std::optional<PoseSnapshot>& pose = core.pose();
  const double limit = core.DockAccuracyLimit();
  const double now = core.hw().time_s;
  if (pose && core.RtkFixed() && !pose->rtk_float && pose->position_accuracy_at_heading <= limit &&
      DockPoseGood(core) && (!checked_s_ || now - *checked_s_ >= kCheckAgain)) {
    checked_s_ = now;
    undock_step_ = UndockStep::kReference;
    core.effects().Replace(ReferenceCheck{core.dock()->heading + dock_pose_->heading});
    return;
  }
  if (now - position_wait_since_ < kUndockPositionWait) return;
  GoBack(core, Reason("POSITION_ACCURACY", "No RTK fixed outside of the docking station within " +
                                               std::to_string(static_cast<int>(kUndockPositionWait)) + " s"));
}

void UndockingPart::OnOutsideCheck(CoreAccess core, bool ok, double x, double y, float accuracy) {
  if (!core.dock()) return StationGone(core);
  // The fix went again, or the pose to compare it with: the wait goes on.
  if (!ok || !(accuracy <= core.DockAccuracyLimit()) || !DockPoseGood(core)) {
    undock_step_ = UndockStep::kPosition;
    return;
  }
  const DockPose& station = *core.dock();
  const double c = std::cos(station.heading);
  const double s = std::sin(station.heading);
  const double distance = std::hypot(x - (station.x + c * dock_pose_->x - s * dock_pose_->y),
                                     y - (station.y + s * dock_pose_->x + c * dock_pose_->y));
  const double limit =
      core.config().dock_reference_limit + kWheelsWayError * std::hypot(dock_pose_->x, dock_pose_->y);
  if (distance > limit) {
    GoBack(core, Reason("REFERENCE_MISMATCH",
                        "Outside of the docking station the position is " + Metres(distance) +
                            " m from where the wheels led, at most " + Metres(limit) +
                            " m allowed: the corrections may have another reference, or the station was moved")
                     .With("distance", distance)
                     .With("limit", limit));
    return;
  }
  core.Notify("Reference check outside of the docking station passed: " + Metres(distance) +
              " m from where the wheels led");
  by_wheels_ = false;
  // From here on it goes forwards.
  core.obstacle_part().TurnTo(false);
  wheels_back_s_.reset();
  // The pose with the heading of the check may come after its answer: the wait for the position goes on.
  undock_step_ = UndockStep::kPosition;
  position_wait_since_ = core.hw().time_s;
  TickPosition(core);
}

void UndockingPart::GoBack(CoreAccess core, const Reason& why) {
  core.obstacle_part().TurnTo(core.ContactsBack());
  wheels_back_s_ = core.hw().time_s;
  return_why_ = why;
  return_end_.clear();
  return_hold_ = false;
  undock_step_ = UndockStep::kReturnWait;
  contact_wait_since_ = core.hw().time_s;
  TickReturn(core);
}

void UndockingPart::StayOutside(CoreAccess core, const std::string& text) {
  const Reason failure("path_failed", return_why_.message + "; the mower stays outside: " + text);
  EndUndocking(core, failure, failure);
}

void UndockingPart::Return(CoreAccess core) {
  if (!DockPoseGood(core)) return StayOutside(core, "no pose of the station any more");
  const double facing = core.ContactsBack() ? M_PI : 0.0;
  const double askew = std::abs(std::remainder(dock_pose_->heading - facing, 2 * M_PI));
  // Close to the station it needs what docking asks for at its gate; farther off there is room to steer onto the line,
  // which may get marker_cross_track off.
  const DockConfig& dock = core.config().dock;
  const bool close = -dock_pose_->x <= dock.gate_distance;
  if (std::abs(dock_pose_->y) > (close ? dock.gate_lateral : core.config().marker.cross_track / 2) ||
      askew > (close ? dock.gate_heading : kReturnAskew)) {
    return StayOutside(core, "it stands " + Metres(std::abs(dock_pose_->y)) + " m beside the line of the station and " +
                                 Degrees(askew) + " deg askew");
  }
  // A person or an animal in the way holds the follower at its gate, not the start of the way back.
  UndockConfig back = core.config().undock;
  back.distance = std::max(-dock_pose_->x, 0.0) + dock.overshoot;
  back.speed = std::min(dock.contact_speed, back.speed);
  undock_step_ = UndockStep::kReturn;
  UndockPath path = InStationFrame(core, PlanLeave(dock_pose_->x, 0.0, facing, core.ContactsBack(), back, dock));
  path.straight = false;
  path.end_tolerance = kContactEndTolerance;
  core.effects().Replace(std::move(path));
  core.Notify(return_why_.message + ": back onto the docking station");
}

void UndockingPart::TickReturn(CoreAccess core) {
  const HardwareSnapshot& hw = core.hw();
  if (core.DockContact()) {
    if (undock_step_ == UndockStep::kReturn) {
      core.effects().Drop<UndockPath>();
      core.CancelDrive(Reason("DOCK_CONTACT", "Back on the docking station"));
    }
    Returned(core);
    return;
  }
  if (undock_step_ == UndockStep::kReturnWait) {
    Reason stays = core.Unsafe();
    if (stays.empty()) stays = core.HoldProblem();
    if (!stays.empty()) return StayOutside(core, stays.message);
    // As on a leg backwards of docking: the watch sensors first, up to obstacle_watch_wait.
    if (core.ContactsBack() && core.obstacle_part().WatchAwaited()) {
      if (hw.time_s - contact_wait_since_ < core.config().obstacle.watch_wait) return;
      core.TellBackwardsBlind("Undocking");
    }
    return Return(core);
  }
  if (undock_step_ == UndockStep::kReturn) {
    // G18, as at docking: one zero at the first contact, then nothing while it settles.
    const bool raw = hw.telemetry_ok && hw.dock_contact_raw;
    if (raw && !return_hold_) core.effects().SetDue<StopRequest>(true);
    return_hold_ = raw;
    return;
  }
  if (hw.time_s - contact_wait_since_ <= core.config().undock.contact_end_time) return;
  const Reason failure("path_failed", return_why_.message + "; the way back ended without a contact with the docking " +
                                          "station" + (return_end_.empty() ? "" : " (" + return_end_ + ")"));
  EndUndocking(core, failure, failure);
}

void UndockingPart::Returned(CoreAccess core) {
  core.Notify("Back on the docking station");
  // The way out failed by itself, not the check at its end.
  if (return_why_.code == "path_failed") return EndUndocking(core, return_why_, return_why_);
  core.effects().SetDue<ChargeOn>(core.charge_stop());
  UndockOutcome outcome;
  outcome.for_drive = undock_for_ == DockCheck::kDrive;
  outcome.why = return_why_;
  undock_for_ = DockCheck::kNone;
  by_wheels_ = false;
  if (outcome.for_drive) {
    core.RefuseDrive(outcome.why);
  } else {
    core.RefuseStart(outcome.why);
    core.RunEnds("REFUSED", outcome.why.code);
  }
  core.SetState(State::kIdle);
  core.effects().Replace(outcome);
}

}  // namespace mowbite_logic
