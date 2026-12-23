// The reference check on the docking station and undocking.
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>

#include "mowbite_logic/undocking_part.h"

namespace mowbite_logic {

namespace {
// The way out of the platform, distance m long.
UndockConfig Out(CoreFacts core, double distance) {
  UndockConfig out = core.config().undock;
  out.distance = distance;
  return out;
}

// What gets better by standing under the open sky.
bool LacksPosition(const Reason& why) {
  return why.code == "NO_POSITION" || why.code == "POSITION_ACCURACY";
}
}  // namespace

void UndockingPart::OnGnssFix(CoreAccess core, double x, double y) {
  if (core.state() != State::kUndocking || undock_stopping_) return;
  // The first fix of the undocking is where the course is measured from; the mower stands or drives straight, against
  // its heading where it leaves backwards.
  if (!undock_fix_start_) {
    undock_fix_start_ = Point2{x, y};
    return;
  }
  if (undock_step_ != UndockStep::kDrive) return;
  const double course = core.ContactsBack() ? undock_heading_ : undock_heading_ + M_PI;
  const auto error = CourseError(undock_fix_start_->x, undock_fix_start_->y, course, x, y,
                                 core.config().undock.course_distance);
  if (!error || std::abs(*error) <= core.config().undock.course_limit) return;
  const std::string text = "Undocking stopped: the mower drove " + Degrees(std::abs(*error)) +
                           " deg off the line of the docking station, at most " +
                           Degrees(core.config().undock.course_limit) +
                           " deg allowed: the station may be turned, or its heading was recorded wrong";
  course_stopped_ = true;
  StopUndocking(core, Reason("path_failed", text), Reason("STOPPED", text));
}

void UndockingPart::BeginDockCheck(CoreAccess core, DockCheck purpose) {
  dock_check_ = purpose;
  core.effects().Replace(ReferenceCheck{core.DockedHeading()});
  core.effects().SetDue<ActionsChanged>(true);
  core.Notify("On the docking station: checking the position against the recorded one first");
}

void UndockingPart::CheckDockBeforeDrive(CoreAccess core, double x, double y) {
  core.CommandCancels();
  drive_x_ = x;
  drive_y_ = y;
  BeginDockCheck(core, DockCheck::kDrive);
}

bool UndockingPart::DockCheckPending() const {
  return dock_check_ != DockCheck::kNone;
}

DockCheck UndockingPart::TakeDockCheck(CoreAccess core) {
  const DockCheck purpose = std::exchange(dock_check_, DockCheck::kNone);
  if (purpose == DockCheck::kNone) return purpose;
  core.effects().Drop<ReferenceCheck>();
  core.effects().SetDue<ActionsChanged>(true);
  return purpose;
}

void UndockingPart::RefuseFor(CoreAccess core, DockCheck purpose, const Reason& why) {
  if (purpose == DockCheck::kMowing) {
    core.RefuseMowing(why);
  } else {
    core.RefuseDrive(why);
  }
}

Reason UndockingPart::RefuseDockCheck(CoreAccess core, const Reason& why) {
  const DockCheck purpose = TakeDockCheck(core);
  if (purpose == DockCheck::kNone) return Reason("STOPPED", "No reference check was on its way");
  RefuseFor(core, purpose, why);
  return why;
}

Reason UndockingPart::OnDockCheck(CoreAccess core, bool ok, double x, double y, float accuracy,
                                  const std::string& message) {
  const DockCheck purpose = TakeDockCheck(core);
  if (purpose == DockCheck::kNone) return Reason("STOPPED", "No reference check was on its way");
  // What changed meanwhile comes first: an emergency, the contact, then the rest of a start or a drive.
  Reason why = core.Unsafe();
  if (why.empty() && !core.DockContact()) {
    why = Reason("NO_DOCK_CONTACT", "The contact with the docking station ended during the reference check");
  }
  if (why.empty() && purpose == DockCheck::kMowing) why = core.Busy();
  if (why.empty() && purpose == DockCheck::kMowing) why = core.HoldProblem();
  // Undocking does not wait for obstacles: what holds the mower now refuses the start, of mowing or of a drive.
  if (why.empty()) why = core.obstacle_part().StartProblem(core.LeavesForwards());
  if (why.empty()) {
    why = purpose == DockCheck::kMowing ? core.RequestMowProblem(core.start_request()) : core.DriveProblem();
  }
  if (why.empty() && !ok) why = Reason("NO_POSITION", message.empty() ? "No answer from the localization" : message);
  if (why.empty() && !(accuracy <= core.DockAccuracyLimit())) {
    why = core.AccuracyReason(accuracy, core.DockAccuracyLimit());
    why.message += " on the docking station";
  }
  if (why.empty()) {
    const double distance = std::hypot(x - core.dock()->x, y - core.dock()->y);
    const double limit = core.config().dock_reference_limit;
    if (distance > limit) {
      why = Reason("REFERENCE_MISMATCH", "On the docking station the position is " + Metres(distance) +
                                             " m from the recorded one, at most " + Metres(limit) +
                                             " m allowed: the corrections may have another reference, or the "
                                             "station was moved")
                .With("distance", distance)
                .With("limit", limit);
    } else {
      core.Notify("Reference check on the docking station passed: " + Metres(distance) +
                         " m from the recorded position");
      // The way out from where the mower stands.
      why = core.UndockEndProblem(x, y);
    }
  }
  if (why.empty()) {
    StartUndocking(core, purpose, x, y);
    return why;
  }
  RefuseFor(core, purpose, why);
  return why;
}

void UndockingPart::StartUndocking(CoreAccess core, DockCheck purpose, double x, double y) {
  undock_for_ = purpose;
  undock_step_ = UndockStep::kChargeOff;
  undock_x_ = x;
  undock_y_ = y;
  undock_heading_ = core.DockedHeading();
  undock_distance_ = core.UndockDistance(x, y).value_or(core.config().undock.distance);
  undock_fix_start_.reset();
  course_stopped_ = false;
  course_retried_ = false;
  course_failure_.reset();
  core.effects().SetDue<ChargeOff>(core.charge_stop());
  core.effects().Drop<UndockPath>();
  undock_stopping_ = false;
  undock_failure_.reset();
  undock_stop_why_ = Reason();
  if (core.charge_stop()) {
    core.Notify("Undocking: charging off, then " + Metres(undock_distance_) + " m " + core.LeaveWords());
  } else {
    // The hardware charges by itself and cannot stop it: straight to the path.
    core.Notify("Undocking: " + Metres(undock_distance_) + " m " + core.LeaveWords());
    undock_step_ = UndockStep::kDrive;
    core.effects().Replace(PlanLeave(undock_x_, undock_y_, undock_heading_, !core.ContactsBack(),
                                     Out(core, undock_distance_), core.config().dock));
  }
  core.SetState(State::kUndocking);
  if (purpose == DockCheck::kMowing) core.SetRunPhase(RunPhase::kUndocking);
}

bool UndockingPart::UndockingForDrive(CoreFacts core) const {
  return core.state() == State::kUndocking && undock_for_ == DockCheck::kDrive;
}

void UndockingPart::OnChargeOff(CoreAccess core, bool ok, const std::string& message) {
  if (core.state() != State::kUndocking || undock_step_ != UndockStep::kChargeOff) return;
  if (!ok) {
    const std::string text = "Undocking failed: charging could not be switched off (" + message + ")";
    EndUndocking(core, Reason("path_failed", text), Reason("STOPPED", text));
    return;
  }
  undock_step_ = UndockStep::kDrive;
  core.effects().Replace(PlanLeave(undock_x_, undock_y_, undock_heading_, !core.ContactsBack(),
                                   Out(core, undock_distance_), core.config().dock));
}

void UndockingPart::StopUndocking(CoreAccess core, const std::optional<Reason>& failure, const Reason& why) {
  if (core.state() != State::kUndocking) return;
  if (undock_stopping_) {
    // A stop while the course stop runs wins: it ends undocking, no second way out.
    if (course_stopped_) {
      course_stopped_ = false;
      undock_failure_ = failure;
      undock_stop_why_ = why;
    }
    return;
  }
  // Before the path went to the follower nothing moves: it ends at once.
  if (undock_step_ != UndockStep::kDrive || core.effects().Pending<UndockPath>()) {
    EndUndocking(core, failure, why);
    return;
  }
  undock_stopping_ = true;
  undock_failure_ = failure;
  undock_stop_why_ = why;
  core.effects().Drop<UndockPath>();
  core.CancelDrive(why);
  core.effects().SetDue<StopRequest>(true);
  core.effects().SetDue<ActionsChanged>(true);
}

void UndockingPart::AbortUndocking(CoreAccess core, const Reason& why) {
  StopUndocking(core, std::nullopt, why);
}

void UndockingPart::OnUndockEnded(CoreAccess core, LegEnd end, const Reason& reason) {
  if (core.state() != State::kUndocking || undock_step_ != UndockStep::kDrive) return;
  if (end == LegEnd::kDone && !undock_stopping_) {
    if (!core.DockContact()) {
      Undocked(core);
      return;
    }
    undock_step_ = UndockStep::kContactEnd;
    contact_wait_since_ = core.hw().time_s;
    core.Notify("Undocking: the way out is done, waiting for the contact with the docking station to end");
    return;
  }
  // Stopped from here: the cause decided already. Otherwise the follower's: an emergency tells by itself.
  if (undock_stopping_) {
    EndUndocking(core, undock_failure_, undock_stop_why_);
  } else if (end == LegEnd::kEmergency) {
    EndUndocking(core, std::nullopt, reason);
  } else if (end == LegEnd::kGps) {
    const Reason failure("no_gps", "Undocking stopped: " + reason.message);
    EndUndocking(core, failure, failure);
  } else if (course_retried_ && course_failure_) {
    // The second way out did not get going, e.g. with the heading aligned to the course meanwhile: the course tells.
    const Reason failure("path_failed", course_failure_->message + " (leaving once more: " + reason.message + ")");
    EndUndocking(core, failure, failure);
  } else {
    const Reason failure("path_failed", "Undocking failed: " + reason.message);
    EndUndocking(core, failure, failure);
  }
}

void UndockingPart::OnHardwareStatus(CoreAccess core) {
  if (core.state() != State::kUndocking) return;
  const auto& hw = core.hw();
  if (undock_step_ == UndockStep::kPosition) {
    if (core.DockContact()) {
      return EndUndocking(core, std::nullopt, Reason("DOCK_CONTACT", "The mower is back on the docking station"));
    }
    const Reason why = core.RequestMowProblem(core.start_request());
    if (LacksPosition(why) && hw.time_s - position_wait_since_ < kUndockPositionWait) return;
    if (why.empty()) core.Notify("The position is good again");
    return GoOn(core, why);
  }
  if (undock_step_ != UndockStep::kContactEnd) return;
  if (hw.telemetry_ok && !hw.dock_contact) {
    Undocked(core);
    return;
  }
  const double waited = hw.time_s - contact_wait_since_;
  if (waited <= core.config().undock.contact_end_time) return;
  char text[128];
  std::snprintf(text, sizeof(text),
                "Undocking failed: the contact with the docking station is still reported %.1f s after the way out",
                waited);
  EndUndocking(core, Reason("path_failed", text), Reason("STOPPED", text));
}

void UndockingPart::EndUndocking(CoreAccess core, const std::optional<Reason>& failure, const Reason& why) {
  // The user 03.12.: where the course stopped the way out, the mower off the contacts leaves once more from where it
  // stands, the course measured anew: a jump of the antenna passes then, a station turned against the map stops it
  // again and ends undocking as before.
  if (failure && course_stopped_ && !course_retried_ && core.pose() && !core.DockContact() && !core.emergency() &&
      core.HoldProblem().empty()) {
    // A copy first: failure may be undock_failure_ itself.
    const Reason first = *failure;
    course_stopped_ = false;
    course_retried_ = true;
    course_failure_ = first;
    undock_stopping_ = false;
    undock_failure_.reset();
    undock_stop_why_ = Reason();
    undock_fix_start_.reset();
    core.Notify(first.message + "; leaving once more from where the mower stands");
    const double x = core.pose()->x;
    const double y = core.pose()->y;
    // The second way out is checked like the first: where it ends has to lie in an area, off the obstacles.
    const Reason end = core.UndockEndProblem(x, y);
    if (end.empty()) {
      core.effects().Replace(PlanLeave(x, y, undock_heading_, !core.ContactsBack(),
                                       Out(core, core.UndockDistance(x, y).value_or(undock_distance_)),
                                       core.config().dock));
      return;
    }
    const Reason failed("path_failed", first.message + " (leaving once more: " + end.message + ")");
    EndUndocking(core, failed, failed);
    return;
  }
  if (failure) {
    json details = json::object();
    PutReason(&details, "UNDOCKING_FAILED", *failure);
    core.AddEvent("UNDOCKING_FAILED", std::move(details));
    // No second try of the schedule after it ((7a), G15).
    core.RunEnds("UNDOCKING_FAILED", failure->code);
  }
  if (!failure) core.Notify("Undocking stopped: " + why.message);
  UndockOutcome outcome;
  outcome.for_drive = undock_for_ == DockCheck::kDrive;
  outcome.why = failure.value_or(why);
  core.effects().Replace(outcome);
  // The mower may still stand on the contacts.
  core.effects().SetDue<ChargeOn>(core.charge_stop());
  core.effects().Drop<ChargeOff>();
  core.effects().Drop<UndockPath>();
  undock_stopping_ = false;
  undock_for_ = DockCheck::kNone;
  core.SetState(State::kIdle);
}

void UndockingPart::Undocked(CoreAccess core) {
  core.AddEvent("UNDOCKED", json::object());
  core.Notify("Undocked");
  // On like a start away from the station; what changed meanwhile comes first.
  const bool for_drive = undock_for_ == DockCheck::kDrive;
  const Reason why = for_drive ? core.MoveProblem() : core.RequestMowProblem(core.start_request());
  if (!for_drive && LacksPosition(why)) {
    undock_step_ = UndockStep::kPosition;
    position_wait_since_ = core.hw().time_s;
    core.Notify("Mowing waits for a good position: " + why.message);
    return;
  }
  GoOn(core, why);
}

void UndockingPart::GoOn(CoreAccess core, const Reason& why) {
  UndockOutcome outcome;
  outcome.undocked = true;
  outcome.for_drive = undock_for_ == DockCheck::kDrive;
  outcome.why = why;
  undock_for_ = DockCheck::kNone;
  if (!outcome.why.empty()) {
    if (outcome.for_drive) {
      core.RefuseDrive(outcome.why);
    } else {
      core.RefuseStart(outcome.why);
      core.RunEnds("REFUSED", outcome.why.code);
    }
    core.SetState(State::kIdle);
    if (!outcome.for_drive) core.OnRefusedOutside(outcome.why);
  } else if (outcome.for_drive) {
    core.BeginDrive(drive_x_, drive_y_);
  } else {
    core.StartMowing();
  }
  core.effects().Replace(outcome);
}

}  // namespace mowbite_logic
