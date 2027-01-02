// Docking onto the station: the tries, their legs, the straight way without the planner and the check of the charge.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include "mowbite_logic/direct_route.h"
#include "mowbite_logic/docking_part.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

namespace {
// Corrections back to the approach point in one docking (D3, D9).
constexpr int kMaxRealigns = 2;
// D9: m the mower has to get along the leg before a stand counts, at most kRunupProgress m in kRunupTime s then; not
// within kRunupEnd m of the end of the leg; a wheel current over the limit for kRunupCurrentTime s.
constexpr double kRunupGoing = 0.02;
constexpr double kRunupProgress = 0.01;
constexpr double kRunupTime = 1.5;
constexpr double kRunupEnd = 0.02;
constexpr double kRunupCurrentTime = 0.5;
// D8 (b): a smaller correction of the odometry moves no leg.
constexpr double kOdometryMin = 0.005;
// D5: s the tone of DOCKING plays before the mower moves.
constexpr double kRedockTone = 2.0;
// s a leg that ended at its first contact waits for the driver to confirm it (the Tron takes 1.2 s).
constexpr double kSettleTime = 5.0;
}  // namespace

void DockingPart::SetTurningRadius(double radius) {
  turning_radius_ = radius;
}

DockingSequence DockingPart::NewDocking(CoreFacts core) const {
  if (docking_test_) {
    return MarkerDocking(core.config().dock, core.config().undock, core.ContactsBack(), core.config().marker);
  }
  DockConfig dock = core.config().dock;
  // The line by the marker begins where the camera finds it, and so does the one by the position.
  if (Guided(core)) dock.approach_distance = std::min(dock.approach_distance, core.config().marker.range);
  DockingSequence docking(dock, core.config().undock, StationForDocking(core), core.ContactsBack());
  if (learning_) {
    const auto offset = learner_.Station();
    docking.SetContactEnd(learner_.ContactEnd(dock.overshoot, offset ? offset->along : 0.0));
  }
  return docking;
}

DockPose DockingPart::StationForDocking(CoreFacts core) const {
  const DockPose station = core.dock().value_or(DockPose());
  if (!learning_ || !core.dock()) return station;
  const auto offset = learner_.Station();
  return offset ? ShiftedStation(station, *offset) : station;
}

Reason DockingPart::ApproachProblem(CoreFacts core) const {
  const DockingSequence docking = NewDocking(core);
  const Point2 p = docking.ApproachPoint();
  if (Reachable(core.drivable(), core.KeepOuts(), p.x, p.y)) return {};
  const double distance = docking.config().approach_distance;
  return Reason("DOCK_UNREACHABLE", "The way onto the docking station begins " + Metres(distance) +
                                        " m in front of it, outside of the mowing and navigation areas or on an "
                                        "inactive one: let an active area reach there, or place the station closer "
                                        "to one")
      .With("distance", distance);
}

Reason DockingPart::DockingProblem(CoreFacts core) const {
  Reason why = DockStartProblem(core);
  if (why.empty()) why = core.PositionProblem();
  if (why.empty()) why = core.drivable_problem();
  if (why.empty() && !core.dock()) why = Reason("NO_DOCK", "The map has no docking station: record it first");
  if (why.empty()) why = ApproachProblem(core);
  return why;
}

Reason DockingPart::StartDocking(CoreAccess core) {
  Reason why = DockingProblem(core);
  if (!why.empty()) {
    core.RefuseDrive(why);
    return why;
  }
  json details = json::object();
  PutReason(&details, "DOCKING", Reason("MANUAL", "Going home: sent by the app"));
  core.AddEvent("DOCKING", std::move(details));
  BeginDocking(core);
  return {};
}

void DockingPart::CheckDockInAreas(CoreAccess core) {
  const auto& station = core.dock();
  const auto& areas = core.drivable();
  if (!station || areas.empty()) return;
  const auto inside = [&areas](double x, double y) {
    return std::any_of(areas.begin(), areas.end(), [&](const Ring& ring) { return InsideRing(ring, x, y); });
  };
  const Point2 approach = NewDocking(core).ApproachPoint();
  Reason why;
  if (!inside(station->x, station->y)) {
    why = Reason("STATION_OUTSIDE", "The docking station lies outside of the drivable areas: record a navigation area "
                                    "around it that touches the mowing area");
  } else if (!Reachable(areas, core.KeepOuts(), approach.x, approach.y)) {
    why = Reason("APPROACH_OUTSIDE", "The point in front of the docking station lies outside of the drivable areas or on "
                                     "an inactive one: record the mowing area or a navigation area up to and around the station");
  }
  if (why.code == dock_outside_) return;
  dock_outside_ = why.code;
  if (why.empty()) return;
  json details = json::object();
  PutReason(&details, "DOCK_OUTSIDE_AREAS", why);
  core.AddEvent("DOCK_OUTSIDE_AREAS", std::move(details));
  core.Notify(why.message);
}

void DockingPart::BeginDocking(CoreAccess core) {
  docking_ = NewDocking(core);
  if (MarkerSource(core)) {
    marker_legs_ = MarkerDocking(core.config().dock, core.config().undock, core.ContactsBack(), core.config().marker);
  }
  docking_leg_due_.reset();
  docking_leg_.reset();
  docking_last_kind_ = DockingLeg::Kind::kApproach;
  docking_hold_ = false;
  settling_.reset();
  watch_since_.reset();
  watch_waited_ = false;
  watch_told_ = false;
  way_out_.reset();
  escape_tries_.reset();
  docking_failure_.reset();
  realigned_ = false;
  nudged_ = false;
  realigns_ = 0;
  realign_out_ = false;
  docking_gps_wait_ = false;
  gate_float_waited_ = false;
  docking_lost_at_.reset();
  docking_lost_times_ = 0;
  docking_obstacle_wait_ = false;
  docking_gps_since_.reset();
  docking_gps_good_since_.reset();
  docking_charge_.reset();
  docking_checked_ = false;
  docking_out_after_charge_off_.reset();
  docking_charge_touched_ = false;
  docking_charge_stopped_ = false;
  stale_contact_since_.reset();
  docking_direct_cause_.clear();
  core.SetState(State::kDocking);
  OpenTry(core);
  if (redock_) {
    // Once onto the contacts from where the mower stands, after the tone of DOCKING (TickRedock).
    nudged_ = true;
    redock_since_ = core.hw().time_s;
    core.Notify("Docking: the contact went, onto the contacts once more");
    return;
  }
  const Point2 p = docking_.ApproachPoint();
  core.Notify("Docking: to (" + Metres(p.x) + ", " + Metres(p.y) + ") in front of the docking station, then " +
         (core.ContactsBack() ? "backwards" : "forwards") + " onto it");
  NextDockingTry(core);
}

void DockingPart::NextDockingTry(CoreAccess core) {
  const auto& pose_now = core.pose();
  if (marker_docking_) return NextMarkerTry(core);
  if (redock_) {
    redock_since_ = core.hw().time_s - kRedockTone;
    return;
  }
  const bool may_use_marker = Guided(core) && !try_by_position_;
  // A try by the map starts on RTK fixed: its gate takes nothing else.
  if (!pose_now || !core.PoseFixed()) {
    // A marker in sight may guide the try without the map, then without the comparison.
    if (may_use_marker && DockPoseGood(core)) return ChooseGuide(core);
    WaitForDockingGps(core);
    return;
  }
  // A failed try is counted at once where the mower does not drive out first.
  if (docking_failure_ && !docking_.OnLine(pose_now->x, pose_now->y, pose_now->heading)) {
    CountDockingFailure(core, *docking_failure_);
    return;
  }
  docking_checked_ = false;
  DockingLeg leg = docking_.FirstLeg(pose_now->x, pose_now->y, pose_now->heading);
  // At the approach point the try chooses its way.
  if (leg.kind == DockingLeg::Kind::kLine && may_use_marker) return ChooseGuide(core);
  SetDockingLeg(core, std::move(leg));
}

std::optional<DockingLeg> DockingPart::TakeDockingLeg(CoreAccess core) {
  if (core.state() != State::kDocking || !docking_leg_due_) return std::nullopt;
  // A contact that came after the way out was set: charging off first all the same.
  if (docking_leg_due_->kind == DockingLeg::Kind::kOut) {
    DockingLeg out = std::move(*docking_leg_due_);
    docking_leg_due_.reset();
    SetDockingLeg(core, std::move(out));
    if (!docking_leg_due_) return std::nullopt;
  }
  // Backwards only once the blade of the mowing before stands; one that does not stop latches in the driver.
  if (docking_leg_due_->reverse && core.hw().blade_may_turn) return std::nullopt;
  const ObstaclePart& obstacles = core.obstacle_part();
  // Getting free backwards only while the watch sees (FindWayOut): else the try fails for the turn.
  if (docking_leg_due_->kind == DockingLeg::Kind::kEscape && docking_leg_due_->reverse && !obstacles.WatchSees()) {
    if (way_out_ && !way_out_->waited) return std::nullopt;
    Reason why = way_out_ ? way_out_->why : Reason("OUTSIDE", "no room to turn");
    docking_leg_due_.reset();
    way_out_.reset();
    why.WithMessage(why.message + "; no sight behind the mower to get free backwards (" + obstacles.WatchSource() +
                    ": " + obstacles.WatchReason() + ")")
        .With("escape_result", "none");
    TurnFailed(core, why);
    return std::nullopt;
  }
  if (docking_leg_due_->reverse && obstacles.WatchAwaited()) {
    if (!watch_waited_) return std::nullopt;
    if (!std::exchange(watch_told_, true)) core.TellBackwardsBlind("Docking");
  }
  std::optional<DockingLeg> leg;
  leg.swap(docking_leg_due_);
  if (leg->kind == DockingLeg::Kind::kLine) NoteRtk(core, "approach");
  runup_ = Runup();
  if (!leg->poses.empty()) runup_.end_along = Legs().Along(leg->poses.back().x, leg->poses.back().y);
  docking_leg_ = leg->kind;
  docking_leg_reverse_ = leg->reverse;
  docking_leg_frame_ = leg->frame;
  docking_last_kind_ = leg->kind;
  docking_hold_ = false;
  return leg;
}

void DockingPart::OnDockingContact(CoreAccess core) {
  if (docking_charge_) {
    OnChargeResult(core, docking_charge_->OnSample(ChargeSampleNow(core)));
    return;
  }
  if (settling_) {
    SettleContact(core);
    return;
  }
  // A leg onto the station failed, and before the way out the contact is there after all: the charge decides, once
  // per try. Charging that went off for the way out is allowed again.
  const bool failed_onto = OntoStation(docking_last_kind_);
  if (core.DockContact() && docking_failure_ && !docking_leg_ && failed_onto && !docking_checked_) {
    docking_leg_due_.reset();
    docking_out_after_charge_off_.reset();
    docking_failure_.reset();
    if (core.effects().Pending<ChargeOff>()) {
      core.effects().Drop<ChargeOff>();
      docking_charge_touched_ = false;
    }
    AllowChargeAgain(core);
    BeginChargeCheck(core);
    return;
  }
  if (StaleContact(core)) return;
  // On the way onto the station, or waiting there for a good position; driving out starts on the contacts.
  const bool onto = docking_leg_ && OntoStation(*docking_leg_);
  if (!onto && !docking_gps_wait_) return;
  if (core.DockContact()) {
    BeginChargeCheck(core);
    return;
  }
  if (!onto) return;
  const bool raw = core.hw().telemetry_ok && core.hw().dock_contact_raw;
  if (raw && !docking_hold_) {
    NoteContact(core);
    // G18: one zero command, the driver sends three zero frames and then nothing while the contact settles.
    docking_hold_ = true;
    core.effects().SetDue<StopRequest>(true);
    core.Notify("Docking: contact with the docking station, stopped until it is confirmed");
  } else if (!raw && docking_hold_) {
    docking_hold_ = false;
    core.Notify("Docking: the contact went away before it was confirmed, on slowly");
  }
}

void DockingPart::SettleContact(CoreAccess core) {
  if (core.DockContact()) {
    BeginChargeCheck(core);
    return;
  }
  const auto& hw = core.hw();
  if (hw.dock_contact_raw && hw.time_s - settling_->since <= kSettleTime) return;
  const SettlingLeg leg = *std::exchange(settling_, std::nullopt);
  core.Notify(hw.dock_contact_raw ? "Docking: the contact was not confirmed in time"
                                  : "Docking: the contact went away before it was confirmed");
  JudgeLegEnd(core, leg.kind, leg.end, leg.reason);
}

// The contact reported after the way out is the one of before (the driver tells its end late): it starts no check of
// the charge. Still there after undock.contact_end_time, the try fails, as undocking does.
bool DockingPart::StaleContact(CoreAccess core) {
  if (!stale_contact_since_) return false;
  const auto& hw = core.hw();
  if (hw.telemetry_ok && !hw.dock_contact) {
    stale_contact_since_.reset();
    return false;
  }
  const double waited = hw.time_s - *stale_contact_since_;
  if (waited <= core.config().undock.contact_end_time) return true;
  stale_contact_since_.reset();
  char text[128];
  std::snprintf(text, sizeof(text),
                "Docking failed: the contact with the docking station is still reported %.1f s after driving out",
                waited);
  CountDockingFailure(core, Reason("dock_failed", text), true);
  return true;
}

void DockingPart::OnDockingLegEnded(CoreAccess core, LegEnd end, const Reason& reason) {
  if (core.state() != State::kDocking || !docking_leg_) return;
  const DockingLeg::Kind kind = *docking_leg_;
  docking_leg_.reset();
  docking_hold_ = false;
  if (end == LegEnd::kEmergency) {
    core.Notify("Docking stopped: " + reason.message);
    EndDocking(core, reason);
    return;
  }
  const bool realign_out = kind == DockingLeg::Kind::kOut && std::exchange(realign_out_, false);
  if (kind == DockingLeg::Kind::kOut) {
    AllowChargeAgain(core);
    if (core.DockContact()) stale_contact_since_ = core.hw().time_s;
  }
  if (kind == DockingLeg::Kind::kEscape) {
    OnWayOutEnded(core, end, reason);
    return;
  }
  if (end == LegEnd::kGps) {
    LoseDockingPosition(core, reason);
    return;
  }
  // Stopped at its first contact: off the contacts again only once that one turned out to be none.
  const auto& hw = core.hw();
  if (OntoStation(kind) && hw.telemetry_ok && hw.dock_contact_raw && !hw.dock_contact) {
    settling_ = SettlingLeg{kind, end, reason, hw.time_s};
    return;
  }
  JudgeLegEnd(core, kind, end, reason, realign_out);
}

void DockingPart::JudgeLegEnd(CoreAccess core, DockingLeg::Kind kind, LegEnd end, const Reason& reason,
                              bool realign_out) {
  if (end != LegEnd::kDone) {
    if (kind == DockingLeg::Kind::kApproach && (reason.code == "OUTSIDE" || !reason.ways.empty())) {
      // A turn the follower refused, or a start the planner refused with the follower's ways back into the room.
      Reason why = reason.code == "OUTSIDE" ? reason : StartOutside(reason);
      if (!GetFree(core, &why)) TurnFailed(core, why);
    } else if (kind == DockingLeg::Kind::kApproach && PlannerSilent(reason)) {
      DockingWithoutPlanner(core, reason);
    } else if (kind == DockingLeg::Kind::kApproach) {
      DockingTryFailed(core, Reason("approach_failed", "The way to the docking station failed: " + reason.message));
    } else if (kind == DockingLeg::Kind::kDirect) {
      DockingTryFailed(core, 
          Reason("approach_failed", "The straight way to the docking station failed: " + reason.message)
              .With("cause", docking_direct_cause_)
              .With("direct_blocked", false));
    } else if (kind == DockingLeg::Kind::kOut && docking_failure_) {
      Reason why = *docking_failure_;
      why.message += "; then driving out failed: " + reason.message;
      CountDockingFailure(core, why);
    } else if (kind == DockingLeg::Kind::kOut && std::exchange(test_next_run_, false)) {
      CountDockingFailure(
          core, Reason("dock_failed", "Docking test: driving out of the station failed: " + reason.message), true);
    } else {
      DockingTryFailed(core, Reason("dock_failed", std::string("Docking failed on the ") + DockingLegName(kind) +
                                                       ": " + reason.message));
    }
    return;
  }
  switch (kind) {
    case DockingLeg::Kind::kApproach:
    case DockingLeg::Kind::kDirect:
      if (Guided(core) && !try_by_position_) {
        ChooseGuide(core);
      } else {
        docking_leg_due_ = docking_.Line();
      }
      break;
    case DockingLeg::Kind::kOut:
      if (realign_out) {
        core.Notify("Docking: back at the start of the line, onto it again");
        NextDockingTry(core);
      } else if (docking_failure_) {
        CountDockingFailure(core, *docking_failure_);
      } else if (std::exchange(test_next_run_, false)) {
        // The next run of the series begins at the start of the line with a sight of the marker.
        WaitForMarker(core, true);
      } else {
        NextDockingTry(core);
      }
      break;
    case DockingLeg::Kind::kLine: {
      // RTK float at the gate is no miss the first time: the try waits for RTK fixed like one that lost its
      // position. The second time in a try it is a miss, so that a station where RTK fixed does not hold ends the
      // docking.
      if (!marker_docking_ && core.pose() && core.pose()->rtk_float && !std::exchange(gate_float_waited_, true)) {
        WaitForDockingGps(core);
        break;
      }
      GateMiss miss = GateMiss::kNone;
      const Reason gate = GateProblem(core, &miss);
      if (gate.empty()) {
        gate_float_waited_ = false;
        core.Notify("Docking: through the gate, onto the contacts");
        docking_leg_due_ = Legs().AfterGate();
      } else if (miss == GateMiss::kAccuracy || miss == GateMiss::kNone || !Realign(core, "gate", gate.message)) {
        // Only beside the line or turned off it the way back helps, not a bad position.
        DockingTryFailed(core, gate);
      }
      break;
    }
    case DockingLeg::Kind::kClose: docking_leg_due_ = Legs().Contact(); break;
    case DockingLeg::Kind::kRealign: docking_leg_due_ = marker_legs_.Line(-marker_legs_.RealignBack()); break;
    case DockingLeg::Kind::kContact: {
      // Once a try, and only without any contact reported: a little back and onto the contacts again.
      const auto& hw = core.hw();
      const bool no_contact = hw.telemetry_ok && !hw.dock_contact && !hw.dock_contact_raw;
      if (no_contact && !std::exchange(nudged_, true)) {
        core.Notify("Docking: no contact at the end of the line, a little back and onto the contacts once more");
        if (json* record = history_.current()) (*record)["nudges"] = 1;
        docking_leg_due_ = Legs().Nudge();
        break;
      }
      DockingTryFailed(core, Reason("dock_failed", "Docking failed: no contact with the docking station up to " +
                                                 Metres(core.config().dock.overshoot) + " m past it"));
      break;
    }
    case DockingLeg::Kind::kNudge: docking_leg_due_ = Legs().ContactAfterNudge(); break;
    // Ended above (OnWayOutEnded).
    case DockingLeg::Kind::kEscape: break;
  }
}

bool DockingPart::GetFree(CoreAccess core, Reason* why) {
  const std::optional<EscapeWay> way = FindWayOut(core, why, &escape_tries_, -1);
  if (!way) return false;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): FindWayOut found one only with a pose
  const auto& mower = *core.pose();
  DockingLeg leg;
  leg.kind = DockingLeg::Kind::kEscape;
  leg.poses = WayOutPoses({mower.x, mower.y, mower.heading}, *way);
  leg.straight = way->curve == 0;
  leg.reverse = way->metres < 0;
  leg.speed = core.config().stuck.back_speed;
  leg.stall_time = core.config().undock.stall_time;
  way_out_ = WayOut{*why, std::nullopt, false};
  core.Notify("Docking: no room here (" + why->message + "), getting free " + WayOutText(*way));
  SetDockingLeg(core, std::move(leg));
  return true;
}

void DockingPart::OnWayOutEnded(CoreAccess core, LegEnd end, const Reason& reason) {
  if (!way_out_) return NextDockingTry(core);
  const WayOut out = *std::exchange(way_out_, std::nullopt);
  if (end == LegEnd::kDone) {
    core.Notify("Docking: got free, asking for the way again from here");
    TellFreed(core, out.why);
    NextDockingTry(core);
    return;
  }
  if (end == LegEnd::kGps) {
    WaitForDockingGps(core);
    return;
  }
  Reason why = out.why;
  why.WithMessage(why.message + "; getting free did not work (" + reason.message + ")").With("escape_result", "failed");
  TurnFailed(core, why);
}

void DockingPart::TurnFailed(CoreAccess core, const Reason& why) {
  Reason failed("approach_failed", "The way to the docking station failed: " + why.message);
  failed.fields = why.fields;
  DockingTryFailed(core, failed.With("cause", "OUTSIDE"));
}

void DockingPart::DockingWithoutPlanner(CoreAccess core, const Reason& silent) {
  const auto& pose_now = core.pose();
  Reason failed =
      Reason("approach_failed", "The way to the docking station failed: " + silent.message).With("cause", silent.code);
  if (!core.config().dock.direct) {
    DockingTryFailed(core, failed);
    return;
  }
  // The way is checked from where the mower stands, so only with a good position.
  if (!pose_now || !core.PoseGood()) {
    WaitForDockingGps(core);
    return;
  }
  // The follower holds base_link within the margin of the leg, by a position it takes up to this accuracy. Without
  // that margin it would not hold the leg to its way: not free.
  const double margin = core.config().dock.direct_margin > 0
                            ? core.config().dock.direct_margin + core.config().max_position_accuracy
                            : 0.0;
  const Point2 to = docking_.ApproachPoint();
  const DirectRouteCheck check = CheckDirectRoute({pose_now->x, pose_now->y}, to, turning_radius_, margin,
                                                  core.drivable(), core.KeepOuts());
  if (!check.free) {
    failed.message += "; the straight way is not free: " + check.why;
    DockingTryFailed(core, failed.With("direct_blocked", true));
    return;
  }
  const double distance = std::hypot(to.x - pose_now->x, to.y - pose_now->y);
  const std::string text = "No way from the planner (" + silent.message + "): straight to the point in front of the " +
                           "docking station, " + Metres(distance) + " m";
  core.AddEvent("DOCKING_DIRECT", {{"cause", silent.code},
                              {"distance", distance},
                              {"message", text},
                              {"severity", "warning"},
                              {"resume", "auto"}});
  core.Notify("Docking: " + text);
  docking_direct_cause_ = silent.code;
  if (auto leg = docking_.Direct(pose_now->x, pose_now->y)) {
    docking_leg_due_ = std::move(*leg);
  } else {
    docking_leg_due_ = docking_.Line();
  }
}

void DockingPart::DockingTryFailed(CoreAccess core, const Reason& why) {
  core.Notify(why.message);
  if (marker_docking_) return MarkerTryFailed(core, why);
  // Docking again after a lost contact is one stretch, no try follows.
  if (redock_) return CountDockingFailure(core, why, true);
  // Out to the approach point first, by a good pose; the try counts once the mower got there.
  if (core.PoseGood() && docking_last_kind_ != DockingLeg::Kind::kOut &&
      docking_.OnLine(core.pose()->x, core.pose()->y, core.pose()->heading)) {
    docking_failure_ = why;
    SetDockingLeg(core, docking_.Out(core.pose()->x, core.pose()->y, core.pose()->heading));
    return;
  }
  CountDockingFailure(core, why);
}

void DockingPart::SetDockingLeg(CoreAccess core, DockingLeg leg) {
  // Off the contacts only with charging off where the driver can stop it, like undocking (G19).
  const bool on_contacts = core.hw().telemetry_ok && (core.hw().dock_contact || core.hw().dock_contact_raw);
  if (leg.kind == DockingLeg::Kind::kOut && core.charge_stop() && on_contacts && !docking_charge_stopped_) {
    docking_out_after_charge_off_ = std::move(leg);
    docking_charge_touched_ = true;
    core.effects().SetDue<ChargeOff>(true);
    core.Notify("Docking: charging off, then out of the docking station");
    return;
  }
  docking_leg_due_ = std::move(leg);
}

void DockingPart::DockingChargeOff(CoreAccess core, bool ok, const std::string& message) {
  DockingLeg out = std::move(*docking_out_after_charge_off_);  // NOLINT(bugprone-unchecked-optional-access)
  docking_out_after_charge_off_.reset();
  if (ok) {
    docking_charge_stopped_ = true;
    docking_leg_due_ = std::move(out);
    return;
  }
  // Not off the contacts while they may still charge: docking ends where the mower stands.
  Reason why = docking_failure_.value_or(Reason("dock_failed", "Docking failed"));
  why.message += "; charging could not be switched off (" + message + "), the mower stays on the docking station";
  core.Notify(why.message);
  CountDockingFailure(core, why, true);
  charge_watch_.Unconfirm(why.code == "NO_CHARGE_CURRENT");
}

void DockingPart::AllowChargeAgain(CoreAccess core) {
  if (!docking_charge_touched_) return;
  docking_charge_touched_ = false;
  docking_charge_stopped_ = false;
  core.effects().SetDue<ChargeOn>(true);
}

ChargeSample DockingPart::ChargeSampleNow(CoreFacts core) const {
  ChargeSample sample;
  sample.time = core.hw().time_s;
  sample.contact = core.DockContact();
  sample.battery_ok = core.hw().battery_ok;
  sample.charge_current = core.hw().battery_current < 0 ? -core.hw().battery_current : 0.0;
  sample.percentage = core.hw().battery_percentage;
  return sample;
}

void DockingPart::BeginChargeCheck(CoreAccess core) {
  NoteContact(core);
  settling_.reset();
  // The mower stands since the first raw contact: the leg ends, nothing drives while the charge is checked.
  CancelDockingLeg(core, Reason("STOPPED", "Contact with the docking station"));
  docking_gps_wait_ = false;
  docking_checked_ = true;
  docking_charge_.emplace(core.config().charge, core.hw().time_s);
  core.Notify("Docking: contact with the docking station, checking the charge");
  OnChargeResult(core, docking_charge_->OnSample(ChargeSampleNow(core)));
}

void DockingPart::OnChargeResult(CoreAccess core, ChargeCheck::Result result) {
  if (result == ChargeCheck::Result::kWaiting) return;
  const ChargeCheck check = *docking_charge_;
  docking_charge_.reset();
  char text[240];
  switch (result) {
    case ChargeCheck::Result::kCharging:
      std::snprintf(text, sizeof(text), "Docking: charging at %.2f A", check.max_current());
      core.Notify(text);
      NoteCharge(core, check.max_current());
      Docked(core);
      return;
    case ChargeCheck::Result::kFull:
      std::snprintf(text, sizeof(text), "Docking: the contact held, the battery at %d %% needs no charge current",
                    check.percentage());
      core.Notify(text);
      NoteCharge(core, check.max_current());
      Docked(core);
      return;
    case ChargeCheck::Result::kContactLost:
      DockingTryFailed(core, 
          Reason("dock_failed", "Docking failed: the contact with the docking station went away while the charge "
                                "was checked"));
      return;
    case ChargeCheck::Result::kNoCharge:
    default: {
      std::snprintf(text, sizeof(text),
                    "Docking failed: no charge current on the contacts within %.0f s (at most %.2f A, %.2f A "
                    "needed below %.0f %%, the battery at %d %%)",
                    core.config().charge.timeout, check.max_current(), core.config().charge.current,
                    core.config().charge.expected_below, check.percentage());
      const Reason why = Reason("NO_CHARGE_CURRENT", text)
                             .With("current", check.max_current())
                             .With("limit", core.config().charge.current);
      if (!docking_.LastTry() && !Series()) {
        DockingTryFailed(core, why);
        return;
      }
      // The last try leaves the mower on the contacts: a person has to look anyway, and charging may still begin.
      core.Notify(why.message);
      CountDockingFailure(core, why, true);
      charge_watch_.Unconfirm(true);
      return;
    }
  }
}

// NOLINTNEXTLINE(performance-unnecessary-value-param): may alias
void DockingPart::CountDockingFailure(CoreAccess core, Reason why, bool last) {
  docking_failure_.reset();
  realigned_ = false;
  nudged_ = false;
  realign_out_ = false;
  gate_float_waited_ = false;
  docking_lost_times_ = 0;
  // In a series of docking.test the first failure ends it.
  const bool again = docking_.Failed() && !last && !Series();
  const bool unattended = why.code == "POSITION_UNSTABLE" && !docking_test_ && !Series();
  const char* type = again ? "DOCKING_RETRY" : "DOCKING_FAILED";
  if (!again) TestRunEnded(core, why);
  json details = json::object();
  PutReason(&details, type, Reason(why).With("attempts", docking_.failures()).With("guide", Guide()));
  core.AddEvent(type, std::move(details));
  CloseTry(again ? "retry" : "failed", why.code);
  // Each try chooses its way anew.
  if (!docking_test_) marker_docking_ = try_by_marker_ = try_by_position_ = false;
  if (!again) {
    core.Notify("Docking failed, tries: " + std::to_string(docking_.failures()));
    EndDocking(core, Reason("STOPPED", why.message));
    if (unattended) core.OnDockingWithoutPosition(why);
    return;
  }
  core.Notify("Docking: try " + std::to_string(docking_.failures() + 1) + " of " +
                     std::to_string(docking_.config().retry_count + 1));
  OpenTry(core);
  NextDockingTry(core);
}

// Lost for the kLostPauses-th time within kLostPlace m the try failed: the waits would go on without end where the
// position is good only while the mower stands.
void DockingPart::LoseDockingPosition(CoreAccess core, const Reason& reason) {
  const auto& pose = core.pose();
  const Point2 here = pose ? Point2{pose->x, pose->y} : docking_lost_at_.value_or(docking_.ApproachPoint());
  if (!docking_lost_at_ || Distance(here, *docking_lost_at_) > kLostPlace) {
    docking_lost_at_ = here;
    docking_lost_times_ = 0;
  }
  if (++docking_lost_times_ < kLostPauses) return WaitForDockingGps(core);
  DockingTryFailed(core, Reason("POSITION_UNSTABLE", "Docking failed: the position was lost " +
                                                         std::to_string(kLostPauses) +
                                                         " times without getting 1 m on (" + reason.message + ")")
                             .With("times", kLostPauses - 1));
}

void DockingPart::WaitForDockingGps(CoreAccess core) {
  docking_leg_due_.reset();
  settling_.reset();
  docking_gps_wait_ = true;
  docking_gps_since_.reset();
  docking_gps_good_since_.reset();
  core.Notify(marker_docking_ ? "Docking waits for the marker" : "Docking waits for a good position");
}

void DockingPart::TickDocking(CoreAccess core, double now_s) {
  TickWatch(core, now_s);
  const auto& mower = core.pose();
  // Poses of the marker age also while a leg in the map drives.
  AgeDockPose(now_s);
  if (redock_since_) return TickRedock(core, now_s);
  if (LegActive()) {
    TickRunup(core, now_s);
    TickOdometry(core);
  }
  if (docking_charge_) {
    OnChargeResult(core, docking_charge_->OnTick(now_s));
    return;
  }
  if (docking_obstacle_wait_) return;
  if (marker_docking_) return TickMarkerDocking(core, now_s);
  if (!docking_gps_wait_) return;
  if (!docking_gps_since_) docking_gps_since_ = now_s;
  if (core.PoseFixed()) {
    if (!docking_gps_good_since_) docking_gps_good_since_ = now_s;
    if (now_s - *docking_gps_good_since_ < core.config().gps_wait_time) return;
    docking_gps_wait_ = false;
    core.Notify("Docking goes on: the position is good again");
    NextDockingTry(core);
    return;
  }
  docking_gps_good_since_.reset();
  const double wait = std::max(core.config().gps_timeout, core.config().dock.fix_wait);
  if (now_s - *docking_gps_since_ < wait) return;
  // Why it waited in vain, with the names of a refused start.
  char text[128];
  std::snprintf(text, sizeof(text), "Docking failed: no good position for %.0f s", wait);
  Reason why;
  if (!mower) {
    why = Reason("NO_POSITION", std::string(text) + ": no position from the localization");
  } else if (!mower->orientation_valid) {
    why = Reason("NO_HEADING", std::string(text) + ": the heading is not known");
  } else {
    why = core.AccuracyReason(mower->position_accuracy, core.config().max_position_accuracy);
    why.message = std::string(text) + ": " + (core.PoseGood() ? "only RTK float" : why.message);
  }
  const bool test = docking_test_ || Series();
  CountDockingFailure(core, why, true);
  if (!test && why.code != "NO_HEADING") core.OnDockingWithoutPosition(why);
}

bool DockingPart::TowardsStation() const {
  const auto towards = [](DockingLeg::Kind kind) {
    return kind == DockingLeg::Kind::kApproach || kind == DockingLeg::Kind::kDirect;
  };
  return (docking_leg_ && towards(*docking_leg_)) || (docking_leg_due_ && towards(docking_leg_due_->kind));
}

std::optional<DockingPart::ObstacleLeg> DockingPart::ObstacleLegNow() const {
  // While docking waits, the leg it stopped: a thing behind a leg backwards holds until it is seen free behind.
  if (docking_obstacle_wait_) return obstacle_wait_leg_;
  const auto near = [](DockingLeg::Kind kind) {
    return kind != DockingLeg::Kind::kApproach && kind != DockingLeg::Kind::kDirect &&
           kind != DockingLeg::Kind::kEscape;
  };
  if (docking_leg_) {
    if (docking_hold_) return std::nullopt;
    return ObstacleLeg{docking_leg_reverse_, near(*docking_leg_)};
  }
  if (docking_leg_due_) return ObstacleLeg{docking_leg_due_->reverse, near(docking_leg_due_->kind)};
  return std::nullopt;
}

bool DockingPart::WatchWanted(CoreFacts core) const {
  if (core.state() != State::kDocking || core.obstacle_part().watch().empty() || core.obstacle_part().mode() < 1) {
    return false;
  }
  if (MarkerWanted(core)) return true;
  const auto leg = ObstacleLegNow();
  return leg && (leg->reverse || leg->living_only);
}

void DockingPart::TickWatch(CoreFacts core, double now_s) {
  if (!WatchWanted(core)) return;
  if (!watch_since_) watch_since_ = now_s;
  if (now_s - *watch_since_ >= core.config().obstacle.watch_wait) watch_waited_ = true;
  if (way_out_ && docking_leg_due_ && docking_leg_due_->kind == DockingLeg::Kind::kEscape) {
    if (!way_out_->watch_since) way_out_->watch_since = now_s;
    if (now_s - *way_out_->watch_since >= core.config().obstacle.watch_wait) way_out_->waited = true;
  }
}

void DockingPart::ObstacleHold(CoreAccess core, bool hold, const Reason& why) {
  if (hold == docking_obstacle_wait_ || core.state() != State::kDocking) return;
  if (hold) {
    const auto leg = ObstacleLegNow();
    if (!leg) return;
    obstacle_wait_leg_ = *leg;
    CancelDockingLeg(core, why);
    docking_obstacle_wait_ = true;
    core.Notify("Docking waits: " + why.message);
    return;
  }
  docking_obstacle_wait_ = false;
  core.Notify("Docking goes on: the way is free again");
  NextDockingTry(core);
}

void DockingPart::CancelDockingLeg(CoreAccess core, const Reason& why) {
  docking_leg_due_.reset();
  if (!docking_leg_) return;
  docking_leg_.reset();
  docking_hold_ = false;
  core.CancelDrive(why);
  core.effects().SetDue<StopRequest>(true);
}

void DockingPart::Docked(CoreAccess core) {
  nudged_ = false;
  charge_watch_.Confirm();
  core.AddEvent("DOCKED", {{"guide", Guide()}});
  BeginStay(core, true);
  Learn(core);
  CloseTry("docked", "");
  CheckContacts(core);
  core.Notify("Docked");
  if (Series()) {
    TestRunEnded(core, Reason());
    if (test_run_ < test_runs_) return DriveOutForNextRun(core);
  }
  EndDocking(core, Reason("STOPPED", "Docked"));
}

void DockingPart::EndDocking(CoreAccess core, const Reason& why) {
  // A run of a series ended on its way by a stop of any kind.
  TestRunEnded(core, Reason("STOPPED", why.message));
  CloseTry("aborted", why.code);
  CancelDockingLeg(core, why);
  settling_.reset();
  docking_failure_.reset();
  docking_gps_wait_ = false;
  docking_obstacle_wait_ = false;
  docking_charge_.reset();
  docking_out_after_charge_off_.reset();
  AllowChargeAgain(core);
  EndMarkerDocking();
  redock_ = false;
  redock_since_.reset();
  realign_out_ = false;
  core.SetState(State::kIdle);
}

namespace {
// To digits after the point, for the history.
double Rounded(double value, int digits) {
  const double scale = std::pow(10.0, digits);
  return std::round(value * scale) / scale;
}
}  // namespace

void DockingPart::OpenTry(CoreFacts core) {
  if (history_.current()) return;
  try_gate_s_.reset();
  try_contact_s_.reset();
  const double unix_s = core.hw().time_s + core.clock_offset();
  history_.Begin(json{{"t", core.clock_safe() ? json(std::llround(unix_s)) : json()},
                      {"job_id", core.JobId().empty() ? json() : json(core.JobId())},
                      {"try", docking_.failures() + 1},
                      {"guide", nullptr},
                      {"gate", nullptr},
                      {"rtk", {{"approach", nullptr}, {"gate", nullptr}}},
                      {"contact", nullptr},
                      {"nudges", 0},
                      {"realigns", json::array()},
                      {"redock", redock_},
                      {"learned", Learned(core)}});
  contact_along_.reset();
  contact_fixed_ = false;
  gate_fixed_ = false;
  odometry_moved_ = false;
}

void DockingPart::CloseTry(const std::string& result, const std::string& reason) {
  json* record = history_.current();
  if (!record) return;
  (*record)["guide"] = Guide();
  history_.End(result, reason);
  learner_.SetDockedLast(result == "docked");
}

void DockingPart::NoteRtk(CoreFacts core, const char* where) {
  if (json* record = history_.current()) (*record)["rtk"][where] = core.RtkFixed() ? "fixed" : "not_fixed";
}

void DockingPart::NoteGate(CoreFacts core, double across, double heading_off, float accuracy) {
  try_gate_s_ = core.hw().time_s;
  gate_fixed_ = core.RtkFixed();
  NoteRtk(core, "gate");
  if (json* record = history_.current()) {
    (*record)["gate"] = {{"across", Rounded(across, 3)},
                         {"heading", Rounded(heading_off * 180.0 / M_PI, 1)},
                         {"accuracy", Rounded(accuracy, 3)}};
  }
}

void DockingPart::NoteContact(CoreFacts core) {
  json* record = history_.current();
  if (!record || try_contact_s_) return;
  try_contact_s_ = core.hw().time_s;
  const auto& pose = core.pose();
  json contact = {{"along", nullptr}, {"gate_s", nullptr}, {"charge_s", nullptr}, {"current", nullptr}};
  // Along the line of the station in the map, as recorded: past it positive.
  if (pose && !marker_docking_ && core.dock()) {
    contact_along_ = OffsetOnStation(*core.dock(), core.ContactsBack(), pose->x, pose->y, pose->heading).along;
    contact_fixed_ = core.RtkFixed();
    contact["along"] = Rounded(*contact_along_, 3);
  }
  if (try_gate_s_) contact["gate_s"] = Rounded(*try_contact_s_ - *try_gate_s_, 1);
  (*record)["contact"] = std::move(contact);
}

void DockingPart::NoteCharge(CoreFacts core, double current) {
  json* record = history_.current();
  if (!record || !try_contact_s_ || !(*record)["contact"].is_object()) return;
  (*record)["contact"]["charge_s"] = Rounded(core.hw().time_s - *try_contact_s_, 1);
  (*record)["contact"]["current"] = Rounded(current, 2);
}

bool DockingPart::Realign(CoreAccess core, const char* cause, const std::string& text) {
  const auto& pose = core.pose();
  if (realigns_ >= kMaxRealigns || marker_docking_ || redock_ || !pose || !core.PoseGood() ||
      !docking_.OnLine(pose->x, pose->y, pose->heading)) {
    return false;
  }
  realigns_++;
  core.AddEvent("DOCKING_REALIGN", {{"cause", cause},
                                    {"correction", realigns_},
                                    {"of", kMaxRealigns},
                                    {"message", text},
                                    {"severity", "info"},
                                    {"resume", "auto"}});
  core.Notify("Docking: " + text + "; back to the start of the line (" + std::to_string(realigns_) + " of " +
              std::to_string(kMaxRealigns) + ")");
  if (json* record = history_.current()) (*record)["realigns"].push_back(cause);
  realign_out_ = true;
  SetDockingLeg(core, docking_.Out(pose->x, pose->y, pose->heading));
  return true;
}

void DockingPart::TickRunup(CoreAccess core, double now_s) {
  if (marker_docking_ || docking_leg_frame_ != LegFrame::kMap || !docking_leg_ ||
      (*docking_leg_ != DockingLeg::Kind::kLine && *docking_leg_ != DockingLeg::Kind::kContact)) {
    return;
  }
  const auto& hw = core.hw();
  const auto& pose = core.pose();
  if (!pose || (hw.telemetry_ok && (hw.dock_contact || hw.dock_contact_raw))) return;
  const double limit = core.config().dock.wheel_current;
  const bool over =
      limit > 0 && hw.telemetry_ok && std::max(std::abs(hw.left.current), std::abs(hw.right.current)) > limit;
  if (!over) {
    runup_.current_since.reset();
  } else if (!runup_.current_since) {
    runup_.current_since = now_s;
  }
  const double along = docking_.Along(pose->x, pose->y);
  if (!runup_.start) runup_.start = along;
  if (!runup_.moving && along - *runup_.start >= kRunupGoing) {
    runup_.moving = true;
    runup_.anchor_s = now_s;
    runup_.anchor_along = along;
  }
  char text[160];
  text[0] = '\0';
  if (runup_.current_since && now_s - *runup_.current_since >= kRunupCurrentTime) {
    std::snprintf(text, sizeof(text), "a wheel current over %.1f A before the contact, running up against something",
                  limit);
  } else if (runup_.moving && along - runup_.anchor_along > kRunupProgress) {
    runup_.anchor_s = now_s;
    runup_.anchor_along = along;
  } else if (runup_.moving && now_s - runup_.anchor_s >= kRunupTime && runup_.end_along - along > kRunupEnd) {
    std::snprintf(text, sizeof(text), "no way along the line for %.1f s before the contact, running up against "
                  "something", now_s - runup_.anchor_s);
  }
  if (text[0] == '\0') return;
  CancelDockingLeg(core, Reason("STOPPED", text));
  if (Realign(core, "runup", text)) return;
  DockingTryFailed(core, Reason("dock_failed", std::string("Docking failed: ") + text));
}

void DockingPart::TickOdometry(CoreAccess core) {
  if (odometry_moved_ || !gate_fixed_ || !learning_ || marker_docking_ || redock_ ||
      docking_leg_frame_ != LegFrame::kMap || docking_leg_ != DockingLeg::Kind::kContact || core.RtkFixed()) {
    return;
  }
  const auto offset = learner_.OdometryOffset();
  const auto& pose = core.pose();
  if (!offset || std::abs(*offset) < kOdometryMin || !pose) return;
  odometry_moved_ = true;
  const double end = runup_.end_along - docking_.config().approach_distance + *offset;
  const double from = docking_.Along(pose->x, pose->y);
  if (docking_.config().approach_distance + end - from < 2 * kRunupEnd) return;
  CancelDockingLeg(core, Reason("STOPPED", "The fix went on the contact stretch, its end moved for the odometry"));
  core.Notify("Docking: without a fix, the end of the contact stretch moved by " + Metres(*offset) +
              " m for the odometry");
  if (json* record = history_.current()) (*record)["learned"]["odometry"] = Rounded(*offset, 3);
  docking_leg_due_ = docking_.Contact(from, end);
}

json DockingPart::Learned(CoreFacts core) const {
  if (!learning_ || redock_ || marker_docking_ || !core.dock()) return nullptr;
  json learned = json::object();
  if (const auto station = learner_.Station()) {
    learned["along"] = Rounded(station->along, 3);
    learned["across"] = Rounded(station->across, 3);
    learned["heading"] = Rounded(station->heading * 180.0 / M_PI, 1);
  }
  const auto station = learner_.Station();
  if (const auto end = learner_.ContactEnd(core.config().dock.overshoot, station ? station->along : 0.0)) {
    learned["contact_end"] = Rounded(*end, 3);
  }
  return learned.empty() ? json() : learned;
}

void DockingPart::Learn(CoreAccess core) {
  const auto& pose = core.pose();
  if (!learning_ || redock_ || docking_test_ || marker_docking_ || try_by_marker_ || !pose || !core.dock()) return;
  // Only where the position was as good as the station needs, RTK fixed (G19 confirmed the charge already).
  if (!core.RtkFixed() || !pose->orientation_valid || !DockAccurate(*pose, core.DockAccuracyLimit())) return;
  DockedSample sample;
  sample.station = OffsetOnStation(*core.dock(), core.ContactsBack(), pose->x, pose->y, pose->heading);
  if (contact_along_ && contact_fixed_) sample.contact_along = contact_along_;
  if (contact_along_ && !contact_fixed_ && gate_fixed_) sample.odometry = *contact_along_ - sample.station->along;
  if (!learner_.AddDocked(sample)) return;
  const StationOffset& at = *sample.station;
  char text[220];
  std::snprintf(text, sizeof(text),
                "The mower docked %.3f m along, %.3f m beside and %.1f deg turned off the recorded station %zu times "
                "in a row: was the docking station moved? Record it anew",
                at.along, at.across, at.heading * 180.0 / M_PI, DockLearner::kMovedInRow);
  json details = {{"along", Rounded(at.along, 3)},
                  {"across", Rounded(at.across, 3)},
                  {"heading", Rounded(at.heading * 180.0 / M_PI, 1)}};
  PutReason(&details, "DOCK_MOVED", Reason("STATION_MOVED", text));
  core.AddEvent("DOCK_MOVED", std::move(details));
  core.Notify(text);
}

void DockingPart::CheckContacts(CoreAccess core) {
  if (!core.clock_safe()) return;
  const auto unix_s = static_cast<int64_t>(std::llround(core.hw().time_s + core.clock_offset()));
  const ContactQuality quality = ContactQualityOf(history_.tries(), learner_, unix_s);
  const double expected = core.config().charge.time;
  if (!learner_.ContactsCheckDue(quality, expected, unix_s)) return;
  char text[240];
  std::snprintf(text, sizeof(text),
                "The contacts of the docking station want a look: the charge confirmed after %s s (expected %.0f s), "
                "%d losses on the station in 7 days, %d of the last 10 tries backed off once. Clean the contacts",
                quality.confirm_time ? Metres(*quality.confirm_time).c_str() : "-", expected, quality.losses,
                quality.nudges);
  json details = {{"confirm_time", quality.confirm_time ? json(Rounded(*quality.confirm_time, 1)) : json()},
                  {"current", quality.current ? json(Rounded(*quality.current, 2)) : json()},
                  {"losses", quality.losses},
                  {"nudges", quality.nudges}};
  PutReason(&details, "DOCK_CONTACTS_CHECK", Reason("CONTACTS_CHECK", text));
  core.AddEvent("DOCK_CONTACTS_CHECK", std::move(details));
  core.Notify(text);
}

std::string DockingPart::RedockProblem(CoreFacts core) const {
  if (stay_.redocked) return "it docked again once in this stay already";
  if (stay_.disturbed) return "an emergency, a lift or a call of the app came since DOCKED";
  if (core.emergency()) return "an emergency is on";
  if (core.hw().blade_may_turn) return "the blade may turn";
  const auto& pose = core.pose();
  if (!stay_.docked_at || !pose) return "no position from DOCKED or now";
  const double moved = std::hypot(pose->x - stay_.docked_at->x, pose->y - stay_.docked_at->y);
  const double limit = core.config().dock.redock_distance;
  if (!(moved <= limit)) {
    return "the mower moved " + Metres(moved) + " m since DOCKED, more than " + Metres(limit) + " m";
  }
  if (!core.DockingTone()) return "no confirmed speaker for the tone, or the quiet time";
  Reason why = DockingProblem(core);
  if (!why.empty()) return why.message;
  // At most redock_distance and the overshoot onto the contacts.
  const DockingSequence docking = NewDocking(core);
  const double way = docking.config().approach_distance + docking.config().overshoot -
                     docking.Along(pose->x, pose->y);
  if (way < kRunupEnd || way > limit + docking.config().overshoot) {
    return "the contacts are " + Metres(way) + " m along the line from here";
  }
  return {};
}

void DockingPart::Redock(CoreAccess core) {
  const std::string no = RedockProblem(core);
  if (!no.empty()) {
    core.Notify("Charging lost, no docking again: " + no);
    return;
  }
  stay_.redocked = true;
  json details = json::object();
  PutReason(&details, "DOCKING",
            Reason("CONTACT_LOST", "The contact with the docking station went while the mower stood on it: once "
                                   "more onto the contacts"));
  core.AddEvent("DOCKING", std::move(details));
  redock_ = true;
  BeginDocking(core);
}

void DockingPart::TickRedock(CoreAccess core, double now_s) {
  if (now_s - *redock_since_ < kRedockTone) return;  // NOLINT(bugprone-unchecked-optional-access): checked by caller
  redock_since_.reset();
  const auto& pose = core.pose();
  if (!pose || !core.PoseGood()) return WaitForDockingGps(core);
  const double end = docking_.config().overshoot;
  const double way = docking_.config().approach_distance + end - docking_.Along(pose->x, pose->y);
  if (way < kRunupEnd || way > core.config().dock.redock_distance + end) {
    CountDockingFailure(core, Reason("dock_failed", "Docking again failed: the contacts are " + Metres(way) +
                                                        " m along the line from here"),
                        true);
    return;
  }
  SetDockingLeg(core, docking_.Contact(docking_.Along(pose->x, pose->y), end));
}

void DockingPart::BeginStay(CoreFacts core, bool by_docking) {
  const auto& pose = core.pose();
  const auto here = pose ? std::optional<Point2>(Point2{pose->x, pose->y}) : std::nullopt;
  const bool same_place = stay_.docked_at && here &&
                          std::hypot(here->x - stay_.docked_at->x, here->y - stay_.docked_at->y) <=
                              core.config().dock.redock_distance;
  // A docking of its own or another place begins a stay; docking again after a lost contact stays in the one before.
  if ((by_docking && !redock_) || !same_place) stay_ = Stay();
  stay_.docked_at = here;
}

json DockingPart::Learned() const {
  const auto offset = [](const std::optional<StationOffset>& o) {
    return o ? json{{"along", o->along}, {"across", o->across}, {"heading", o->heading * 180.0 / M_PI}} : json();
  };
  const auto value = [](const std::optional<double>& v) { return v ? json(*v) : json(); };
  const DockLearnLimits& limits = learner_.limits();
  const json samples = learner_.ToJson();
  return {{"active", learning_},
          {"station", offset(learner_.Station())},
          {"station_median", offset(learner_.StationMedian())},
          {"contact_along", value(learner_.ContactMedian())},
          {"odometry_offset", value(learner_.OdometryOffset())},
          {"samples",
           {{"station", samples["station"].size()},
            {"contact", samples["contact"].size()},
            {"odometry", samples["odometry"].size()}}},
          {"limits",
           {{"along", limits.along},
            {"across", limits.across},
            {"heading", limits.heading * 180.0 / M_PI},
            {"contact_margin", limits.contact_margin},
            {"odometry", limits.odometry}}}};
}

}  // namespace mowbite_logic
