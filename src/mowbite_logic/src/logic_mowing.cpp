#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/mowing_part.h"

namespace mowbite_logic {

void MowingPart::StartAtFoot(JobStep* step, double x, double y) {
  std::vector<JobPose>& poses = step->path.poses;
  const size_t i = step->start_index;
  if (i + 1 >= poses.size()) return;
  JobPose& a = poses[i];
  const JobPose& b = poses[i + 1];
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  if (!(length > 0)) return;
  const double along = ((x - a.x) * (b.x - a.x) + (y - a.y) * (b.y - a.y)) / length;
  if (along <= 0) return;
  if (along >= length - kBackDone) {
    if (i + 2 < poses.size()) step->start_index = i + 1;
    return;
  }
  a.x += (b.x - a.x) * along / length;
  a.y += (b.y - a.y) * along / length;
}

std::string MowingPart::ReadStartRequest(CoreFacts core, const json& params, StartRequest* request,
                                         std::string* field) const {
  const auto fail = [field](const char* name, const std::string& text) {
    *field = name;
    return text;
  };
  // Never all areas in place of a list the OS cannot take.
  if (params.contains("areas")) return fail("areas", "areas: not taken, tasks names the areas of the job");
  StartRequest asked;
  asked.restart = params.value("restart", false);
  if (params.contains("tasks")) {
    if (params["tasks"].empty()) return fail("tasks", "tasks: the list is empty");
    std::set<std::string> seen;
    for (const json& task : params["tasks"]) {
      const std::string id = task["area_id"].get<std::string>();
      if (!seen.insert(id).second) return fail("tasks", "tasks: the area " + id + " is in the list twice");
      // Without a map yet the start is refused for that.
      if (core.mow_map_problem().empty() && !job_.HasArea(id)) {
        return fail("tasks", "tasks: " + id + " is no mowing area of the map");
      }
      asked.tasks.push_back(id);
    }
  }
  *request = std::move(asked);
  return "";
}

Reason MowingPart::RequestStart(CoreAccess core, StartRequest request, const Reason& node_problem,
                                CommandOutcome* out) {
  Reason why = core.StartProblem(request.tasks);
  if (why.empty()) why = node_problem;
  if (why.empty()) why = core.obstacle_part().LetGoForStart(core.LeavesForwards(), !core.FromAway());
  if (!why.empty()) {
    core.RefuseStart(why);
    return why;
  }
  if (core.AnnounceRemote(out)) return {};
  start_request_ = std::move(request);
  // On the docking station the reference check comes first; its refusal is an event of its own.
  out->result["check"] = core.DockContact();
  if (core.DockContact()) {
    core.BeginDockCheck(DockCheck::kMowing);
  } else {
    core.StartMowing();
  }
  return {};
}

void MowingPart::PrepareStart(CoreAccess core) {
  // The planner learns of a dropped job by JOB_RESET.
  const StartRequest request = std::exchange(start_request_, StartRequest());
  if (BeginsNewJob(request)) {
    if (!core.JobId().empty()) core.AddEvent("JOB_RESET", JobEndDetails());
    job_.Reset();
  }
  // A job not begun takes the list as asked: one that names every area does not grow with the map.
  if (!job_.Unfinished()) {
    job_.SetTasks(request.tasks);
    job_.SetAngle(request.angle_offset_deg);
  }
  job_.SetPassOver(request.pass_over);
  // Planned anew on every start, the map may have changed; the fingerprint keeps the place if the plan is the same.
  job_.Restore(job_.progress());
  plan_outdated_ = false;
  leg_ = Leg::kNone;
  stopping_ = false;
  approached_ = false;
  blade_carry_ = carry_refused_ = false;
  outside_ = back_inside_ = edge_respin_ = turn_waits_ = false;
  planner_silent_ = 0;
  announced_area_.clear();
  cut_.reset();
  cutting_added_.clear();
  recut_ = detour_ = hold_on_lane_ = avoid_failed_ = false;
  cut_retries_ = 0;
  DropAhead();
  lost_at_.reset();
  lost_times_ = 0;
}

std::vector<JobPose> MowingPart::LaneAhead(double x, double y, double heading) const {
  if (plan_outdated_) return {};
  if (const LeftOutPiece* piece = job_.Retry()) {
    const JobPath* path = job_.Path(piece->path);
    if (!path) return {};
    // The piece ends the lane.
    JobPath lane = *path;
    lane.poses.resize(static_cast<size_t>(piece->last) + 1);
    return mowbite_logic::LaneAhead(lane, job_.progress().retry_index, x, y, heading);
  }
  const JobPath* path = job_.CurrentPath();
  if (!path) return {};
  const int index = job_.progress().index;
  // Also on the way home, where that leg is over.
  const int from = follow_of_ == JobStandsOn() ? std::min(static_cast<int>(followed_), index) : index;
  return mowbite_logic::LaneAhead(*path, from, x, y, heading);
}

void MowingPart::DropPlan() {
  if (leg_ == Leg::kPlanning || leg_ == Leg::kCutting) leg_ = Leg::kNone;
  job_.Restore(job_.progress());
  plan_outdated_ = false;
  cut_.reset();
  cutting_added_.clear();
  recut_ = detour_ = false;
  approached_ = false;
  blade_carry_ = false;
  way_on_.reset();
  resume_.reset();
  no_start_.reset();
  follow_of_.reset();
  DropAhead();
}

void MowingPart::ApplySkips(CoreAccess core) {
  // Its events carry the client of the skip, also after the leg stopped.
  const std::string client = core.client();
  if (core.client().empty()) core.client() = skip_client_;
  skipped_.reset();
  drive_on_ = false;
  back_.reset();
  way_out_.reset();
  resume_.reset();
  rejoin_ = false;
  blade_carry_ = false;
  if (skip_area_) {
    if (const JobArea* area = job_.CurrentArea()) core.AreaSkipped(*area, skip_why_);
    job_.SkipArea();
    // A plan or cut on its way is for the skipped area.
    if (leg_ == Leg::kPlanning || leg_ == Leg::kCutting) leg_ = Leg::kNone;
    cut_.reset();
    detour_ = false;
  } else if (skip_path_ && job_.Retry()) {
    Retried(core, false, Reason("MANUAL", "The piece was skipped"));
  } else if (skip_path_ && job_.HasPlan()) {
    const JobProgress left = job_.progress();
    job_.SkipPath();
    // Still in its plan: the path left is a checked way on where the planner finds none (OnLegEnded).
    if (job_.HasPlan()) skipped_ = left;
  }
  if (skip_area_ || skip_path_) {
    approached_ = false;
    spinup_since_.reset();
    core.CheckpointNow();
  }
  skip_area_ = skip_path_ = false;
  skip_why_ = Reason();
  skip_client_.clear();
  core.client() = client;
}

void MowingPart::Pause(CoreAccess core, int why, const Reason& reason) {
  if (core.state() != State::kMowing) return;
  if (why == kPauseGps) {
    LosePosition(core, reason, leg_ == Leg::kFollow);
  } else {
    Hold(core, why, reason);
  }
}

void MowingPart::OnPositionJump(CoreAccess core, double distance_m) {
  if ((pause_ & kPauseWaitsForUser) && !(pause_ & kPauseGps)) return;
  Reason why = core.AccuracyReason(static_cast<float>(distance_m), core.config().max_position_accuracy);
  Pause(core, kPauseGps, why.WithMessage("The position jumped (" + why.message + ")"));
}

void MowingPart::LosePosition(CoreAccess core, const Reason& reason, bool on_path) {
  // Lost while the mower stands in another pause, or again in this one: no new loss.
  if (pause_ != 0) {
    Hold(core, kPauseGps, reason);
    return;
  }
  const auto& mower = core.pose();
  const JobPose* job_pose = job_.CurrentPose();
  std::optional<JobPose> here;
  if (mower) {
    here = JobPose{mower->x, mower->y, mower->heading};
  } else if (lost_at_) {
    here = lost_at_;
  } else if (job_pose) {
    here = *job_pose;
  }
  if (here && (!lost_at_ || std::hypot(here->x - lost_at_->x, here->y - lost_at_->y) > kLostPlace)) {
    lost_at_ = here;
    lost_times_ = 0;
  }
  if (here) ++lost_times_;
  const auto unstable = [&](const std::string& message) {
    return Reason("POSITION_UNSTABLE", message + " (" + reason.message + ")").With("times", lost_times_ - 1);
  };
  if (lost_times_ >= kLostPauses) {
    Hold(core, kPauseFault,
         unstable("The position was lost again after " + std::to_string(lost_times_ - 1) +
                  " waits without getting 1 m on"));
    return;
  }
  if (here && lost_times_ >= kLostLeavesOut) {
    // Before the pose the job stands at everything is mowed: nothing there to leave out.
    const bool before = static_cast<int>(followed_) < job_.progress().index;
    if (job_.Retry()) {
      Retried(core, false, Reason("POSITION_UNSTABLE", "The position was lost again on the piece mowed again"));
    } else if (on_path && !before && !LeaveOutHere(core, *here) && job_.OpenPieces() >= kLeftOutMax) {
      Hold(core, kPauseFault,
           unstable("The position was lost again with " + std::to_string(kLeftOutMax) +
                    " pieces of the area left out").With("pieces", job_.OpenPieces()));
      return;
    }
  }
  Hold(core, kPauseGps, reason);
}

bool MowingPart::LeaveOutHere(CoreAccess core, const JobPose& here) {
  const JobPath* path = job_.CurrentPath();
  // A strip leaves no room to come back for a piece: there the mower waits for the position.
  if (!path || !job_.CurrentArea() || job_.PlanBacks() || job_.OpenPieces() >= kLeftOutMax) return false;
  const std::vector<JobPose>& poses = path->poses;
  const size_t first = static_cast<size_t>(job_.progress().index);
  if (first + 1 >= poses.size()) return false;
  size_t last = first + 1;
  while (last + 1 < poses.size() && std::hypot(poses[last].x - here.x, poses[last].y - here.y) <= kLeftOutReach) {
    ++last;
  }
  LeaveOutTo(core, static_cast<int>(last), here,
             Reason("POSITION_UNSTABLE", "The position was lost again here: the piece is mowed at the end of the area"));
  return true;
}

void MowingPart::LeaveOutTo(CoreAccess core, int last, const JobPose& here, const Reason& why) {
  // NOLINTBEGIN(bugprone-unchecked-optional-access): called with a path of the plan of an area
  const std::vector<JobPose>& poses = job_.CurrentPath()->poses;
  const JobArea& area = *job_.CurrentArea();
  // NOLINTEND(bugprone-unchecked-optional-access)
  LeftOutPiece piece;
  piece.path = job_.progress().path;
  piece.first = job_.progress().index;
  piece.last = last;
  piece.x = here.x;
  piece.y = here.y;
  for (size_t i = static_cast<size_t>(piece.first) + 1; i <= static_cast<size_t>(last); ++i) {
    piece.m += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  json details = {{"area_id", area.id}, {"area_name", area.name}, {"x", piece.x},     {"y", piece.y},
                  {"left_out", piece.m}, {"path", piece.path},     {"first", piece.first}, {"last", piece.last},
                  {"retry", true}};
  job_.LeaveOut(piece);
  // The pose the follower got to lies before it now: never on from there.
  follow_of_.reset();
  // From its end on, or the next piece of a cut, the blade off on the way there (Hold).
  if (cut_) FollowCut();
  approached_ = detour_ = false;
  PutReason(&details, "PIECE_LEFT_OUT", why);
  core.AddEvent("PIECE_LEFT_OUT", std::move(details));
  char text[64];
  std::snprintf(text, sizeof(text), "Mowing: %.1f m left out until the end of the area (", piece.m);
  core.Notify(text + why.message + ")");
}

void MowingPart::Retried(CoreAccess core, bool mowed, const Reason& why) {
  const LeftOutPiece* retried = job_.Retry();
  const JobArea* area = job_.CurrentArea();
  if (!retried || !area) return;
  const LeftOutPiece piece = *retried;
  json details = {{"area_id", area->id}, {"area_name", area->name}, {"path", piece.path},
                  {"first", piece.first}, {"last", piece.last}};
  job_.Retried(mowed);
  approached_ = false;
  blade_carry_ = false;
  if (mowed) {
    core.AddEvent("PIECE_MOWED", std::move(details));
  } else {
    details["x"] = piece.x;
    details["y"] = piece.y;
    details["left_out"] = piece.m;
    details["retry"] = false;
    PutReason(&details, "PIECE_LEFT_OUT", why);
    core.AddEvent("PIECE_LEFT_OUT", std::move(details));
    core.Notify("Mowing: the piece left out stays unmowed (" + why.message + ")");
  }
  core.CheckpointNow();
}

void MowingPart::Hold(CoreAccess core, int why, const Reason& reason) {
  const bool was_paused = pause_ != 0;
  for (size_t bit = 0; bit < pause_reasons_.size(); ++bit) {
    // The emergency that follows a lift told by the driver first says more.
    const bool newer = !(pause_ & (1 << bit)) || pause_reasons_[bit].code == "LIFTED_BRIEFLY";
    if ((why & (1 << bit)) && newer) pause_reasons_[bit] = reason;
  }
  // Along a piece retried objects hold the mower (the cut is one of the plan), and on a strip (no room to drive
  // around) until they are gone.
  if ((why & kPauseObstacle) && !(pause_ & kPauseObstacle)) {
    hold_on_lane_ = (leg_ == Leg::kFollow || leg_ == Leg::kDetour) && !job_.Retry() && !job_.PlanBacks();
  }
  pause_ |= why;
  blade_carry_ = false;
  plan_back_blade_.reset();
  plan_back_seen_.reset();
  plan_back_announced_ = false;
  if (why == kPauseGps) gps_good_since_.reset();
  // An obstacle behind holds the leg backwards until it is seen free; any other pause ends backing out.
  if (why & ~kPauseObstacle) {
    back_.reset();
    way_out_.reset();
  }
  resume_.reset();
  if (LegDrives()) {
    stopping_ = true;
    core.CancelDrive(reason);
    core.effects().SetDue<StopRequest>(true);
  }
  spinup_since_.reset();
  drive_on_told_.reset();
  // Also with another reason than before: whether continue is offered goes by them.
  core.effects().SetDue<ActionsChanged>(true);
  if (was_paused) return;
  core.Notify("Mowing paused: " + reason.message);
  json details = {{"state", "PAUSED"}};
  PutReason(&details, "STATE", reason);
  core.AddEvent("STATE", std::move(details));
  core.CheckpointNow();
}

const Reason& MowingPart::PauseReason() const {
  static const Reason kNone;
  // Bits of kPauseEmergency, kPauseFault, kPauseManual, kPauseObstacle, kPauseGps.
  for (const size_t bit : {1u, 3u, 0u, 4u, 2u}) {
    if (pause_ & (1 << bit)) return pause_reasons_[bit];
  }
  return kNone;
}

const Reason& MowingPart::FaultReason() const {
  static const Reason kNone;
  return pause_ & kPauseFault ? pause_reasons_[3] : kNone;
}

void MowingPart::FillState(RobotStateData* s) const {
  const JobProgress& progress = job_.progress();
  s->current_area = progress.area;
  s->current_path = progress.path;
  s->current_path_index = progress.index;
  s->left_out = progress.left_out;
  s->retry_index = job_.Retry() ? progress.retry_index : -1;
  s->task_index = job_.TaskIndex();
  s->task_count = job_.TaskCount();
  // Shown only, never for a preview of mowing.plan. Also before the plan is asked for: after a skip or a change of the
  // map the node first waits out the plan on its way.
  const bool waits = leg_ == Leg::kPlanning || (leg_ == Leg::kNone && !job_.HasPlan() && job_.AreaLeft());
  if (pause_ == 0 && waits) s->sub_state = "PLANNING";
  const Reason& paused = PauseReason();
  s->pause_reason = paused.code;
  if (paused.fields.contains("kind")) s->pause_kind = paused.fields["kind"].get<std::string>();
}

void MowingPart::Unpause(CoreAccess core, int why) {
  if (pause_ == 0) return;
  if (why & pause_ & kPauseObstacle) avoid_failed_ = false;
  // The user went on after a fault: a place stuck before has all its tries again.
  if (why & pause_ & kPauseFault) {
    stuck_at_.reset();
    escape_tries_.reset();
    way_on_.reset();
    lost_at_.reset();
    lost_times_ = 0;
  }
  pause_ &= ~why;
  core.effects().SetDue<ActionsChanged>(true);
  if (pause_ != 0) return;
  // From where it stopped: the start of the path may be behind it now.
  approached_ = false;
  core.AddEvent("STATE", {{"state", "MOWING"}});
}

bool MowingPart::DropPlanOnItsWay() {
  if (leg_ != Leg::kPlanning) return false;
  leg_ = Leg::kNone;
  return true;
}

JobStep MowingPart::NextJobStep(CoreAccess core, double now_s) {
  const auto& pose_now = core.pose();
  JobStep step;
  if (core.state() != State::kMowing || core.emergency() || leg_ != Leg::kNone) return step;
  if (core.obstacle_part().TakeCirclesChanged()) recut_ = true;
  // Objects alone that stood avoid_wait s in a hold: the mower drives around them where the planner cuts the plan.
  if (pause_ == kPauseObstacle && hold_on_lane_ && !avoid_failed_ && pose_now && job_.CurrentPath()) {
    std::vector<AvoidCircle> due = core.obstacle_part().AvoidDue(now_s);
    if (!due.empty()) return CutStep(core, std::move(due));
  }
  if (pause_ != 0) return step;
  if (!job_.HasPlan()) {
    std::string notice;
    std::vector<JobArea> passed;
    const bool found = job_.SeekArea(&notice, &passed);
    core.AreasPassedOver(passed);
    if (!found) {
      if (!notice.empty()) core.Notify(notice);
      core.EndJob(true, true);
      return step;
    }
    if (!notice.empty()) core.Notify(notice);
    const JobArea* area = job_.CurrentArea();
    if (area->id != announced_area_) {
      announced_area_ = area->id;
      core.AddEvent("AREA", {{"area_id", area->id}, {"area_name", area->name}});
    }
    spinup_since_.reset();
    drive_on_told_.reset();
    blade_carry_ = false;
    leg_ = Leg::kPlanning;
    step.kind = JobStep::Kind::kPlan;
    step.area_id = area->id;
    return step;
  }
  if (!job_.CurrentPose()) return step;
  if (!pose_now) {
    Pause(core, kPauseGps, Reason("NO_POSITION", "No position from the localization"));
    return step;
  }
  if (!DriveOnTold(core, now_s)) return step;
  if (back_) {
    step = BackStep(core, now_s);
    if (back_) return step;
  }
  if (way_out_) {
    step = WayOutStep(core, now_s);
    if (way_out_ || pause_ != 0) return step;
  }
  if (job_.Retry()) {
    // The cut is one of the plan, which is done: circles kept stay out of the pieces (RetryStep).
    recut_ = detour_ = drive_on_ = false;
    cut_.reset();
    return RetryStep(core, now_s);
  }
  if (recut_) {
    recut_ = false;
    if (!job_.PlanBacks() && !core.obstacle_part().circles().empty()) return CutStep(core, {});
    // No circle left: the plan as it is from where the job stands.
    if (cut_) {
      cut_.reset();
      detour_ = false;
      approached_ = false;
    }
  }
  if (cut_) {
    FollowCut();
    // The rest of the area was left out: on with the pieces to retry or the next area.
    if (!job_.HasPlan() || job_.Retry()) return NextJobStep(core, now_s);
  }
  const JobPose* goal = job_.CurrentPose();
  if (drive_on_) {
    drive_on_ = false;
    // Moved meanwhile: the way is asked for again from where the mower stands now.
    if (const JobPath* path = SkippedPathHere(core)) return SkippedPiece(core, *path);
  }
  // Back onto the path after getting free ahead always by an approach, the blade off, never around circles with it.
  // Off an inactive area the blade stays off, however near the next pose is.
  const bool off_inactive = !approached_ && core.OnInactive();
  if (detour_ && !rejoin_) {
    if (off_inactive) detour_blade_off_ = true;
    if (detour_blade_off_) {
      spinup_since_.reset();
    } else if (!BladeReady(core, now_s)) {
      return step;
    }
    way_on_.reset();
    leg_ = Leg::kDetour;
    step.kind = JobStep::Kind::kDetour;
    step.goal = *goal;
    way_in_area_ = !detour_blade_off_;
    if (way_in_area_) step.area_id = job_.CurrentArea()->id;
    return step;
  }
  // Backed out of where the path got stuck: on along it from beside the mower, never back to the pose it got to.
  const JobProgress& at = job_.progress();
  const bool resume = resume_ && resume_->at.area == at.area && resume_->at.path == at.path &&
                      resume_->at.index == at.index;
  if (WayOnFor(core, at.path, at.index)) return WayOnStep();
  if (rejoin_ || off_inactive || (!approached_ && !resume &&
                  std::hypot(goal->x - pose_now->x, goal->y - pose_now->y) > core.config().approach_distance)) {
    // The blade running on from the path before: the way within the area. Else no blade on the way to the start of
    // the path, and a spin up begun before counts no more.
    way_in_area_ = blade_carry_ && !carry_refused_ && !rejoin_ && !off_inactive;
    if (way_in_area_) {
      step.area_id = job_.CurrentArea()->id;
    } else {
      blade_carry_ = false;
      spinup_since_.reset();
    }
    carry_refused_ = false;
    leg_ = Leg::kApproach;
    step.kind = JobStep::Kind::kApproach;
    step.goal = *goal;
    return step;
  }
  // Paused on its way along the path to that pose: on from where it got to, so the blade goes by the poses between.
  const JobPose* got = follow_of_ == JobStandsOn() && static_cast<int>(followed_) < at.index ? FollowedPose() : nullptr;
  const bool before = !resume && !approached_ && got &&
                      std::hypot(got->x - pose_now->x, got->y - pose_now->y) <= core.config().approach_distance;
  const size_t from = static_cast<size_t>(resume ? resume_->from : before ? static_cast<int>(followed_) : at.index);
  const bool backwards = job_.CurrentPath()->reverse;
  if (backwards) {
    spinup_since_.reset();
    if (!BackwardsBladeStands(core, now_s) || !BackwardsReady(core, now_s)) return step;
  } else if (IsMowKind(job_.CurrentPath()->poses[from].kind) && !BladeReady(core, now_s)) {
    // The blade gets up to speed before a path that starts mowing, like in OpenMower.
    return step;
  }
  BeginFollow(from);
  step.kind = JobStep::Kind::kFollow;
  step.path = *job_.CurrentPath();
  // A piece of a cut ends where it does.
  const JobPiece* piece = PieceOfCut();
  if (piece && piece->last + 1 < step.path.poses.size()) step.path.poses.resize(piece->last + 1);
  follow_to_ = step.path.poses.size() - 1;
  step.start_index = from;
  if (resume || before) StartAtFoot(&step, pose_now->x, pose_now->y);
  follow_start_ = step.start_index;
  resume_.reset();
  return step;
}

void MowingPart::TickStand(CoreFacts core, double now_s) {
  if (!stands_since_) stands_since_ = now_s;
  const auto& mower = core.pose();
  if (!mower) return;
  const bool drove = LegDrives() && stands_at_ &&
                     (std::hypot(mower->x - stands_at_->x, mower->y - stands_at_->y) > kStandMoved ||
                      std::abs(std::remainder(mower->heading - stands_at_->heading, 2 * M_PI)) > kStandTurned);
  if (drove) {
    stands_since_ = now_s;
    drive_on_told_.reset();
  }
  // Without a leg a position that wanders is no drive.
  if (drove || !LegDrives() || !stands_at_) stands_at_ = JobPose{mower->x, mower->y, mower->heading};
}

bool MowingPart::DriveOnTold(CoreAccess core, double now_s) {
  if (!drive_on_told_) {
    if (!stands_since_ || now_s - *stands_since_ < kLongStand) return true;
    drive_on_told_ = now_s;
    core.AddEvent("DRIVE_ON_START",
                  {{"seconds", static_cast<int>(kDriveOnNotice)}, {"severity", "info"}, {"resume", "auto"}});
  }
  return now_s - *drive_on_told_ >= kDriveOnNotice;
}

bool MowingPart::BackwardsWatched(CoreFacts core) const {
  return core.obstacle_part().Watches();
}

bool MowingPart::BackwardsBladeStands(CoreAccess core, double now_s) {
  if (core.hw().telemetry_ok && !core.hw().blade_may_turn) {
    plan_back_blade_.reset();
    return true;
  }
  if (!plan_back_blade_) plan_back_blade_ = now_s;
  if (now_s - *plan_back_blade_ > kTurnBackWait) {
    Pause(core, kPauseFault, Reason("BLADE_SPINUP_FAILED", "The blade did not stop for the way backwards"));
  }
  return false;
}

bool MowingPart::BackwardsReady(CoreAccess core, double now_s) {
  const ObstaclePart& obstacles = core.obstacle_part();
  if (!BackwardsWatched(core)) return true;
  if (obstacles.WatchSees()) {
    if (!plan_back_seen_) {
      plan_back_seen_ = now_s;
      if (!std::exchange(plan_back_announced_, true)) {
        core.AddEvent("BACKWARDS_START",
                      {{"seconds", static_cast<int>(kBackLook)}, {"severity", "info"}, {"resume", "auto"}});
      }
    }
    if (now_s - *plan_back_seen_ < kBackLook) return false;
    plan_back_seen_.reset();
    plan_back_wait_.reset();
    plan_back_told_ = false;
    plan_back_announced_ = false;
    return true;
  }
  plan_back_seen_.reset();
  if (!plan_back_wait_) plan_back_wait_ = now_s;
  if (now_s - *plan_back_wait_ >= core.config().obstacle.watch_wait && !std::exchange(plan_back_told_, true)) {
    core.AddEvent("WAITING_FOR_SIGHT", {{"reason", obstacles.WatchReason()},
                                        {"source", obstacles.WatchSource()},
                                        {"severity", "warning"},
                                        {"resume", "auto"}});
    core.Notify("Mowing: waiting for sight behind the mower before the path backwards (" + obstacles.WatchSource() +
                ": " + obstacles.WatchReason() + ")");
    // After a wait this long the start is announced again.
    plan_back_announced_ = false;
  }
  return false;
}

void MowingPart::TickBackwards(CoreAccess core) {
  if (core.state() != State::kMowing || leg_ != Leg::kFollow || stopping_ || !BacksAlongPlan()) return;
  if (!BackwardsWatched(core) || core.obstacle_part().WatchSees()) return;
  // The leg ends here and begins again from this pose once the sensors see (BackwardsReady).
  stopping_ = true;
  core.CancelDrive(Reason("STOPPED", "Sensors behind the mower see no more: " + core.obstacle_part().WatchReason()));
  core.effects().SetDue<StopRequest>(true);
}

bool MowingPart::BladeReady(CoreAccess core, double now_s) {
  // Outside it drives without the blade; back inside it waits for the blade to stop first.
  if (outside_) {
    spinup_since_.reset();
    return !back_inside_;
  }
  if (!core.config().mow_with_blade || core.config().mower_spinup_rpm <= 0 ||
      std::abs(core.hw().blade.rpm) >= core.config().mower_spinup_rpm) {
    spinup_since_.reset();
    return true;
  }
  if (!spinup_since_) spinup_since_ = now_s;
  if (now_s - *spinup_since_ > core.config().mower_spinup_timeout) {
    core.AddEvent("MOW_MOTOR_SPINUP_FAILED", json::object());
    Pause(core, kPauseFault, Reason("BLADE_SPINUP_FAILED", "The blade did not reach its speed"));
  }
  return false;
}

JobStep MowingPart::CutStep(CoreAccess core, std::vector<AvoidCircle> added) {
  spinup_since_.reset();
  way_on_.reset();
  // From before the pose of the job only at once: after the cut the mower may stand elsewhere.
  if (resume_ && resume_->from < job_.progress().index) resume_.reset();
  leg_ = Leg::kCutting;
  cutting_ahead_ = cut_open_ = false;
  return AskCut(core, std::move(added), static_cast<size_t>(job_.progress().index));
}

JobStep MowingPart::AskCut(CoreFacts core, std::vector<AvoidCircle> added, size_t from) {
  JobStep step;
  step.kind = JobStep::Kind::kCut;
  step.area_id = job_.CurrentArea()->id;
  for (int p = job_.progress().path; const JobPath* path = job_.Path(p); ++p) step.paths.push_back(*path);
  step.start_index = from;
  step.circles = core.obstacle_part().CirclesWith(added);
  cutting_added_ = std::move(added);
  cutting_at_ = job_.progress();
  cutting_at_.index = static_cast<int>(from);
  return step;
}

void MowingPart::DropCut(CoreAccess core, const std::string& why) {
  cut_.reset();
  way_on_.reset();
  detour_ = false;
  const bool bumped = core.obstacle_part().HasBumped();
  core.obstacle_part().ClearCircles();
  core.obstacle_part().TakeCirclesChanged();
  core.Notify("Mowing: " + why + ", stopping at the obstacles again");
  if (bumped) core.LockDriveOn();
  // No sensor stops for what the bumper hit: the mower drives there again only once the user lets it.
  if (bumped) Pause(core, kPauseFault, Reason("NO_WAY_AROUND", "No way around what the bumper hit"));
}

void MowingPart::OnCutAnswer(CoreAccess core, const CutAnswer& given) {
  if (core.state() != State::kMowing) return;
  if (cutting_ahead_) {
    OnCutAhead(core, given);
    return;
  }
  if (leg_ != Leg::kCutting) return;
  leg_ = Leg::kNone;
  CutAnswer answer = given;
  for (JobPiece& piece : answer.pieces) piece.path += cutting_at_.path;
  if (answer.ok && !PiecesFit(answer.pieces)) {
    answer.ok = false;
    answer.code = "INTERNAL";
  }
  const std::vector<AvoidCircle> added = std::exchange(cutting_added_, {});
  const bool around = !added.empty();
  const JobProgress& at = job_.progress();
  // Another plan, area or pause meanwhile: a cut is asked for again where it is still wanted.
  if (!job_.HasPlan() || at.area != cutting_at_.area || at.fingerprint != cutting_at_.fingerprint) {
    if (!around) recut_ = true;
    return;
  }
  if (around && pause_ != kPauseObstacle) return;
  // What held the mower changed while the planner cut (a person came, the status went stale, the object moved): no way
  // around for it, the hold goes on and asks again once objects alone stand.
  if (around && !core.obstacle_part().StillDue(added)) {
    core.Notify("Mowing: the obstacle changed while the way around was planned, waiting for it");
    return;
  }
  if (!answer.ok && answer.code == "SEARCH_LIMIT" && cut_retries_ < kCutRetries) {
    // The planner kept the room after the first try: the second one gets further.
    ++cut_retries_;
    if (!around) recut_ = true;
    return;
  }
  cut_retries_ = 0;
  if (around && (!answer.ok || answer.pieces.empty())) {
    // No way around them: the mower waits like with obstacle_mode stop.
    core.obstacle_part().AvoidRefused();
    core.Notify("Mowing: no way around the obstacle (" + (answer.ok ? std::string("nothing left to mow") : answer.code) +
                "), waiting for it to go");
    return;
  }
  if (!answer.ok) {
    DropCut(core, "the plan cannot be cut by the obstacles any more (" + answer.code + ")");
    return;
  }
  if (!around && answer.pieces.empty()) {
    // The circles kept cover the rest of the area: it is left out with a reason, the job never ends silently.
    if (const JobArea* area = job_.CurrentArea()) {
      core.AreaSkipped(*area, Reason("OBSTACLES_COVER_REST", "The obstacles kept in mind cover the rest of the area")
                                  .With("left_out", LeftOut({})));
    }
    job_.SkipArea();
    cut_.reset();
    detour_ = false;
    approached_ = false;
    core.CheckpointNow();
    return;
  }
  cut_ = answer.pieces;
  detour_ = true;
  detour_blade_off_ = false;
  approached_ = false;
  if (!around) return;
  GoAround(core, added, LeftOut(*cut_));
}

void MowingPart::GoAround(CoreAccess core, const std::vector<AvoidCircle>& added, double left_out) {
  const JobArea* area = job_.CurrentArea();
  core.obstacle_part().Avoid(added);
  for (size_t i = 0; i < added.size(); ++i) {
    // The m left out go with the first circle of them.
    core.effects().push_back(ObstacleNote{added[i].track_id, "avoided", added[i].r, i == 0 ? left_out : 0.0,
                                          area ? area->id : "", area ? area->name : ""});
  }
  char text[96];
  std::snprintf(text, sizeof(text), "Mowing: driving around the obstacle, %.1f m of the area left out", left_out);
  core.Notify(text);
}

bool MowingPart::PiecesFit(const std::vector<JobPiece>& pieces) const {
  const JobProgress& at = cutting_at_;
  for (size_t i = 0; i < pieces.size(); ++i) {
    const JobPiece& piece = pieces[i];
    const JobPath* path = job_.Path(piece.path);
    // At least 3 poses within a path of the plan, none before where the cut began, in order without overlap.
    if (!path || piece.first + 2 > piece.last || piece.last >= path->poses.size()) return false;
    if (piece.path < at.path || (piece.path == at.path && static_cast<int>(piece.first) < at.index)) return false;
    if (i > 0 && (piece.path < pieces[i - 1].path ||
                  (piece.path == pieces[i - 1].path && piece.first <= pieces[i - 1].last))) {
      return false;
    }
  }
  return true;
}

void MowingPart::FollowCut() {
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): called with a cut
  std::vector<JobPiece>& pieces = *cut_;
  while (!pieces.empty() && PieceBehind(pieces.front())) pieces.erase(pieces.begin());
  if (pieces.empty()) {
    while (job_.HasPlan() && !job_.Retry()) job_.PathDone();
    cut_.reset();
    detour_ = false;
    return;
  }
  const JobPiece& next = pieces.front();
  const JobProgress& at = job_.progress();
  if (next.path == at.path && static_cast<int>(next.first) <= at.index) return;
  while (job_.HasPlan() && job_.progress().path < next.path) job_.PathDone();
  job_.OnIndex(next.first);
  // The pose the follower got to lies before what is left out: never on from there with the blade.
  follow_of_.reset();
  detour_ = true;
  detour_blade_off_ = false;
  approached_ = false;
}

bool MowingPart::PieceBehind(const JobPiece& piece) const {
  const JobProgress& at = job_.progress();
  return piece.path < at.path || (piece.path == at.path && static_cast<int>(piece.last) <= at.index);
}

const JobPiece* MowingPart::PieceOfCut() const {
  return cut_ && !cut_->empty() && cut_->front().path == job_.progress().path ? &cut_->front() : nullptr;
}

double MowingPart::LeftOut(const std::vector<JobPiece>& pieces) const {
  const auto length = [this](int path, size_t first, size_t last) {
    double m = 0.0;
    const JobPath* p = job_.Path(path);
    for (size_t i = first + 1; p && i <= last && i < p->poses.size(); ++i) {
      m += std::hypot(p->poses[i].x - p->poses[i - 1].x, p->poses[i].y - p->poses[i - 1].y);
    }
    return m;
  };
  const JobProgress& at = job_.progress();
  double rest = 0.0;
  for (int p = at.path; const JobPath* path = job_.Path(p); ++p) {
    rest += length(p, p == at.path ? static_cast<size_t>(at.index) : 0, path->poses.size() - 1);
  }
  for (const JobPiece& piece : pieces) {
    const size_t from = piece.path == at.path ? std::max(piece.first, static_cast<size_t>(at.index)) : piece.first;
    rest -= length(piece.path, from, piece.last);
  }
  return std::max(0.0, rest);
}

void MowingPart::OnJobPlanned(CoreAccess core, std::vector<JobPath> paths, const std::string& fingerprint) {
  if (core.state() != State::kMowing || leg_ != Leg::kPlanning) return;
  leg_ = Leg::kNone;
  planner_silent_ = 0;
  job_.SetPlan(std::move(paths), fingerprint);
  plan_outdated_ = false;
  approached_ = false;
  no_start_.reset();
  follow_of_.reset();
  DropAhead();
  // A new plan is cut by the circles kept before the first leg.
  cut_.reset();
  detour_ = false;
  recut_ = !core.obstacle_part().circles().empty();
  core.CheckpointNow();
}

void MowingPart::OnJobPlanFailed(CoreAccess core, const Reason& why) {
  if (core.state() != State::kMowing || leg_ != Leg::kPlanning) return;
  leg_ = Leg::kNone;
  if (PlannerSkipsArea(why.code)) {
    // Masterplan 3.4: an area the planner cannot plan as it is does not hold up the others.
    planner_silent_ = 0;
    if (const JobArea* area = job_.CurrentArea()) core.AreaSkipped(*area, why);
    job_.SkipArea();
    approached_ = false;
    core.CheckpointNow();
    return;
  }
  const Reason pause("PLANNING_FAILED", "Planning failed: " + why.message);
  if (PlannerSilent(why)) {
    // A plan that timed out is not asked for again: the planner may still be at it.
    JobWithoutPlanner(core, why, pause, why.code != "PLANNER_TIMEOUT");
    return;
  }
  planner_silent_ = 0;
  Pause(core, kPauseFault, pause);
}

void MowingPart::BeginFollow(size_t from) {
  leg_ = Leg::kFollow;
  follow_from_ = followed_ = follow_start_ = from;
  follow_of_ = JobStandsOn();
}

MowingPart::FollowOf MowingPart::JobStandsOn() const {
  const JobProgress& at = job_.progress();
  const LeftOutPiece* retried = job_.Retry();
  return retried ? FollowOf{at.area, static_cast<int>(retried->path), static_cast<int>(retried->first)}
                 : FollowOf{at.area, at.path, -1};
}

const JobPose* MowingPart::FollowedPose() const {
  const LeftOutPiece* retried = job_.Retry();
  const JobPath* path = retried ? job_.Path(retried->path) : job_.CurrentPath();
  return path && followed_ < path->poses.size() ? &path->poses[followed_] : nullptr;
}

void MowingPart::ResumeWhereStuck() {
  resume_ = Resume{job_.progress(), std::min(static_cast<int>(followed_), job_.progress().index)};
}

bool MowingPart::LegMows() const {
  // From a mow segment on to the next leg in the same area: between the legs and on an approach within the area (the
  // board faults on an on while the blade still runs down). A transit of the plan keeps it off, as the planner made it.
  if (blade_carry_ && (leg_ == Leg::kNone || leg_ == Leg::kApproach)) return true;
  // Around an object the blade runs (G46).
  if (DetourMows()) return true;
  const JobPose* pose = leg_ == Leg::kFollow ? FollowedPose() : nullptr;
  return pose && IsMowKind(pose->kind);
}

void MowingPart::OnTurnBack(CoreFacts core, bool back) {
  if (core.state() != State::kMowing || !LegDrives() || back == turn_back_.has_value()) return;
  spinup_since_.reset();
  turn_respin_ = !back;
  // The way back is with the blade off: getting it up to speed is for after it, by turn_respin_.
  edge_respin_ = false;
  if (back) turn_back_ = TurnBack();
  else turn_back_.reset();
}

bool MowingPart::TurnBackGo(CoreFacts core) const {
  return turn_back_ && turn_back_->watched && !stopping_ && core.hw().telemetry_ok && !core.hw().blade_may_turn;
}

void MowingPart::OnMowingPose(CoreAccess core) {
  const auto& pose = core.pose();
  if (!pose) return;
  const std::optional<double> by = OutsideBy(core.drivable(), pose->x, pose->y);
  if (!by) return;
  // Off the lawn on the way the blade is off anyway.
  const double unmowed = LegMows() ? core.BladeDepthOff() : 0.0;
  if (!outside_) {
    if (*by <= kBladeOffOutside && unmowed <= kBladeOffUnmowed && !turn_waits_) return;
    outside_ = true;
    edge_respin_ = false;
    if (LegMows() && turn_waits_) {
      core.Notify("Mowing: a turn on the spot waits for a fresh fix, the blade off until it goes on");
    } else if (unmowed > kBladeOffUnmowed) {
      core.Notify("Mowing: the blade is over what is not mowed, off until it is back");
    } else if (LegMows()) {
      char text[96];
      std::snprintf(text, sizeof(text), "Mowing: %.2f m outside of the areas, the blade off until it is back", *by);
      core.Notify(text);
    }
  }
  back_inside_ = *by <= kBladeOnOutside && unmowed <= 0.0 && !turn_waits_;
  // The board faults on an on while the blade still runs down.
  if (!back_inside_ || core.hw().blade_may_turn) return;
  outside_ = back_inside_ = false;
  spinup_since_.reset();
  edge_respin_ = LegDrives() && LegMows() && !turn_back_;
}

void MowingPart::OnTurnWaits(CoreAccess core, bool waits) {
  if (core.state() != State::kMowing || !LegDrives()) return;
  turn_waits_ = waits;
  OnMowingPose(core);
}

void MowingPart::TickTurnBack(CoreAccess core, double now_s) {
  if (!outside_ || !back_inside_ || turn_back_ || pause_ != 0) {
    edge_since_.reset();
  } else if (!edge_since_) {
    edge_since_ = now_s;
  } else if (now_s - *edge_since_ > kTurnBackWait) {
    Pause(core, kPauseFault, Reason("BLADE_SPINUP_FAILED", "The blade did not stop at the edge to start anew"));
  }
  if (edge_respin_ && pause_ == 0 && !stopping_ && (!LegMows() || BladeReady(core, now_s))) edge_respin_ = false;
  if (turn_respin_ && pause_ == 0 && !stopping_ && (!LegMows() || BladeReady(core, now_s))) turn_respin_ = false;
  if (!turn_back_ || stopping_) return;
  TurnBack& back = *turn_back_;
  if (!back.since) {
    back.since = now_s;
    core.Notify("Mowing: a turn on the spot slid, the blade off and back to its place");
  }
  const double waited = now_s - *back.since;
  // As on backing out: the watch sensors first, up to obstacle_watch_wait.
  if (waited >= kBackSettle && (!BackwardsWatched(core) || core.obstacle_part().WatchSees() ||
                                waited >= core.config().obstacle.watch_wait)) {
    back.watched = true;
  }
  if (waited > kTurnBackWait && core.hw().blade_may_turn) {
    Pause(core, kPauseFault, Reason("TURN_SLIDE", "The blade did not stop for the way back to the place of a turn"));
  }
}

void MowingPart::OnWayLate(CoreAccess core) {
  if (core.state() != State::kMowing || (leg_ != Leg::kApproach && leg_ != Leg::kDetour)) return;
  if (leg_ == Leg::kApproach ? !blade_carry_ : detour_blade_off_) return;
  // The way asked for stays the one within the area; at its end the blade gets up to speed again.
  blade_carry_ = false;
  if (leg_ == Leg::kDetour) detour_blade_off_ = true;
  core.Notify("Mowing: the way takes long to plan, the blade off meanwhile");
}

void MowingPart::JobWithoutPlanner(CoreAccess core, const Reason& silent, const Reason& pause, bool retry) {
  planner_silent_++;
  if (retry && planner_silent_ <= kPlannerRetries) {
    core.Notify("Mowing: no answer from the planner (" + silent.message + "), asking again: " +
           std::to_string(planner_silent_) + " of " + std::to_string(kPlannerRetries));
    return;
  }
  // Like a reason of HomeWatch: never from a pause that keeps its place (G11, G45).
  const bool keeps_place = (pause_ & kPauseKeepsPlace) != 0;
  if (!keeps_place && core.HomeReachable()) {
    core.EndJob(false, true, Reason(silent.code, "Going home: the planner does not answer"));
    return;
  }
  Pause(core, kPauseFault, pause);
}

void MowingPart::OnJobProgress(CoreFacts core, size_t index) {
  if (core.state() != State::kMowing || leg_ != Leg::kFollow || !(follow_of_ == JobStandsOn())) return;
  followed_ = std::max(followed_, index);
  if (job_.Retry()) {
    job_.OnRetryIndex(index);
    return;
  }
  job_.OnIndex(index);
  const JobPose* pose = FollowedPose();
  const bool mows = pose && IsMowKind(pose->kind) && !job_.CurrentPath()->reverse;
  // Once a pause stops the leg, what still comes of it lets no blade on for the time after the pause.
  blade_carry_ = mows && (blade_carry_ || !stopping_);
}

void MowingPart::OnLegEnded(CoreAccess core, LegEnd end, size_t index, const Reason& reason) {
  const auto& mower = core.pose();
  stopping_ = false;
  turn_back_.reset();
  if (turn_respin_ || edge_respin_) spinup_since_.reset();
  turn_respin_ = edge_respin_ = turn_waits_ = false;
  if (core.state() != State::kMowing || !LegDrives()) return;
  if (end == LegEnd::kDone) stands_since_.reset();
  drive_on_told_.reset();
  const bool follow = leg_ == Leg::kFollow;
  const bool detour = leg_ == Leg::kDetour;
  const bool back = leg_ == Leg::kBack;
  const bool way_out = leg_ == Leg::kEscape;
  const bool along = leg_ == Leg::kSkippedPath && way_on_ && way_on_->along;
  // A detour is an approach within the area with the blade on.
  const bool approach = leg_ == Leg::kApproach || detour;
  const bool in_area = std::exchange(way_in_area_, false);
  leg_ = Leg::kNone;
  // What the follower did not take is not tried again on this path.
  const bool not_taken = end == LegEnd::kCanceled && reason.code == "FOLLOWER_REFUSED";
  if (std::exchange(around_, std::nullopt) && not_taken) ahead_off_ = job_.progress().path;
  ahead_.reset();
  if (back) {
    if (skip_area_ || skip_path_) {
      ApplySkips(core);
      return;
    }
    OnBackEnded(core, end, reason);
    return;
  }
  if (way_out) {
    if (skip_area_ || skip_path_) {
      ApplySkips(core);
      return;
    }
    OnWayOutEnded(core, end, reason);
    return;
  }
  const bool of_job = follow && follow_of_ == JobStandsOn();
  if (follow && !of_job && end != LegEnd::kEmergency && end != LegEnd::kGps) {
    // The job moved on while the leg was stopped: how it ended says nothing about the place it stands at now.
    approached_ = false;
    if (skip_area_ || skip_path_) ApplySkips(core);
    core.CheckpointNow();
    return;
  }
  const bool retrying = job_.Retry() != nullptr;
  if (of_job) followed_ = std::max(followed_, index);
  if (of_job && retrying) {
    job_.OnRetryIndex(end == LegEnd::kDone ? retry_to_ : index);
  } else if (of_job) {
    job_.OnIndex(index);
  }
  if (along) {
    way_on_->along = std::max(*way_on_->along, static_cast<int>(index));
  } else if (!follow && !approach && skipped_) {
    // A piece of the path a skip left: the job stays at the start of the next path.
    skipped_->index = static_cast<int>(index);
  }
  if (skip_area_ || skip_path_) {
    ApplySkips(core);
    return;
  }
  if (approach && PlannerSilent(reason)) {
    approached_ = false;
    JobWithoutPlanner(core, reason, Reason("APPROACH_FAILED", reason.message), true);
    return;
  }
  // An approach the logic stopped itself tells nothing about the planner.
  if (approach && end != LegEnd::kCanceled) planner_silent_ = 0;
  // No way within the area with the blade on: the next one goes over the drivable areas, the blade off.
  if (end == LegEnd::kNoWay && approach && in_area) {
    approached_ = false;
    if (detour) {
      detour_blade_off_ = true;
    } else {
      blade_carry_ = false;
      carry_refused_ = true;
    }
    return;
  }
  // The circles of the bumper may be what bars the way: they go with the cut.
  if (approach && (end == LegEnd::kNoWay || end == LegEnd::kFailed) && WayBarred(reason) &&
      core.obstacle_part().HasBumped()) {
    approached_ = false;
    DropCut(core, "no way with the obstacles the bumper found");
    return;
  }
  switch (end) {
    case LegEnd::kDone:
      if (follow && retrying) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): retrying
        if (job_.progress().retry_index >= job_.Retry()->last) Retried(core, true);
        approached_ = false;
      } else if (follow) {
        const JobPath* path = job_.CurrentPath();
        const JobPiece* piece = PieceOfCut();
        // A cut made meanwhile may leave more of the path than the follower had: on there, FollowCut finds the way.
        const bool more = piece && follow_to_ < piece->last;
        if (more) {
          job_.OnIndex(follow_to_);
        } else if (piece && path && piece->last + 1 < path->poses.size()) {
          // The piece ends before its path: poses left out come next.
          cut_->erase(cut_->begin());
        } else {
          job_.PathDone();
        }
        approached_ = more;
        // The area done: off while the next one is planned and approached.
        if (!job_.HasPlan()) blade_carry_ = false;
        core.CheckpointNow();
      } else if (approach) {
        if (detour) detour_ = detour_blade_off_ = false;
        approached_ = true;
        rejoin_ = false;
        if (way_on_) OnWayOnReached(core);
      } else if (along) {
        way_on_.reset();
        approached_ = true;
      }
      break;
    case LegEnd::kCanceled: approached_ = false; break;
    case LegEnd::kGps:
      // The follower's text carries no numbers: the event gets the accuracy and the limit like a refused start.
      if (reason.code == "POSITION_ACCURACY" && mower &&
          !(mower->position_accuracy <= core.config().max_position_accuracy)) {
        LosePosition(core, core.AccuracyReason(mower->position_accuracy, core.config().max_position_accuracy), of_job);
      } else {
        LosePosition(core, reason, of_job);
      }
      break;
    case LegEnd::kEmergency: Pause(core, kPauseEmergency, reason); break;
    case LegEnd::kNoWay:
      // The planner refused the start with the body out of its room and the follower found ways back into it:
      // getting free comes first, any way from here would be refused the same.
      if (!reason.ways.empty()) {
        approached_ = false;
        Reason why = StartOutside(reason);
        if (!GetFree(core, &why)) Pause(core, kPauseFault, why);
        break;
      }
      // After a skip the path left is a checked way on: a piece of it, then the approach is asked for again.
      if (!detour && approach && SkippedPathHere(core)) {
        approached_ = false;
        drive_on_ = true;
        break;
      }
      [[fallthrough]];
    case LegEnd::kFailed: {
      approached_ = false;
      // No way to the next piece at all: nothing more is left out, the objects hold the mower like stop.
      if (detour && cut_open_ && (end == LegEnd::kNoWay || GoalBarred(reason))) {
        // Cut without a look at the ways: the planner leaves out what none leads to.
        recut_ = true;
        break;
      }
      if (detour && (end == LegEnd::kNoWay || GoalBarred(reason))) {
        avoid_failed_ = true;
        DropCut(core, "no way around the obstacle to the rest of the area");
        break;
      }
      Reason why = reason;
      if (follow && !retrying && why.code == "OUTSIDE" && followed_ <= follow_start_) {
        no_start_ = std::make_pair(job_.progress().path, static_cast<int>(follow_from_));
      }
      if (approach && !detour && SeekWayOn(core, &why)) break;
      // On a path backwards of the plan the mower gets itself out of nothing: it waits for the user.
      const bool alone = !(follow && BacksAlongPlan());
      if (alone && follow && (why.code == "TIMEOUT" || why.code == "WHEELS_SLIPPING") && BackOut(core, &why)) break;
      if (alone && why.code == "OUTSIDE" && GetFree(core, &why)) break;
      Pause(core, kPauseFault, why);
      break;
    }
  }
  if (follow) core.CheckpointNow();
}

bool MowingPart::BackOut(CoreAccess core, Reason* why) {
  const StuckConfig& config = core.config().stuck;
  const auto& mower = core.pose();
  if (config.tries <= 0 || !mower || !core.PoseGood()) return false;
  const int path = job_.progress().path;
  if (!stuck_at_ || stuck_path_ != path ||
      std::hypot(mower->x - stuck_at_->x, mower->y - stuck_at_->y) > kStuckPlace) {
    stuck_tries_ = 0;
    stuck_path_ = path;
    stuck_at_ = JobPose{mower->x, mower->y, mower->heading};
  }
  if (stuck_tries_ >= config.tries) {
    why->WithMessage(why->message + ", after getting free " + std::to_string(stuck_tries_) + " times here")
        .With("backed_out", stuck_tries_);
    return false;
  }
  ++stuck_tries_;
  back_ = Back{*why, std::nullopt, std::nullopt, std::nullopt, std::nullopt, false};
  core.Notify("Mowing: the path got stuck (" + why->message + "), looking for a way to get free, try " +
              std::to_string(stuck_tries_) + " of " + std::to_string(config.tries));
  return true;
}

void MowingPart::OnStuckWays(CoreAccess core, const StuckWaysAnswer& answer) {
  if (core.state() != State::kMowing || !back_ || !back_->from || back_->to) return;
  Back& back = *back_;
  const JobPose from = *back.from;
  const std::optional<EscapeWay> way =
      answer.ok ? StuckWayFor(answer.ways, stuck_tries_, core.config().stuck.back_distance) : std::nullopt;
  if (!way) {
    Reason why = back.why;
    back_.reset();
    const std::string none = answer.ok ? "no room to get free" : "no ways to get free (" + answer.message + ")";
    why.WithMessage(why.message + "; " + none).With("escape_result", "none");
    Pause(core, kPauseFault, why);
    core.CheckpointNow();
    return;
  }
  back.why.With("escape_way", WayName(*way));
  json details = {{"try", stuck_tries_}, {"tries", core.config().stuck.tries}};
  PutReason(&details, "STUCK", back.why);
  core.AddEvent("STUCK", std::move(details));
  core.Notify("Mowing: getting free " + WayOutText(*way) + ", the blade off");
  if (way->metres < 0) {
    back.to = JobPose{from.x + way->metres * std::cos(from.heading), from.y + way->metres * std::sin(from.heading),
                      from.heading};
    return;
  }
  // Ahead the mower leaves the path: an approach back to it follows, the blade off, also after a pause on the way.
  way_out_ = WayOut{WayOutPoses({from.x, from.y, from.heading}, *way), false, back.why, std::nullopt, true};
  rejoin_ = true;
  back_.reset();
  blade_carry_ = false;
  spinup_since_.reset();
}

JobStep MowingPart::BackStep(CoreAccess core, double now_s) {
  JobStep step;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): NextJobStep calls it with back_ and a pose
  Back& back = *back_;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): as above
  const auto& mower = *core.pose();
  const double h = mower.heading;
  // The pose settles first (kBackSettle), the watch sensors are asked meanwhile; then the follower for the ways from
  // where the mower stands (OnStuckWays).
  if (!back.since) back.since = now_s;
  if (now_s - *back.since >= kBackSettle && !back.from) {
    back.from = JobPose{mower.x, mower.y, h};
    step.kind = JobStep::Kind::kStuckWays;
    step.goal = *back.from;
    return step;
  }
  // Straight back along the heading the mower has now, as far as the end of the leg lies behind it.
  const double left = back.to ? (mower.x - back.to->x) * std::cos(h) + (mower.y - back.to->y) * std::sin(h) : 0.0;
  if (back.to && left < kBackDone) {
    back_.reset();
    ResumeWhereStuck();
    core.Notify("Mowing: backed out, on along the path");
    return step;
  }
  const ObstaclePart& obstacles = core.obstacle_part();
  // As on a leg backwards of docking: the watch sensors first, up to obstacle_watch_wait.
  if (obstacles.WatchAwaited()) {
    if (!back.watch_since) back.watch_since = now_s;
    if (now_s - *back.watch_since < core.config().obstacle.watch_wait || !back.to) return step;
    if (!std::exchange(back.told, true)) core.TellBackwardsBlind("Mowing");
  }
  if (!back.to || !BackwardsBladeStands(core, now_s)) return step;
  const int count = static_cast<int>(std::ceil(left / kBackSpacing));
  for (int i = 0; i <= count; ++i) {
    const double d = left * i / count;
    step.path.poses.push_back(JobPose{mower.x - d * std::cos(h), mower.y - d * std::sin(h), h});
  }
  step.kind = JobStep::Kind::kBack;
  step.start_index = 0;
  leg_ = Leg::kBack;
  return step;
}

void MowingPart::OnBackEnded(CoreAccess core, LegEnd end, const Reason& reason) {
  switch (end) {
    case LegEnd::kDone:
      back_.reset();
      ResumeWhereStuck();
      core.Notify("Mowing: backed out, on along the path");
      break;
    // Stopped by a pause: one for an obstacle keeps the leg due (Pause).
    case LegEnd::kCanceled: break;
    case LegEnd::kGps: Pause(core, kPauseGps, reason); break;
    case LegEnd::kEmergency: Pause(core, kPauseEmergency, reason); break;
    case LegEnd::kNoWay:
    case LegEnd::kFailed: {
      // The pose did not change (stuck again), or the way back was not allowed: the pause of the stuck path.
      Reason why = back_ ? back_->why : reason;
      back_.reset();
      why.WithMessage(why.message + "; backing out did not free it (" + reason.message + ")").With("back", reason.code);
      Pause(core, kPauseFault, why);
      break;
    }
  }
  core.CheckpointNow();
}

bool MowingPart::GetFree(CoreAccess core, Reason* why) {
  const std::optional<EscapeWay> way = FindWayOut(core, why, &escape_tries_, job_.progress().path);
  if (!way) return false;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): FindWayOut found one only with a pose
  const auto& mower = *core.pose();
  way_out_ = WayOut{WayOutPoses({mower.x, mower.y, mower.heading}, *way), way->metres < 0, *why, std::nullopt};
  blade_carry_ = false;
  spinup_since_.reset();
  core.Notify("Mowing: no room here (" + why->message + "), getting free " + WayOutText(*way) + ", the blade off");
  return true;
}

JobStep MowingPart::WayOutStep(CoreAccess core, double now_s) {
  JobStep step;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): NextJobStep calls it with way_out_ and a pose
  WayOut& out = *way_out_;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): as above
  const auto& mower = *core.pose();
  double left = 0;
  const std::vector<DockPose> rest = RestOfWay(out.poses, mower.x, mower.y, &left);
  if (left < kBackDone) {
    Freed(core);
    return step;
  }
  const ObstaclePart& obstacles = core.obstacle_part();
  if (out.back && !obstacles.WatchSees()) {
    if (!out.watch_since) out.watch_since = now_s;
    if (now_s - *out.watch_since < core.config().obstacle.watch_wait) return step;
    Reason why = out.why;
    way_out_.reset();
    why.WithMessage(why.message + "; no sight behind the mower to get free backwards (" + obstacles.WatchSource() +
                    ": " + obstacles.WatchReason() + ")")
        .With("escape_result", "none");
    Pause(core, kPauseFault, why);
    return step;
  }
  if (out.back && !BackwardsBladeStands(core, now_s)) return step;
  for (const DockPose& pose : rest) step.path.poses.push_back(JobPose{pose.x, pose.y, pose.heading});
  step.kind = JobStep::Kind::kEscape;
  leg_ = Leg::kEscape;
  return step;
}

void MowingPart::Freed(CoreAccess core) {
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): called with way_out_
  const WayOut out = *std::exchange(way_out_, std::nullopt);
  // The way again from here: the approach to the pose the job stands at.
  approached_ = false;
  core.Notify("Mowing: got free, on with the way from here");
  // Off a stuck path ahead the approach is due however near (rejoin_); STUCK told the way already.
  if (!out.stuck) TellFreed(core, out.why);
}

void MowingPart::OnWayOutEnded(CoreAccess core, LegEnd end, const Reason& reason) {
  switch (end) {
    case LegEnd::kDone:
      if (way_out_) Freed(core);
      break;
    // Stopped by a pause: one for an obstacle keeps the leg due (Pause).
    case LegEnd::kCanceled: break;
    case LegEnd::kGps: Pause(core, kPauseGps, reason); break;
    case LegEnd::kEmergency: Pause(core, kPauseEmergency, reason); break;
    case LegEnd::kNoWay:
    case LegEnd::kFailed: {
      Reason why = way_out_ ? way_out_->why : reason;
      way_out_.reset();
      why.WithMessage(why.message + "; getting free did not work (" + reason.message + ")")
          .With("escape_result", "failed");
      Pause(core, kPauseFault, why);
      break;
    }
  }
  core.CheckpointNow();
}

bool MowingPart::LegDrives() const {
  return leg_ == Leg::kApproach || leg_ == Leg::kFollow || leg_ == Leg::kSkippedPath || leg_ == Leg::kDetour ||
         leg_ == Leg::kBack || leg_ == Leg::kEscape;
}

const JobPath* MowingPart::SkippedPathHere(CoreFacts core) const {
  const auto& mower = core.pose();
  if (!skipped_ || !mower || !job_.HasPlan()) return nullptr;
  const JobProgress& now = job_.progress();
  if (now.area != skipped_->area || now.fingerprint != skipped_->fingerprint || now.path != skipped_->path + 1 ||
      now.index != 0) {
    return nullptr;
  }
  const JobPath* path = job_.Path(skipped_->path);
  // A path backwards is never driven on forwards.
  if (path && path->reverse) return nullptr;
  if (!path || skipped_->index < 0 || static_cast<size_t>(skipped_->index) + 1 >= path->poses.size()) return nullptr;
  const JobPose& at = path->poses[static_cast<size_t>(skipped_->index)];
  return std::hypot(at.x - mower->x, at.y - mower->y) <= core.config().approach_distance ? path : nullptr;
}

JobStep MowingPart::AlongWithoutBlade(const JobPath& path, size_t start, size_t last) {
  spinup_since_.reset();
  leg_ = Leg::kSkippedPath;
  JobStep step;
  step.kind = JobStep::Kind::kSkippedPath;
  step.path.poses.assign(path.poses.begin(), path.poses.begin() + static_cast<std::ptrdiff_t>(last) + 1);
  for (JobPose& pose : step.path.poses) pose.kind = kSegmentTransit;
  step.start_index = start;
  return step;
}

JobStep MowingPart::SkippedPiece(CoreAccess core, const JobPath& path) {
  const std::vector<JobPose>& poses = path.poses;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): the caller got path from SkippedPathHere, which checks skipped_
  const size_t from = static_cast<size_t>(skipped_->index);
  size_t to = from + 1;
  double length = std::hypot(poses[to].x - poses[from].x, poses[to].y - poses[from].y);
  while (to + 1 < poses.size()) {
    length += std::hypot(poses[to + 1].x - poses[to].x, poses[to + 1].y - poses[to].y);
    if (length > kSkippedPathPiece) break;
    ++to;
  }
  core.Notify(
      "Mowing: no way to the next path from here, driving on along the skipped one with the blade off, to pose " +
         std::to_string(to));
  // Off also where the blade was spinning up for the next path.
  return AlongWithoutBlade(path, from, to);
}

bool MowingPart::KeptOut(CoreFacts core, const JobPose& pose) const {
  const std::vector<AvoidCircle>& circles = core.obstacle_part().circles();
  const double half_width = core.obstacle_part().width() / 2.0;
  return std::any_of(circles.begin(), circles.end(), [&](const AvoidCircle& c) {
    return std::hypot(pose.x - c.x, pose.y - c.y) < c.r + half_width;
  });
}

int MowingPart::AlongFrom(CoreFacts core, int path, int index) const {
  const JobPath* poses = job_.Path(path);
  if (rejoin_ || !poses) return index;
  const JobPiece* piece = PieceOfCut();
  int first = piece ? static_cast<int>(piece->first) : 0;
  // Never over the end of a piece left out.
  for (const LeftOutPiece& left : job_.progress().left_out) {
    if (!job_.Retry() && left.path == path && left.last <= index) first = std::max(first, left.last);
  }
  int from = index;
  while (from > first && !KeptOut(core, poses->poses[static_cast<size_t>(from) - 1])) --from;
  return from;
}

bool MowingPart::WayOnFor(CoreFacts core, int path, int index) {
  if (!way_on_) return false;
  const WayOn& on = *way_on_;
  bool here = on.at.path == path && on.at.index == index && on.fingerprint == job_.progress().fingerprint;
  if (here && on.along) {
    const JobPose& got = job_.Path(path)->poses[static_cast<size_t>(*on.along)];
    const auto& mower = core.pose();
    here = mower && std::hypot(got.x - mower->x, got.y - mower->y) <= core.config().approach_distance;
  }
  if (!here) way_on_.reset();
  return here;
}

bool MowingPart::SeekWayOn(CoreAccess core, Reason* why) {
  const auto& mower = core.pose();
  const JobProgress& at = job_.progress();
  const LeftOutPiece* retried = job_.Retry();
  const int number = retried ? retried->path : at.path;
  const int index = retried ? at.retry_index : at.index;
  const JobPath* path = job_.Path(number);
  // A strip leaves no room to come back for a piece: there the mower waits for the user.
  if (!path || !mower || !job_.CurrentArea() || job_.PlanBacks()) return false;
  if (WayOnFor(core, number, index)) {
    if (!GoalBarred(*why)) return false;
    way_on_->places.erase(way_on_->places.begin());
    ++way_on_->tried;
  } else {
    const bool leaves_out = !retried && job_.OpenPieces() < kLeftOutMax;
    // The poses the job may drive in one go around index: of the piece of a cut, else of the path.
    const JobPiece* piece = PieceOfCut();
    const int from = AlongFrom(core, number, index);
    const int end = static_cast<int>(piece ? piece->last : path->poses.size() - 1);
    const int to = leaves_out ? end : index;
    // The mower stands on the path, the planner only refuses a turn there: on from where it stands. Not from an
    // inactive area, where the blade stays off.
    std::optional<int> on;
    if ((GoalBarred(*why) || WayBarred(*why)) && !retried && !core.OnInactive()) {
      on = StandsOn(*path, index, {mower->x, mower->y, mower->heading});
      // Not where the follower could not begin.
      if (on && no_start_ == std::make_pair(number, *on)) on.reset();
    }
    if (on && *on >= from && *on <= to && *on < end) {
      if (*on > index) {
        LeaveOutTo(core, *on, path->poses[static_cast<size_t>(index)],
                   Reason("NO_WAY", "No way leads back to where the job stood: it goes on along its path"));
        core.CheckpointNow();
      } else {
        core.Notify("Mowing: no way to pose " + std::to_string(index) + " (" + why->message +
                    "), on along the path from pose " + std::to_string(*on));
      }
      rejoin_ = false;
      resume_ = Resume{at, *on};
      return true;
    }
    if (!GoalBarred(*why)) return false;
    way_on_ = WayOn{{number, index, std::nullopt}, at.fingerprint, {}, 0, std::nullopt, *why};
    std::vector<WayOn::Place>& places = way_on_->places;
    for (const int i : WaysOn(*path, index, from, to)) {
      if (KeptOut(core, path->poses[static_cast<size_t>(i)])) continue;
      places.push_back({number, i, i > index ? std::optional<int>(i) : std::nullopt});
    }
    // Then what comes after the path, or after the piece of a cut.
    if (leaves_out && piece && cut_->size() > 1) {
      places.push_back({(*cut_)[1].path, static_cast<int>((*cut_)[1].first), end});
    } else if (leaves_out && !piece && job_.Path(number + 1)) {
      places.push_back({number + 1, 0, end});
    }
  }
  if (!way_on_->places.empty()) {
    const WayOn::Place& next = way_on_->places.front();
    core.Notify("Mowing: no way there (" + why->message + "), trying pose " + std::to_string(next.index) + " of path " +
                std::to_string(next.path));
    return true;
  }
  const WayOn none = *std::exchange(way_on_, std::nullopt);
  *why = none.why;
  if (none.tried > 0) why->WithMessage(why->message + "; nor to " + std::to_string(none.tried) + " places near it");
  if (!retried) return false;
  Retried(core, false, Reason("NO_WAY", "No way leads to the piece: " + why->message));
  return true;
}

JobStep MowingPart::WayOnStep() {
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): the caller asked WayOnFor
  const WayOn& on = *way_on_;
  blade_carry_ = way_in_area_ = false;
  spinup_since_.reset();
  if (on.along) {
    return AlongWithoutBlade(*job_.Path(on.at.path), static_cast<size_t>(*on.along), static_cast<size_t>(on.at.index));
  }
  const WayOn::Place& place = on.places.front();
  leg_ = Leg::kApproach;
  JobStep step;
  step.kind = JobStep::Kind::kApproach;
  step.goal = job_.Path(place.path)->poses[static_cast<size_t>(place.index)];
  return step;
}

void MowingPart::OnWayOnReached(CoreAccess core) {
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): called with way_on_
  WayOn& on = *way_on_;
  const WayOn::Place place = on.places.front();
  if (!place.left_to) {
    on.along = place.index;
    // At a pose before the one of the job, which only the way along the path leads to.
    approached_ = false;
    core.Notify("Mowing: along the path to pose " + std::to_string(on.at.index) + ", the blade off");
    return;
  }
  const JobPose left = job_.Path(on.at.path)->poses[static_cast<size_t>(on.at.index)];
  const Reason why("NO_WAY", "No way leads to the place: " + on.why.message);
  way_on_.reset();
  LeaveOutTo(core, *place.left_to, left, why);
  approached_ = job_.progress().path == place.path && job_.progress().index == place.index;
  core.CheckpointNow();
}

bool MowingPart::BeginsNewJob(const StartRequest& request) const {
  return request.restart || job_.TaskIds(request.tasks) != job_.TaskIds(job_.progress().tasks);
}

void MowingPart::Enter(CoreAccess core) {
  if (job_.progress().job_id.empty()) job_.SetJobId(new_job_id_.empty() ? core.NewId() : new_job_id_);
  new_job_id_.clear();
  trip_job_id_ = job_.progress().job_id;
  session_id_ = core.NewId();
}

void MowingPart::BeginTrip(CoreAccess core) {
  const bool goes_on = !BeginsNewJob(start_request_) && !job_.progress().job_id.empty();
  trip_job_id_ = goes_on ? job_.progress().job_id : core.NewId();
  new_job_id_ = goes_on ? "" : trip_job_id_;
}

void MowingPart::EndTrip() {
  trip_job_id_.clear();
  new_job_id_.clear();
}

void MowingPart::Leave(CoreAccess core) {
  session_id_.clear();
  if (LegDrives()) core.CancelDrive(Reason("STOPPED", "Mowing ended"));
  leg_ = Leg::kNone;
  stopping_ = false;
  pause_ = 0;
  stands_since_.reset();
  drive_on_told_.reset();
  skip_path_ = skip_area_ = drive_on_ = false;
  skipped_.reset();
  // Circles of the sensors count within a session of mowing only: out of it objects hold the mower again.
  cut_.reset();
  cutting_added_.clear();
  recut_ = detour_ = hold_on_lane_ = avoid_failed_ = false;
  cut_retries_ = 0;
  DropAhead();
  back_.reset();
  resume_.reset();
  way_on_.reset();
  no_start_.reset();
  rejoin_ = false;
  stuck_tries_ = 0;
  stuck_path_ = -1;
  stuck_at_.reset();
  way_out_.reset();
  escape_tries_.reset();
  plan_back_blade_.reset();
  plan_back_seen_.reset();
  plan_back_wait_.reset();
  plan_back_told_ = false;
  plan_back_announced_ = false;
  core.obstacle_part().ClearSeen();
  spinup_since_.reset();
  gps_good_since_.reset();
  lost_at_.reset();
  lost_times_ = 0;
}

void MowingPart::TickGpsWait(CoreAccess core, double now_s) {
  if (pause_ & kPauseGps) {
    // RTK float does not start the mower again: near a hard edge the follower would end the path at once.
    if (!core.PoseFixed()) {
      gps_good_since_.reset();
    } else if (!gps_good_since_) {
      gps_good_since_ = now_s;
    } else if (now_s - *gps_good_since_ >= core.config().gps_wait_time) {
      gps_good_since_.reset();
      Unpause(core, kPauseGps);
    }
    return;
  }
  const auto& mower = core.pose();
  // Not on a way round to the same place, which may lead over where it was lost again.
  if (lost_at_ && !way_on_ && mower && core.PoseGood() &&
      std::hypot(mower->x - lost_at_->x, mower->y - lost_at_->y) > kLostPlace) {
    lost_at_.reset();
    lost_times_ = 0;
  }
}

json MowingPart::JobEndDetails() const {
  json details = json::object();
  if (job_.UnmowedPieces() > 0) {
    details["left_out_pieces"] = job_.UnmowedPieces();
    details["left_out"] = job_.UnmowedM();
  }
  return details;
}

JobStep MowingPart::RetryStep(CoreAccess core, double now_s) {
  JobStep step;
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): NextJobStep calls it while a piece is retried
  const LeftOutPiece piece = *job_.Retry();
  const JobPath* path = job_.Path(piece.path);
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access): NextJobStep calls it with a pose
  const auto& mower = *core.pose();
  if (!path || static_cast<size_t>(piece.last) >= path->poses.size()) {
    Retried(core, true);
    return step;
  }
  const std::vector<JobPose>& poses = path->poses;
  const auto kept_out = [&](size_t i) { return KeptOut(core, poses[i]); };
  const size_t last = static_cast<size_t>(piece.last);
  // A stretch is driven with both of its poses outside the circles.
  size_t from = static_cast<size_t>(job_.progress().retry_index);
  while (from < last && (kept_out(from) || kept_out(from + 1))) ++from;
  if (from >= last) {
    Retried(core, true);
    return step;
  }
  if (static_cast<int>(from) > job_.progress().retry_index) {
    job_.OnRetryIndex(from);
    approached_ = false;
  }
  size_t to = from + 1;
  while (to < last && !kept_out(to + 1)) ++to;
  const JobPose& goal = poses[from];
  if (WayOnFor(core, piece.path, static_cast<int>(from))) return WayOnStep();
  const bool resume = resume_.has_value();
  resume_.reset();
  blade_carry_ = false;
  if (rejoin_ || (!approached_ && core.OnInactive()) ||
      (!approached_ && !resume && std::hypot(goal.x - mower.x, goal.y - mower.y) > core.config().approach_distance)) {
    spinup_since_.reset();
    way_in_area_ = false;
    leg_ = Leg::kApproach;
    step.kind = JobStep::Kind::kApproach;
    step.goal = goal;
    return step;
  }
  if (IsMowKind(goal.kind) && !BladeReady(core, now_s)) return step;
  retry_to_ = to;
  BeginFollow(from);
  step.kind = JobStep::Kind::kFollow;
  step.path.is_outline = path->is_outline;
  step.path.poses.assign(poses.begin(), poses.begin() + static_cast<std::ptrdiff_t>(to) + 1);
  step.start_index = from;
  if (resume) StartAtFoot(&step, mower.x, mower.y);
  follow_start_ = step.start_index;
  return step;
}

void MowingPart::TickPath(CoreAccess core, double now_s) {
  if (leg_ == Leg::kFollow && now_s - last_checkpoint_s_ >= core.config().checkpoint_period) {
    last_checkpoint_s_ = now_s;
    core.CheckpointNow();
  }
  TickBackwards(core);
  TickTurnBack(core, now_s);
}

}  // namespace mowbite_logic
