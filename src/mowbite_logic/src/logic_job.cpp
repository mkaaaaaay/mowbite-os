#include "mowbite_logic/logic_core.h"

#include <string>
#include <utility>

namespace mowbite_logic {

bool LogicCore::Mowing() const {
  return state_ == State::kMowing;
}

void LogicCore::StartMowing() {
  mowing_.PrepareStart(CoreAccess(*this));
  SetState(State::kMowing);
  SetRunPhase(RunPhase::kMowing);
  home_.TryAgain();
  CheckpointNow();
}

void LogicCore::EndJob(bool finished, bool home, const Reason& why) {
  if (state_ != State::kMowing) return;
  if (finished) {
    RunEnds("JOB_COMPLETE");
  } else if (!why.empty()) {
    RunEnds(why.code, why.fields.value("detail", ""));
  }
  if (finished) {
    AddEvent("JOB_COMPLETE", mowing_.JobEndDetails());
    mowing_.job().Complete();
  }
  if (home) {
    GoHome(why);
  } else {
    SetState(State::kIdle);
  }
  CheckpointNow();
}

void LogicCore::OnMowMap(std::vector<JobArea> areas, const Reason& problem) {
  MowingJob& job = mowing_.job();
  const JobArea* before = job.CurrentArea();
  const uint64_t shape_before = before ? before->shape : 0;
  const std::string id_before = before ? before->id : "";
  job.SetAreas(std::move(areas));
  mow_map_problem_ = problem;
  // The plan is for an area that is no longer where it was, no longer mowed or of another shape.
  const JobArea* area = job.CurrentArea();
  const bool outdated = job.HasPlan() && (!area || area->id != job.progress().area_id || !area->mowable ||
                                          area->shape != shape_before);
  // Out of MOWING the plan stays for the next start, which plans anew; none of its lanes is driven on.
  if (outdated) mowing_.PlanOutdated();
  if (state_ != State::kMowing) return;
  // A plan on its way was asked for with the map before: none of its lanes is driven on either.
  const bool same = area && area->id == id_before && area->mowable && area->shape == shape_before;
  if (!same && mowing_.DropPlanOnItsWay()) Notify("Mowing: the area changed while it was planned, planning it anew");
  if (!problem.empty()) Pause(kPauseFault, problem);
  if (outdated) {
    // It goes, continue plans anew.
    Pause(kPauseFault, Reason("MAP_CHANGED", "The mowing areas changed while mowing: continue plans anew"));
    mowing_.DropPlan();
  }
}

void LogicCore::RestoreJob(const JobProgress& progress) {
  mowing_.job().Restore(progress);
  SetDue<ActionsChanged>(true);
}

}  // namespace mowbite_logic
