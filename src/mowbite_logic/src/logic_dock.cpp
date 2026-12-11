#include "mowbite_logic/logic_core.h"

#include <utility>

namespace mowbite_logic {

Reason LogicCore::DockProblem() const {
  if (!DockContact()) return {};
  if (!dock_) return Reason("NO_DOCK", "The mower is on a docking station, but the map has none: record it first");
  return UndockEndProblem(dock_->x, dock_->y);
}

void LogicCore::OnDrivableAreas(std::vector<Ring> drivable, std::vector<Ring> obstacles, const Reason& problem) {
  drivable_ = std::move(drivable);
  obstacles_ = std::move(obstacles);
  drivable_problem_ = problem;
  docking_part_.CheckDockInAreas(CoreAccess(*this));
}

bool LogicCore::DockContact() const {
  return hw_.telemetry_ok && hw_.dock_contact;
}

void LogicCore::OnMapDock(const std::optional<DockPose>& dock) {
  dock_ = dock;
  if (dock) docking_part_.learner().SetStation(dock->x, dock->y, dock->heading);
  docking_part_.CheckDockInAreas(CoreAccess(*this));
}

bool LogicCore::ContactsBack() const {
  return config_.dock_contact_x < 0;
}

bool LogicCore::LeavesForwards() const {
  return DockContact() && ContactsBack();
}

bool LogicCore::CanDock() const {
  return config_.dock_contact_x != 0;
}

bool LogicCore::Docking() const {
  return state_ == State::kDocking;
}

void LogicCore::SetDockingSettings(double approach_distance, int retry_count) {
  config_.dock.approach_distance = approach_distance;
  config_.dock.retry_count = retry_count;
}

void LogicCore::SetDockingLearning(bool learning) {
  docking_part_.SetLearning(learning);
}

void LogicCore::RestoreDockLearner(const json& saved) {
  docking_part_.learner().Restore(saved);
  if (dock_) docking_part_.learner().SetStation(dock_->x, dock_->y, dock_->heading);
}

const DockLearner& LogicCore::DockLearnerNow() const {
  return docking_part_.learner();
}

json LogicCore::DockingLearned() const {
  return docking_part_.Learned();
}

void LogicCore::ResetDockLearner() {
  docking_part_.ResetLearned();
}

void LogicCore::OnAppAction() {
  docking_part_.OnAppAction();
}

void LogicCore::OnDockingTone(bool plays) {
  if (plays) {
    docking_tone_s_ = hw_.time_s;
  } else {
    docking_tone_s_.reset();
  }
}

bool LogicCore::DockingTone() const {
  // The sound node tells it once a second.
  constexpr double kDockingToneFor = 3.0;
  return docking_tone_s_ && hw_.time_s - *docking_tone_s_ <= kDockingToneFor;
}

}  // namespace mowbite_logic
