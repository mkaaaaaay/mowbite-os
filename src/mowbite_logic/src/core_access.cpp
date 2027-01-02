#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/logic_core.h"
#include "mowbite_time/sun.h"

namespace mowbite_logic {

const LogicConfig& CoreFacts::config() const {
  return read_->config_;
}

State CoreFacts::state() const {
  return read_->state_;
}

bool CoreFacts::emergency() const {
  return read_->emergency_;
}

const HardwareSnapshot& CoreFacts::hw() const {
  return read_->hw_;
}

const std::optional<PoseSnapshot>& CoreFacts::pose() const {
  return read_->pose_;
}

const std::optional<RoughFix>& CoreFacts::rough_fix() const {
  return read_->rough_fix_;
}

const Reason& CoreFacts::drivable_problem() const {
  return read_->drivable_problem_;
}

bool CoreFacts::DockContact() const {
  return read_->DockContact();
}

Reason CoreFacts::Busy() const {
  return read_->Busy();
}

Reason CoreFacts::HoldProblem() const {
  return read_->HoldProblem();
}

Reason CoreFacts::Unsafe() const {
  return read_->Unsafe();
}

Reason CoreFacts::AccuracyReason(float accuracy, double limit) const {
  return read_->AccuracyReason(accuracy, limit);
}

bool CoreFacts::Held() const {
  return read_->Held();
}

double CoreFacts::clock_offset() const {
  return read_->clock_offset_;
}

bool CoreFacts::RtkFixed() const {
  constexpr double kRtkFixAge = 2.0;
  return read_->rtk_fix_s_ && read_->hw_.time_s - *read_->rtk_fix_s_ <= kRtkFixAge;
}

bool CoreFacts::DockingTone() const {
  return read_->DockingTone();
}

std::string CoreFacts::InvalidRun(const ScheduleRun& run) const {
  return read_->InvalidRun(run);
}

Reason CoreFacts::ScheduleProblem(const StartRequest& request, const ScheduleRun& run, double now_s) const {
  return read_->ScheduleProblem(request, run, now_s);
}

bool CoreFacts::SunsetWanted() const {
  return read_->SunsetWanted();
}

const std::optional<double>& CoreFacts::SunsetDue() const {
  return read_->home_.sunset_due();
}

bool CoreFacts::clock_safe() const {
  return read_->clock_safe_;
}

const std::string& CoreFacts::clock_reason() const {
  return read_->clock_reason_;
}

const std::optional<std::pair<double, double>>& CoreFacts::datum() const {
  return read_->datum_;
}

const std::optional<DockPose>& CoreFacts::dock() const {
  return read_->dock_;
}

bool CoreFacts::charge_stop() const {
  return read_->charge_stop_;
}

const StartRequest& CoreFacts::start_request() const {
  return read_->mowing_.start_request();
}

double CoreFacts::DockedHeading() const {
  return read_->DockedHeading();
}

bool CoreFacts::ContactsBack() const {
  return read_->ContactsBack();
}

bool CoreFacts::LeavesForwards() const {
  return read_->LeavesForwards();
}

const char* CoreFacts::LeaveWords() const {
  return read_->LeaveWords();
}

Reason CoreFacts::RequestMowProblem(const StartRequest& request) const {
  return read_->RequestMowProblem(request);
}

Reason CoreFacts::DriveProblem() const {
  return read_->DriveProblem();
}

Reason CoreFacts::MoveProblem() const {
  return read_->MoveProblem();
}

double CoreFacts::DockAccuracyLimit() const {
  return read_->DockAccuracyLimit();
}

Reason CoreFacts::UndockEndProblem(double x, double y, double at_most) const {
  return read_->UndockEndProblem(x, y, at_most);
}

Reason CoreFacts::DockProblem() const {
  return read_->DockProblem();
}

Reason CoreFacts::WrongState() const {
  return read_->WrongState();
}

std::optional<double> CoreFacts::UndockDistance(double x, double y, double at_most) const {
  return read_->UndockDistance(x, y, at_most);
}

bool CoreFacts::CanDock() const {
  return read_->CanDock();
}

bool CoreFacts::PoseGood() const {
  return read_->PoseGood();
}

bool CoreFacts::PoseFixed() const {
  return read_->PoseFixed();
}

Reason CoreFacts::PositionProblem() const {
  return read_->PositionProblem();
}

Reason CoreFacts::DockPositionProblem() const {
  return read_->DockPositionProblem();
}

bool CoreFacts::DocksWithoutFix() const {
  return read_->DocksWithoutFix();
}

bool CoreFacts::DockedLast() const {
  return read_->DockedLast();
}

const std::vector<Ring>& CoreFacts::drivable() const {
  return read_->drivable_;
}

double CoreFacts::BladeDepthOff() const {
  const auto& pose = read_->pose_;
  if (!pose) return 0.0;
  const double c = std::cos(pose->heading);
  const double s = std::sin(pose->heading);
  return read_->blade_areas_.DepthOff(pose->x + c * read_->blade_ahead_ - s * read_->blade_offset_,
                                      pose->y + s * read_->blade_ahead_ + c * read_->blade_offset_);
}

std::vector<Ring> CoreFacts::KeepOuts() const {
  std::vector<Ring> rings = read_->obstacles_;
  rings.insert(rings.end(), read_->inactive_.begin(), read_->inactive_.end());
  return rings;
}

const std::vector<Ring>& CoreFacts::inactive() const {
  return read_->inactive_;
}

const std::vector<Ring>& CoreFacts::obstacles() const {
  return read_->obstacles_;
}

bool CoreFacts::OnInactive() const {
  return read_->OnInactive();
}

const Reason& CoreFacts::mow_map_problem() const {
  return read_->mow_map_problem_;
}

Reason CoreFacts::StartProblem(const std::vector<std::string>& tasks) const {
  return read_->StartProblem(tasks);
}

const std::string& CoreFacts::JobId() const {
  return read_->JobId();
}

bool CoreFacts::HomeReachable() const {
  return read_->HomeReachable();
}

EffectQueue& CoreAccess::effects() {
  return core_->effects_;
}

std::string& CoreAccess::client() {
  return core_->client_;
}

HomeWatch& CoreAccess::home() {
  return core_->home_.watch();
}

std::string CoreAccess::AddEvent(const std::string& type, json details) {
  return core_->AddEvent(type, std::move(details));
}

void CoreAccess::Notify(std::string line) {
  core_->Notify(std::move(line));
}

void CoreAccess::TellBackwardsBlind(const std::string& what) {
  const ObstaclePart& obstacles = obstacle_part();
  AddEvent("REVERSING_WITHOUT_SIGHT", {{"reason", obstacles.WatchReason()},
                                       {"source", obstacles.WatchSource()},
                                       {"severity", "warning"},
                                       {"resume", "auto"}});
  Notify(what + ": backwards without sight behind the mower (" + obstacles.WatchSource() + ": " +
         obstacles.WatchReason() + ")");
}

void CoreAccess::LockDriveOn() {
  core_->LockDriveOn();
}

void CoreAccess::SetState(State state) {
  core_->SetState(state);
}

void CoreAccess::CommandCancels() {
  core_->CommandCancels();
}

void CoreAccess::RefuseStart(const Reason& why) {
  core_->RefuseStart(why);
}

void CoreAccess::RefuseDrive(const Reason& why) {
  core_->RefuseDrive(why);
}

void CoreAccess::RefuseCommand(const std::string& command, const Reason& why) {
  core_->RefuseCommand(command, why);
}

void CoreAccess::RunEnds(const std::string& code, const std::string& detail) {
  core_->RunEnds(code, detail);
}

void CoreAccess::FinishRun() {
  core_->FinishRun();
}

void CoreAccess::SetRunPhase(RunPhase phase) {
  core_->SetRunPhase(phase);
}

void CoreAccess::SetHold(int64_t until) {
  core_->SetHold(until);
}

void CoreAccess::EndLeave(const Reason& why) {
  core_->undocking_.EndLeave(why);
}

void CoreAccess::BeginDrive(double x, double y) {
  core_->BeginDrive(x, y);
}

void CoreAccess::StartMowing() {
  core_->StartMowing();
}

void CoreAccess::CancelDrive(const Reason& reason) {
  core_->CancelDrive(reason);
}

std::string CoreAccess::NewId() {
  return core_->NewId();
}

void CoreAccess::CheckpointNow() {
  core_->CheckpointNow();
}

void CoreAccess::BeginDockCheck(DockCheck purpose) {
  core_->BeginDockCheck(purpose);
}

void CoreAccess::AreasPassedOver(const std::vector<JobArea>& areas) {
  core_->AreasPassedOver(areas);
}

void CoreAccess::AreaSkipped(const JobArea& area, const Reason& why) {
  core_->AreaSkipped(area, why);
}

void CoreAccess::EndJob(bool finished, bool home, const Reason& why) {
  core_->EndJob(finished, home, why);
}

void CoreAccess::OnRefusedOutside(const Reason& why) {
  core_->unattended_.OnRefusedOutside(why);
}

void CoreAccess::OnDockingWithoutPosition(const Reason& why) {
  core_->unattended_.OnDockingWithoutPosition(why);
}

void CoreAccess::GoHome(const Reason& why) {
  core_->GoHome(why);
}

const ObstaclePart& CoreFacts::obstacle_part() const {
  return read_->obstacle_part_;
}

const ObstaclePart& CoreFacts::local_obstacles() const {
  return read_->local_obstacles_;
}

ObstaclePart& CoreAccess::obstacle_part() {
  return core_->obstacle_part_;
}

const char* WayName(const EscapeWay& way) {
  if (way.metres < 0) return "back";
  if (way.curve > 0) return "left";
  return way.curve < 0 ? "right" : "ahead";
}

std::optional<EscapeWay> StuckWayFor(const std::vector<EscapeWay>& ways, int attempt, double max_m) {
  const auto fits = [max_m](const EscapeWay& w) {
    return std::isfinite(w.curve) && std::fabs(w.metres) > 0 && std::fabs(w.metres) <= max_m + 1e-6;
  };
  if (attempt >= 2) {
    const auto arc =
        std::find_if(ways.begin(), ways.end(), [&](const EscapeWay& w) { return fits(w) && w.metres > 0; });
    if (arc != ways.end()) return *arc;
  }
  const auto any = std::find_if(ways.begin(), ways.end(), fits);
  return any != ways.end() ? std::optional<EscapeWay>(*any) : std::nullopt;
}

namespace {

DockPose AlongWay(const DockPose& from, const EscapeWay& way) {
  if (way.curve == 0) {
    return {from.x + way.metres * std::cos(from.heading), from.y + way.metres * std::sin(from.heading), from.heading};
  }
  const double heading = from.heading + way.metres * way.curve;
  return {from.x + (std::sin(heading) - std::sin(from.heading)) / way.curve,
          from.y - (std::cos(heading) - std::cos(from.heading)) / way.curve, heading};
}

}  // namespace

std::optional<EscapeWay> FindWayOut(CoreFacts core, Reason* why, std::optional<EscapeTries>* tries, int path) {
  const auto& mower = core.pose();
  if (!mower || !core.PoseGood()) {
    why->With("escape_result", "none");
    return std::nullopt;
  }
  const DockPose here{mower->x, mower->y, mower->heading};
  if (*tries && ((*tries)->path != path ||
                 std::hypot(here.x - (*tries)->first.x, here.y - (*tries)->first.y) > kStuckPlace)) {
    tries->reset();
  }
  const int count = *tries ? (*tries)->count : 0;
  const auto failed = [why](const std::string& text) {
    why->WithMessage(why->message + "; " + text).With("escape_result", "failed");
    return std::nullopt;
  };
  if (count >= kEscapeTries) return failed("getting free did not help");
  // Backwards only with a watch sensor behind the mower that will see: never blind, as backing out may go.
  const bool watch = core.obstacle_part().Watches();
  for (const EscapeWay& way : why->ways) {
    if (way.metres == 0 || (way.metres < 0 && !watch)) continue;
    const DockPose end = AlongWay(here, way);
    if (*tries && std::any_of((*tries)->points.begin(), (*tries)->points.end(), [&end](const DockPose& p) {
          return std::hypot(end.x - p.x, end.y - p.y) < kEscapeSeen;
        })) {
      continue;
    }
    if (!*tries) *tries = EscapeTries{here, path, 0, {}};
    EscapeTries& counted = **tries;
    counted.count++;
    counted.points.push_back(here);
    counted.points.push_back(end);
    why->With("escape", std::round(way.metres * 100.0) / 100.0)
        .With("escape_way", WayName(way))
        .With("escape_try", counted.count);
    return way;
  }
  if (count > 0) return failed("getting free did not help, no new way out");
  why->With("escape_result", "none");
  return std::nullopt;
}

std::string WayOutText(const EscapeWay& way) {
  const std::string how = way.metres < 0 ? " m straight back"
                          : way.curve > 0 ? " m on an arc to the left"
                          : way.curve < 0 ? " m on an arc to the right"
                                          : " m straight ahead";
  return Metres(std::fabs(way.metres)) + how;
}

std::vector<DockPose> WayOutPoses(const DockPose& from, const EscapeWay& way) {
  std::vector<DockPose> poses;
  const int count = std::max(2, static_cast<int>(std::ceil(std::fabs(way.metres) / kBackSpacing - 1e-9)));
  for (int i = 0; i <= count; ++i) poses.push_back(AlongWay(from, {way.metres * i / count, way.curve}));
  return poses;
}

std::vector<DockPose> RestOfWay(const std::vector<DockPose>& way, double x, double y, double* left) {
  size_t best = 0;
  double best_t = 0;
  double best_d = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < way.size(); ++i) {
    const double dx = way[i + 1].x - way[i].x;
    const double dy = way[i + 1].y - way[i].y;
    const double length2 = dx * dx + dy * dy;
    const double t = length2 > 0 ? std::clamp(((x - way[i].x) * dx + (y - way[i].y) * dy) / length2, 0.0, 1.0) : 0.0;
    const double d = std::hypot(way[i].x + t * dx - x, way[i].y + t * dy - y);
    if (d < best_d) {
      best = i;
      best_t = t;
      best_d = d;
    }
  }
  std::vector<DockPose> rest;
  *left = 0;
  if (way.size() < 2) return rest;
  const DockPose& a = way[best];
  const DockPose& b = way[best + 1];
  const double turn = std::atan2(std::sin(b.heading - a.heading), std::cos(b.heading - a.heading));
  rest.push_back({a.x + best_t * (b.x - a.x), a.y + best_t * (b.y - a.y), a.heading + best_t * turn});
  for (size_t i = best + 1; i < way.size(); ++i) {
    *left += std::hypot(way[i].x - rest.back().x, way[i].y - rest.back().y);
    rest.push_back(way[i]);
  }
  return rest;
}

const MowingJob& CoreFacts::job() const {
  return read_->mowing_.job();
}

int CoreFacts::MowingPause() const {
  return read_->mowing_.pause();
}

bool CoreFacts::LegMows() const {
  return read_->mowing_.LegMows();
}

const Reason& CoreFacts::MowingFault() const {
  return read_->mowing_.FaultReason();
}

bool CoreFacts::ScheduleRuns() const {
  return read_->schedule_.run().has_value();
}

std::optional<RunPhase> CoreFacts::ContinuePhase() const {
  const auto& run = read_->schedule_.run();
  return run && run->continued ? std::optional(run->phase) : std::nullopt;
}

Reason CoreFacts::RunProblem(const ScheduleRun& run, double now_s) const {
  return ScheduleProblem(SchedulePart::RunRequest(run), run, now_s);
}

void CoreAccess::AnnounceContinued(const ScheduleRun& run, double now_s) {
  core_->schedule_.Announce(*this, run, now_s, true);
}

bool CoreFacts::FromAway() const {
  return read_->remote_.Runs();
}

bool CoreFacts::Waking() const {
  return read_->standby_.Waking();
}

Reason CoreFacts::WakingProblem() const {
  return read_->WakingProblem();
}

bool CoreAccess::AnnounceRemote(CommandOutcome* out) {
  return core_->remote_.Announce(*this, out);
}

void CoreAccess::WithdrawRun(const std::string& source) {
  core_->schedule_.Withdraw(*this, source);
}

void CoreAccess::PassOver(const std::vector<std::string>& area_ids) {
  if (auto& run = core_->schedule_.run()) run->request.pass_over = area_ids;
}

void CoreAccess::RefuseMowing(const Reason& why) {
  core_->RefuseMowing(why);
}

void CoreAccess::RefuseDockCheck(const Reason& why) {
  core_->RefuseDockCheck(why);
}

std::optional<double> NextSunset(CoreFacts core, double now_s) {
  const auto& datum = core.datum();
  if (!datum) return std::nullopt;
  const double unix_s = now_s + core.clock_offset();
  for (const double day : {unix_s, unix_s + 86400.0}) {
    const mowbite_time::SunDay sun = mowbite_time::SunTimes(datum->first, datum->second, day);
    // To the next full 5 minutes: with the second of the sunset the way home would tell the place of the mower.
    if (sun.set && *sun.set > unix_s) return std::ceil(*sun.set / 300.0) * 300.0 - core.clock_offset();
  }
  return std::nullopt;
}

void TellFreed(CoreAccess core, Reason why) {
  json details = {{"try", 1}, {"tries", 1}};
  PutReason(&details, "STUCK", why.With("escape_result", "freed"));
  core.AddEvent("STUCK", std::move(details));
}

void LogicCore::OnBladeAreas(std::vector<Ring> mow, std::vector<Ring> nav, std::vector<Ring> unmowed) {
  blade_areas_ = {std::move(mow), std::move(nav), std::move(unmowed)};
}

void LogicCore::SetBlade(double ahead, double offset) {
  blade_ahead_ = ahead;
  blade_offset_ = offset;
}

}  // namespace mowbite_logic
