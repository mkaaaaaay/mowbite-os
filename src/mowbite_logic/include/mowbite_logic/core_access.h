#ifndef MOWBITE_LOGIC_CORE_ACCESS_H
#define MOWBITE_LOGIC_CORE_ACCESS_H

#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/logic_types.h"

namespace mowbite_logic {

class LogicCore;
class MowingJob;

// m, no limit of a way out.
constexpr double kAnyWay = std::numeric_limits<double>::infinity();

// What a part of the logic reads of the core it belongs to. The core hands it in with each call and the parts keep no
// pointer to the core, so a copy of the core stays whole.
class CoreFacts {
 public:
  explicit CoreFacts(const LogicCore& core) : read_(&core) {}

  const LogicConfig& config() const;
  State state() const;
  bool emergency() const;
  const HardwareSnapshot& hw() const;
  const std::optional<PoseSnapshot>& pose() const;
  const std::optional<RoughFix>& rough_fix() const;
  const Reason& drivable_problem() const;
  bool DockContact() const;
  Reason Busy() const;
  Reason HoldProblem() const;
  Reason Unsafe() const;
  Reason AccuracyReason(float accuracy, double limit) const;
  bool Held() const;
  double clock_offset() const;
  std::string InvalidRun(const ScheduleRun& run) const;
  Reason ScheduleProblem(const StartRequest& request, const ScheduleRun& run, double now_s) const;
  bool SunsetWanted() const;
  // The deadline of the sunset of this run (monotonic s), empty when none is reckoned.
  const std::optional<double>& SunsetDue() const;
  bool clock_safe() const;
  // An RTK fixed position came within the last kRtkFixAge s of the hardware status.
  bool RtkFixed() const;
  // LogicCore::DockingTone.
  bool DockingTone() const;
  const std::string& clock_reason() const;
  const std::optional<std::pair<double, double>>& datum() const;
  const std::optional<DockPose>& dock() const;
  bool charge_stop() const;
  const StartRequest& start_request() const;
  double DockedHeading() const;
  bool ContactsBack() const;
  bool LeavesForwards() const;
  const char* LeaveWords() const;
  Reason RequestMowProblem(const StartRequest& request) const;
  Reason DriveProblem() const;
  Reason MoveProblem() const;
  double DockAccuracyLimit() const;
  Reason UndockEndProblem(double x, double y, double at_most = kAnyWay) const;
  Reason DockProblem() const;
  Reason WrongState() const;
  std::optional<double> UndockDistance(double x, double y, double at_most = kAnyWay) const;
  bool CanDock() const;
  bool PoseGood() const;
  bool PoseFixed() const;
  Reason PositionProblem() const;
  Reason DockPositionProblem() const;
  bool DocksWithoutFix() const;
  bool DockedLast() const;
  const std::vector<Ring>& drivable() const;
  // m the centre of the blade lies in where it stays off, 0 elsewhere (BladeAreas).
  double BladeDepthOff() const;
  // The obstacles and the inactive areas.
  std::vector<Ring> KeepOuts() const;
  bool OnInactive() const;
  const std::vector<Ring>& inactive() const;
  const std::vector<Ring>& obstacles() const;
  const Reason& mow_map_problem() const;
  Reason StartProblem(const std::vector<std::string>& tasks) const;
  const std::string& JobId() const;
  bool HomeReachable() const;
  const ObstaclePart& obstacle_part() const;
  // The same of obstacles/local_status, while the heading is not known.
  const ObstaclePart& local_obstacles() const;
  const MowingJob& job() const;
  // In MOWING: what pauses it, whether this leg mows, and the fault it stands for.
  int MowingPause() const;
  bool LegMows() const;
  const Reason& MowingFault() const;
  // A run of the schedule goes on or is announced; the phase of one that goes on with the open job after a wait
  // (ContinuePart), none without it.
  bool ScheduleRuns() const;
  // The command that runs came from away (RemotePart).
  bool FromAway() const;
  // The mower wakes from standby: no drive begins yet; as a reason for what does not wait for it.
  bool Waking() const;
  Reason WakingProblem() const;
  std::optional<RunPhase> ContinuePhase() const;
  // Why this run may not start now, as if it came from the schedule.
  Reason RunProblem(const ScheduleRun& run, double now_s) const;

 private:
  const LogicCore* read_;
};

// What a part of the logic reads and changes of the core, handed in like CoreFacts.
class CoreAccess : public CoreFacts {
 public:
  explicit CoreAccess(LogicCore& core) : CoreFacts(core), core_(&core) {}

  EffectQueue& effects();
  // The client of the command being run, for its events.
  std::string& client();
  HomeWatch& home();
  std::string AddEvent(const std::string& type, json details);
  void Notify(std::string line);
  // REVERSING_WITHOUT_SIGHT with the watch sensor that does not see; what: who drives backwards, for the line.
  void TellBackwardsBlind(const std::string& what);
  void LockDriveOn();
  void SetState(State state);
  void CommandCancels();
  void RefuseStart(const Reason& why);
  void RefuseMowing(const Reason& why);
  void RefuseDockCheck(const Reason& why);
  void RefuseDrive(const Reason& why);
  void RefuseCommand(const std::string& command, const Reason& why);
  void RunEnds(const std::string& code, const std::string& detail = "");
  void FinishRun();
  void SetRunPhase(RunPhase phase);
  void SetHold(int64_t until);
  void EndLeave(const Reason& why);
  void BeginDrive(double x, double y);
  void StartMowing();
  void CancelDrive(const Reason& reason);
  std::string NewId();
  void CheckpointNow();
  void BeginDockCheck(DockCheck purpose);
  void AreasPassedOver(const std::vector<JobArea>& areas);
  void AreaSkipped(const JobArea& area, const Reason& why);
  void EndJob(bool finished, bool home, const Reason& why = Reason());
  void GoHome(const Reason& why);
  void OnRefusedOutside(const Reason& why);
  void OnDockingWithoutPosition(const Reason& why);
  // A command would set the standing mower going (RemotePart): true when it is announced or waits instead.
  bool AnnounceRemote(CommandOutcome* out);
  ObstaclePart& obstacle_part();
  // The run that goes on with the open job: its announcement begins, it ends without a word to the user, and the areas
  // it leaves out.
  void AnnounceContinued(const ScheduleRun& run, double now_s);
  void WithdrawRun(const std::string& source);
  void PassOver(const std::vector<std::string>& area_ids);

 private:
  LogicCore* core_;
};

// Tries to get free at one place (the user 06.12.: up to kEscapeTries): where and on which path the first began, and
// every point one began or ends at, none of which another may end at.
struct EscapeTries {
  DockPose first;
  int path = -1;
  int count = 0;
  std::vector<DockPose> points;
};
constexpr int kEscapeTries = 3;
// m: a way out that ends this near a point of an earlier try at the place goes there twice.
constexpr double kEscapeSeen = 0.1;

// A turn at the start of a way that the follower refused (OUTSIDE with its ways): the first of them to get free along,
// told in why (escape, escape_way, escape_try) and counted in tries, or none with escape_result in why: failed after
// kEscapeTries at the place (within kStuckPlace of the first, on the same path) or when none is left that goes to a
// new point, none without a way out (none found, no good pose, backwards without a watch sensor set up behind the
// mower).
std::optional<EscapeWay> FindWayOut(CoreFacts core, Reason* why, std::optional<EscapeTries>* tries, int path);
// The name of a way out in events (escape_way): back, left, right, ahead.
const char* WayName(const EscapeWay& way);
// The way to get unstuck at the attempt-th try at a place (the user 20.12.), of the follower's ways in its order
// (WaysOut with stuck_m: back first when free, then the arcs ahead, the freer first): the first at the first try, an
// arc ahead first from the second on, else back; none without one. Only ways of at most max_m count.
std::optional<EscapeWay> StuckWayFor(const std::vector<EscapeWay>& ways, int attempt, double max_m);
// The poses from the mower along way, at most kBackSpacing apart, facing along it.
std::vector<DockPose> WayOutPoses(const DockPose& from, const EscapeWay& way);
// The way out for the log: "0.35 m straight ahead", "0.40 m on an arc to the left", "0.20 m straight back".
std::string WayOutText(const EscapeWay& way);
// What is left of a way out from the point on it nearest to (x, y): that point and the poses after it, its length in
// left.
std::vector<DockPose> RestOfWay(const std::vector<DockPose>& way, double x, double y, double* left);
// The first sunset (monotonic s) after now_s, none within two days; needs the datum.
std::optional<double> NextSunset(CoreFacts core, double now_s);
// Got free for the turn of why: STUCK with reason OUTSIDE, escape_result freed.
void TellFreed(CoreAccess core, Reason why);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_CORE_ACCESS_H
