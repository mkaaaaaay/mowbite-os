#ifndef MOWBITE_LOGIC_MOWING_PART_H
#define MOWBITE_LOGIC_MOWING_PART_H

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

// m outside of the drivable areas the blade goes off at and may run again at. The follower ends the path at its
// geofence_margin (0.5) only.
constexpr double kBladeOffOutside = 0.25;
constexpr double kBladeOnOutside = 0.10;
// m its centre lies over a navigation area or one not to mow until it goes off; lanes keep it half its width off them.
constexpr double kBladeOffUnmowed = 0.10;

// MOWING: the job, its session, pauses, the legs of the job and skips (logic_mowing.cpp). The calls are those of
// LogicCore with the same names.
class MowingPart {
 public:
  // tasks and restart of mowing.start; the problem with them for -32602 and its field, empty if none. The request
  // is set only without a problem.
  std::string ReadStartRequest(CoreFacts core, const json& params, StartRequest* request,
                               std::string* field) const;
  // mowing.start as ReadStartRequest read it: the refusal, or the reference check on the station, or mowing.
  Reason RequestStart(CoreAccess core, StartRequest request, const Reason& node_problem, CommandOutcome* out);
  // The job StartMowing continues or begins, before the state changes.
  void PrepareStart(CoreAccess core);
  void ApplySkips(CoreAccess core);
  // The plan, its cut and a plan or cut on its way go; the place stays for the next plan.
  void DropPlan();
  // The answer of a plan asked for is not taken any more, the area is planned anew; false when none is on its way.
  bool DropPlanOnItsWay();
  // The map is no longer the one the plan was made of.
  void PlanOutdated() {
    plan_outdated_ = true;
  }
  // The lane a mower at (x, y, heading) stands on, ahead of it (LaneAhead): none without a plan of the map as it is,
  // so none after a restart and none without a job.
  std::vector<JobPose> LaneAhead(double x, double y, double heading) const;
  // A pause for GPS counts as the position lost (kLostPlace).
  void Pause(CoreAccess core, int why, const Reason& reason);
  void Unpause(CoreAccess core, int why);
  JobStep NextJobStep(CoreAccess core, double now_s);
  void OnJobPlanned(CoreAccess core, std::vector<JobPath> paths, const std::string& fingerprint);
  void OnJobPlanFailed(CoreAccess core, const Reason& why);
  void OnJobProgress(CoreFacts core, size_t index);
  void OnLegEnded(CoreAccess core, LegEnd end, size_t index, const Reason& reason);
  // The planner's cut of the plan by the circles (JobStep kCut); the pieces carry the numbers of the plan's paths.
  void OnCutAnswer(CoreAccess core, const CutAnswer& answer);
  void OnStuckWays(CoreAccess core, const StuckWaysAnswer& answer);
  // obstacle_mode avoid, while the follower drives a path (logic_ahead.cpp): the question for a way around objects
  // ahead, the path with that way in it once they stood long enough, or the cut of the rest of the plan by them.
  // cut_free: no cut is on its way. NextAheadStep gives a step exactly where AheadDue holds.
  bool AheadDue(CoreFacts core, double now_s, bool cut_free) const {
    return ChooseAhead(core, now_s, cut_free).kind != AheadChoice::Kind::kNone;
  }
  JobStep NextAheadStep(CoreAccess core, double now_s, bool cut_free);
  void OnAheadWay(CoreAccess core, const AheadWayAnswer& answer);
  void OnAroundStage(CoreAccess core, AroundStage stage);
  // Objects lie in the way ahead that nothing is kept out of yet: slow.
  bool AheadSlow(CoreFacts core) const;
  // Whether a way around objects took the place of the lane and the mower is not behind them yet.
  bool GoesAround() const { return around_.has_value(); }
  // The mower stands waiting for the way of the leg for too long (G22): the blade off until the next path.
  void OnWayLate(CoreAccess core);
  // The follower drives a leg of the job.
  bool LegDrives() const;
  // SetState into MOWING: the job id once, a new session.
  void Enter(CoreAccess core);
  // SetState into UNDOCKING for mowing: the trip takes the id of the job the start goes on with or begins.
  void BeginTrip(CoreAccess core);
  // The trip of a job ends out of undocking for it, mowing and the way home after it.
  void EndTrip();
  // SetState out of MOWING: the session, the leg, pauses and skips end.
  void Leave(CoreAccess core);
  // Since when mowing stands, for whatever reason: no leg moved the mower.
  void TickStand(CoreFacts core, double now_s);
  // In a pause for GPS: mowing goes on once the position stayed good for gps_wait_time. Out of it the place the
  // position was lost at is forgotten once the mower is farther than kLostPlace from it with a good one.
  void TickGpsWait(CoreAccess core, double now_s);
  // JOB_COMPLETE and JOB_RESET: the pieces of the job that stay unmowed and their m, none without.
  json JobEndDetails() const;
  // On a path the checkpoint is saved every checkpoint_period; on a path backwards of the plan the mower stands as
  // soon as watch sensors it goes by see no more.
  void TickPath(CoreAccess core, double now_s);

  MowingJob& job() {
    return job_;
  }
  const MowingJob& job() const {
    return job_;
  }
  StartRequest& start_request() {
    return start_request_;
  }
  const StartRequest& start_request() const {
    return start_request_;
  }
  const std::string& session_id() const {
    return session_id_;
  }
  const std::string& trip_job_id() const {
    return trip_job_id_;
  }
  int pause() const {
    return pause_;
  }
  // The reason of the pause that holds the mower now for robot_state: an emergency, a fault, the user, an obstacle,
  // then GPS; empty without a pause.
  const Reason& PauseReason() const;
  // The one of the fault among them, also while another holds the mower as well; empty without a fault.
  const Reason& FaultReason() const;
  // The place in the job, its pieces left out and the reason of a pause, for robot_state while mowing.
  void FillState(RobotStateData* s) const;
  Leg leg() const {
    return leg_;
  }
  // A pause stopped the leg on its way and the follower has not ended it yet: no blade, nothing of the follower.
  bool stopping() const {
    return stopping_;
  }
  const std::optional<double>& spinup_since() const {
    return spinup_since_;
  }
  // The follower got to a mow segment last: the blade runs on after the leg to the next one in the same area, until a
  // pause, another plan or an approach that leaves the area.
  bool blade_carry() const {
    return blade_carry_;
  }
  // Around an object, the blade on.
  bool DetourMows() const {
    return leg_ == Leg::kDetour && !detour_blade_off_;
  }
  // A path got stuck and the mower backs out of the place: the leg backwards is due or on its way.
  bool Backing() const {
    return back_.has_value();
  }
  // The path of the plan the job stands at goes backwards (a strip) and is due or on its way.
  bool BacksAlongPlan() const {
    const JobPath* path = job_.CurrentPath();
    return path && path->reverse && (leg_ == Leg::kNone || leg_ == Leg::kFollow);
  }
  // Backing out, getting free backwards, a path backwards of the plan or the way back to the place of a turn that
  // slid: due or on its way; the watch sensors look and objects behind hold.
  bool Reversing() const {
    return back_ || (way_out_ && way_out_->back) || BacksAlongPlan() || turn_back_;
  }
  // The blade belongs on where the mower is: along a mow segment, around an object, on the way to the next leg.
  bool LegMows() const;
  // The follower tells whether its path is to go straight back to the place of a turn that slid (or does): the blade
  // stops for it.
  void OnTurnBack(CoreFacts core, bool back);
  bool TurningBack() const {
    return turn_back_.has_value();
  }
  // G7: the job waits for a good position for gps_wait_time s, counted from the last jump, the blade off.
  void OnPositionJump(CoreAccess core, double distance_m);
  // It may go back now: the blade stands, the watch sensors see or obstacle_watch_wait s went by.
  bool TurnBackGo(CoreFacts core) const;
  // It may go on: not back, the blade up to speed again.
  bool TurnOnGo() const {
    return !turn_back_ && !turn_respin_;
  }
  // Every pose while mowing: with base_link more than kBladeOffOutside (m) outside of the drivable areas the blade goes
  // off and the path goes on, steering back; at kBladeOnOutside it stands until the blade is up to speed again. So
  // too with the blade more than kBladeOffUnmowed over what is not mowed, until it is off that.
  void OnMowingPose(CoreAccess core);
  // The mower stands in a turn on the spot for a fresh fix: the blade goes off as outside, until the turn goes on.
  void OnTurnWaits(CoreAccess core, bool waits);
  bool TurnWaits() const {
    return turn_waits_;
  }
  // The blade is off for that.
  bool Outside() const {
    return outside_;
  }
  // The mower stands at the edge until the blade stopped and is up to speed again; back to the place of a turn it goes
  // with the blade off.
  bool WaitsAtEdge() const {
    return (outside_ && back_inside_ && LegMows() && !turn_back_) || edge_respin_;
  }
  bool& skip_path() {
    return skip_path_;
  }
  bool& skip_area() {
    return skip_area_;
  }
  Reason& skip_why() {
    return skip_why_;
  }
  std::string& skip_client() {
    return skip_client_;
  }

  // Ends a path backwards once the sensors behind see no more: with every obstacles/status and once it goes stale.
  void TickBackwards(CoreAccess core);

 private:
  // The mower seen from above as a rectangle around base_link: as long to the back as to the front.
  struct Body {
    double half_width = 0.0;
    double length = 0.0;
    double reach = 0.0;
    // m from the body at pose to (x, y), 0 within it.
    double Gap(const JobPose& pose, double x, double y) const;
  };
  static Body BodyOf(CoreFacts core);
  // What a leg along a path is for: the area, its path and the first pose of a piece mowed again, -1 without. Where
  // the job moved on before the leg ended (a lost position), the poses it tells say nothing about the job.
  struct FollowOf {
    int area = -1;
    int path = -1;
    int first = -1;
    bool operator==(const FollowOf& other) const {
      return area == other.area && path == other.path && first == other.first;
    }
  };
  // What NextAheadStep does now.
  struct AheadChoice {
    // kOn: the same path to another end. kTake: the objects are kept out of from now on, with the way where there is a
    // gap between this piece and the next one.
    enum class Kind { kNone, kCut, kOn, kAsk, kTake };
    Kind kind = Kind::kNone;
    std::vector<AvoidCircle> added;
    bool gap = false;
    // The poses of the path the way goes from and to, and the last one driven after it.
    size_t leave = 0;
    size_t join = 0;
    size_t last = 0;
  };
  AheadChoice ChooseAhead(CoreFacts core, double now_s, bool cut_free) const;
  // The follower drives forwards along the plan, or around objects on it, and nothing is about to stop it.
  bool DrivesPlan(CoreFacts core) const;
  // A way around objects may be asked for and taken: on a mowing stretch with a good position, the blade on for good.
  bool MayGoAround(CoreFacts core) const;
  // Those of the objects the mower would come upon within kAheadReach.
  std::vector<ObjectAhead> InTheWay(CoreFacts core, const std::vector<ObjectAhead>& objects) const;
  // The pieces of the plan left to mow from the one the mower is on, without the poses the circles bar, and those
  // before and after them from where the mower may turn any way; none where it is in no piece. path_only: those of its
  // path alone.
  std::vector<JobPiece> PiecesAround(CoreFacts core, const std::vector<AvoidCircle>& circles, bool path_only) const;
  // ahead_ is for these objects: each lies with all it is kept out of within the circle asked with.
  bool StillAsked(const std::vector<ObjectAhead>& near) const;
  bool AheadRefused(CoreFacts core, double x, double y) const;
  // No way for ahead_: its place is not asked for again.
  void RefuseAhead();
  // The way of ahead_ goes forwards from pose to pose, outside of the circles; then without the poses at its ends that
  // are those of the path.
  bool AheadWayFits(CoreFacts core);
  void OnCutAhead(CoreAccess core, const CutAnswer& answer);
  void DropAhead();
  // The circles count from now on, told with the m of the area left out.
  void GoAround(CoreAccess core, const std::vector<AvoidCircle>& added, double left_out);
  // The planner gave the job no answer: it asks again where retry is set and tries are left, else the mower goes
  // home; pause: the pause where it cannot.
  void JobWithoutPlanner(CoreAccess core, const Reason& silent, const Reason& pause, bool retry);
  bool PieceBehind(const JobPiece& piece) const;
  // The piece of the cut the job is in; nullptr without a cut.
  const JobPiece* PieceOfCut() const;
  // The poses 0 to last of path as a transit from start on, the blade off (kSkippedPath).
  JobStep AlongWithoutBlade(const JobPath& path, size_t start, size_t last);
  // The path the last skip left, while the job stands at the start of the one after it, the mower within
  // approach_distance of the pose it got to on the path left, and poses of it are left; else nothing.
  const JobPath* SkippedPathHere(CoreFacts core) const;
  // Its next piece as the step of the job: the poses within kSkippedPathPiece m of the one the mower stands at, at
  // least the next one.
  JobStep SkippedPiece(CoreAccess core, const JobPath& path);
  // The blade got up to speed for a leg that mows; false while it spins up (a pause after mower_spinup_timeout).
  bool BladeReady(CoreAccess core, double now_s);
  // After a stand of kLongStand s a leg begins kDriveOnNotice s after DRIVE_ON_START (a sound for people near by), told
  // once until it drives, pauses or plans again.
  bool DriveOnTold(CoreAccess core, double now_s);
  // Watch sensors that are armed and set up: a path backwards of the plan goes only while they see. A mower without
  // them goes blind, the blade off (G89).
  bool BackwardsWatched(CoreFacts core) const;
  // Whether the blade stands before a path backwards of the plan, backing out or getting free backwards; one that does
  // not within kTurnBackWait s pauses.
  bool BackwardsBladeStands(CoreAccess core, double now_s);
  // A path backwards of the plan may begin: at once without watch sensors, else once they saw for kBackLook s, with
  // BACKWARDS_START when they begin to see (a sound for people near by; nothing waits for it); told once after
  // obstacle_watch_wait s without sight, then it waits on.
  bool BackwardsReady(CoreAccess core, double now_s);
  void TickTurnBack(CoreAccess core, double now_s);
  // Asks the planner to cut the rest of the plan by the circles kept now and the ones added (from a hold).
  JobStep CutStep(CoreAccess core, std::vector<AvoidCircle> added);
  // The question for that, from pose from of the current path on.
  JobStep AskCut(CoreFacts core, std::vector<AvoidCircle> added, size_t from);
  // The follow step from the foot of (x, y) on the stretch of its path after start_index: the first pose moves there,
  // or the step starts at the next pose when the foot lies within kBackDone of it; a foot before it changes nothing.
  static void StartAtFoot(JobStep* step, double x, double y);
  // The circles cannot be kept out of: they go with the cut, and objects in the way hold the mower again. With circles
  // of the bumper among them the job pauses for the user (NO_WAY_AROUND).
  void DropCut(CoreAccess core, const std::string& why);
  // The job onto the first piece of the cut not behind it; poses left out on the way make the next leg a detour. No
  // piece left: the rest of the area is left out.
  void FollowCut();
  // The pieces of an answer lie in the plan where the cut began, in order: else the answer counts as failed.
  bool PiecesFit(const std::vector<JobPiece>& pieces) const;
  // m of the plan from where the job stands that the pieces leave out.
  double LeftOut(const std::vector<JobPiece>& pieces) const;
  // The body of Pause.
  void Hold(CoreAccess core, int why, const Reason& reason);
  // The position was lost while mowing (on_path: along a path of the plan): counted by place (kLostPlace), it leaves
  // a piece out, leaves the piece retried unmowed or waits for the user; else, and then too, the pause for GPS.
  void LosePosition(CoreAccess core, const Reason& reason, bool on_path);
  // The piece ahead of the mower at here left out, to be retried: false where none is left, on a strip
  // or with kLeftOutMax open.
  bool LeaveOutHere(CoreAccess core, const JobPose& here);
  // The poses of the path from the one the job stands at to last left out for why, to be retried; here goes with it.
  void LeaveOutTo(CoreAccess core, int last, const JobPose& here, const Reason& why);
  // An approach ended for why: true where the job goes on another way, along the path the mower stands on or by the
  // next of the places tried instead (way_on_). False: it pauses for why, which then tells how many were tried.
  bool SeekWayOn(CoreAccess core, Reason* why);
  // A leg along the path of the job, or of the piece retried, begins at pose from.
  void BeginFollow(size_t from);
  FollowOf JobStandsOn() const;
  // The pose that leg got to, null without its path.
  const JobPose* FollowedPose() const;
  // Backed out of where the path got stuck: on from the pose the leg got to.
  void ResumeWhereStuck();
  // The body would come within the radius of a circle kept there: no planner cuts what the job drives by itself.
  bool KeptOut(CoreFacts core, const JobPose& pose) const;
  // The first pose of path from which the mower may drive along it to index, the blade off: after what the job left the
  // path for there (a circle kept, a piece left out that ends at index, the place it got stuck at).
  int AlongFrom(CoreFacts core, int path, int index) const;
  // way_on_ is for the pose of the path the job goes on at now. One for another place is dropped, or where the mower
  // was moved off the path on its way along it.
  bool WayOnFor(CoreFacts core, int path, int index);
  // The approach to the place in turn, or from there along the path with the blade off.
  JobStep WayOnStep();
  void OnWayOnReached(CoreAccess core);
  // The piece retried now is done: mowed (PIECE_MOWED) or left unmowed for why (PIECE_LEFT_OUT).
  void Retried(CoreAccess core, bool mowed, const Reason& why = Reason());
  // The next leg along the piece retried: an approach to where it goes on, the blade off, or the stretch up to the
  // next circle kept or its end; poses where the body would come within the radius of a circle kept are passed over.
  JobStep RetryStep(CoreAccess core, double now_s);
  // A path stuck (TIMEOUT, WHEELS_SLIPPING): the mower gets free to go on along it from there, while tries are left
  // at that place. False: it pauses for why, which then tells the tries made.
  bool BackOut(CoreAccess core, Reason* why);
  // Once the pose settled the question for the ways to get unstuck (kStuckWays); with the way back the leg backwards,
  // once the watch sensors see or obstacle_watch_wait s after it first waited for them; none while it waits or once
  // the mower is back that far.
  JobStep BackStep(CoreAccess core, double now_s);
  // A way the follower ended with OUTSIDE: true when a leg to get free is due; else why tells escape_result.
  bool GetFree(CoreAccess core, Reason* why);
  JobStep WayOutStep(CoreAccess core, double now_s);
  void OnWayOutEnded(CoreAccess core, LegEnd end, const Reason& reason);
  void Freed(CoreAccess core);
  void OnBackEnded(CoreAccess core, LegEnd end, const Reason& reason);
  // Another list of areas, or a restart, begins a new job.
  bool BeginsNewJob(const StartRequest& request) const;

  MowingJob job_;
  // The start accepted last, until mowing begins.
  StartRequest start_request_;
  std::string session_id_;
  // The job of the trip out and home; the id a job begun by it takes.
  std::string trip_job_id_;
  std::string new_job_id_;
  int pause_ = 0;
  // The reason each kind of pause came with, by its bit.
  std::array<Reason, 5> pause_reasons_;
  Leg leg_ = Leg::kNone;
  bool stopping_ = false;
  bool approached_ = false;
  bool blade_carry_ = false;
  // An approach within the area found no way there: the next one goes over the drivable areas, the blade off.
  bool carry_refused_ = false;
  // The way of the approach or detour was asked for within the area; it stays so when the blade went off meanwhile
  // (OnWayLate).
  bool way_in_area_ = false;
  // Questions of the job in a row the planner gave no answer for.
  int planner_silent_ = 0;
  bool skip_path_ = false;
  bool skip_area_ = false;
  // Where the job stood when a skip left a path that was not the last of its plan; index follows the mower along it.
  std::optional<JobProgress> skipped_;
  // The planner found no way from there to the next path: a piece of the path left is the next step.
  bool drive_on_ = false;
  // No way led to the pose index of path the job goes on at (or the piece retried does): the places tried instead,
  // the one in turn first, and why. along: the mower drives along the path from there to index and got to this pose.
  struct WayOn {
    // left_to: once reached, the poses of the path from index to this one are left out; without it the mower drives
    // along the path to index.
    struct Place {
      int path = 0;
      int index = 0;
      std::optional<int> left_to;
    };
    Place at;
    std::string fingerprint;
    std::vector<Place> places;
    size_t tried = 0;
    std::optional<int> along;
    Reason why;
  };
  std::optional<WayOn> way_on_;
  std::string announced_area_;
  std::optional<double> spinup_since_;
  std::optional<double> stands_since_;
  std::optional<JobPose> stands_at_;
  std::optional<double> drive_on_told_;
  std::optional<double> gps_good_since_;
  // Where the position was lost first and how often there since (kLostPlace).
  std::optional<JobPose> lost_at_;
  int lost_times_ = 0;
  // The last pose of the stretch of the piece retried the follower drives now.
  size_t retry_to_ = 0;
  // The pose of its path a leg along it began at and the one it got to: that one decides the blade, the job may stand
  // farther on (StandsOn).
  size_t follow_from_ = 0;
  size_t followed_ = 0;
  // The pose the follower was given to start at: follow_from_ or the one after it (StartAtFoot).
  size_t follow_start_ = 0;
  std::optional<FollowOf> follow_of_;
  // Path and pose where a leg along the path could not even begin (OUTSIDE): no way on from the same pose again.
  std::optional<std::pair<int, int>> no_start_;
  // obstacle_mode avoid: the pieces of the plan left to mow while the mower keeps out of the circles, in order (none:
  // the plan as it is); the circles the cut on its way adds and the area and plan it is for; the circles changed or a
  // plan came while there are some (the plan is cut anew before the next leg); poses were left out (the next leg drives
  // to the piece within the area, the blade on, or without a way there over the drivable areas, the blade off);
  // answers of SEARCH_LIMIT in a row.
  std::optional<std::vector<JobPiece>> cut_;
  std::vector<AvoidCircle> cutting_added_;
  JobProgress cutting_at_;
  bool recut_ = false;
  bool detour_ = false;
  // The detour goes with the blade off: no way within the area with it on, or the way took long to plan.
  bool detour_blade_off_ = false;
  int cut_retries_ = 0;
  // The cut on its way is for the rest of the plan while the mower drives on.
  bool cutting_ahead_ = false;
  // The logic cut the plan itself by the objects it goes around: the planner's cut is due while the mower drives on.
  bool cut_open_ = false;
  // The last pose of its path the follower was given.
  size_t follow_to_ = 0;
  // The way around objects ahead asked for: for which leg, the circles it keeps out of besides the ones kept
  // (none: from one piece of the cut to the next), the poses it goes from and to, and its poses once it came.
  struct AheadWay {
    int id = 0;
    FollowOf of;
    std::vector<AvoidCircle> added;
    size_t leave = 0;
    size_t join = 0;
    std::vector<JobPose> way;
  };
  std::optional<AheadWay> ahead_;
  int ahead_id_ = 0;
  std::optional<double> ahead_asked_at_;
  std::optional<double> ahead_taken_at_;
  // Where no way was found, and the path on which the follower did not take one.
  std::vector<Point2> ahead_refused_;
  int ahead_off_ = -1;
  // The follower has a path with such a way in it: from leave to join, until the mower is behind the objects.
  struct Around {
    size_t leave = 0;
    size_t join = 0;
  };
  std::optional<Around> around_;
  // The hold for obstacles began on a lane or a detour (within the area): only there the mower drives around. A detour
  // without a way leaves the objects to the hold until it ends.
  bool hold_on_lane_ = false;
  bool avoid_failed_ = false;
  // The map changed since the plan was made while the plan stayed (out of MOWING): until the next plan.
  bool plan_outdated_ = false;
  // Getting free of where a path got stuck: why the path stuck, since when the pose settles (kBackSettle), where the
  // follower was asked for the ways from (once it has), where the leg backwards ends (laid once the way back came),
  // since when it waits for the watch sensors and whether it told that it went without them. The tries at the place a
  // path stuck last (its path in the plan and where the mower stood).
  struct Back {
    Reason why;
    std::optional<double> since;
    std::optional<JobPose> from;
    std::optional<JobPose> to;
    std::optional<double> watch_since;
    bool told = false;
  };
  std::optional<Back> back_;
  // A path backwards of the plan waits for the blade to stand (since when), then for the watch sensors: since when they
  // see, since when it waits, whether it told that it does, whether this begin was announced (BACKWARDS_START).
  std::optional<double> plan_back_blade_;
  std::optional<double> plan_back_seen_;
  std::optional<double> plan_back_wait_;
  bool plan_back_told_ = false;
  bool plan_back_announced_ = false;
  // The follower goes straight back to the place of a turn that slid, or waits to: since when the logic knows, whether
  // the watch behind the mower is settled. Afterwards the blade gets up to speed before the path goes on.
  struct TurnBack {
    std::optional<double> since;
    bool watched = false;
  };
  std::optional<TurnBack> turn_back_;
  bool turn_respin_ = false;
  // OnMowingPose: too far outside, back inside again but the blade still runs down, and the blade getting up to speed.
  bool outside_ = false;
  bool back_inside_ = false;
  bool edge_respin_ = false;
  std::optional<double> edge_since_;
  bool turn_waits_ = false;
  // Getting free of a place where the follower refused the turn at the start of a way (OUTSIDE with its ways), or on
  // an arc ahead of where a path got stuck (stuck): the poses of the way out, whether it goes back, the reason of the
  // way, since when it waits for the watch sensors; the tries at the place so far.
  struct WayOut {
    std::vector<DockPose> poses;
    bool back = false;
    Reason why;
    std::optional<double> watch_since;
    bool stuck = false;
  };
  std::optional<WayOut> way_out_;
  // Off a stuck path on an arc ahead: the next leg is an approach back to it, the blade off, until one ends there.
  bool rejoin_ = false;
  std::optional<EscapeTries> escape_tries_;
  // Backing out ended, or no way led to where the job stands while the mower stood on its path: there the path goes on
  // from beside the mower (StartAtFoot), from the pose from, that of the job or one before it.
  struct Resume {
    JobProgress at;
    int from = 0;
  };
  std::optional<Resume> resume_;
  int stuck_tries_ = 0;
  int stuck_path_ = -1;
  std::optional<JobPose> stuck_at_;
  // Why the next skip of an area is made: MANUAL by the app, SCHEDULE for a pause of the schedule.
  Reason skip_why_;
  double last_checkpoint_s_ = 0;
  // The client of a skip that waits for the leg to stop, for its events.
  std::string skip_client_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_MOWING_PART_H
