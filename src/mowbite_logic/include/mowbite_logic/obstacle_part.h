#ifndef MOWBITE_LOGIC_OBSTACLE_PART_H
#define MOWBITE_LOGIC_OBSTACLE_PART_H

#include <cstdint>
#include <deque>
#include <optional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/area_recorder.h"
#include "mowbite_logic/reasons.h"

namespace mowbite_logic {

// One track of obstacles/status as the logic weighs it.
struct ObstacleTrackSample {
  uint32_t id = 0;
  // PERSON, ANIMAL, OBJECT or UNKNOWN.
  std::string kind;
  bool confirmed = false;
  // Its place lies in the view of a sensor with sight now.
  bool in_view = false;
  // Its edge from the nose of the mower along the heading (m).
  double ahead = 0.0;
  // ZONE_* of ObstacleTrack.msg: 0 none, 1 slow, 2 stop.
  int zone = 0;
  // Its middle in the map frame, its radius and 1 sigma of its place (m).
  double x = 0.0;
  double y = 0.0;
  double radius = 0.0;
  double sigma = 0.0;
  // As ahead and zone, for driving backwards: its edge from the back of the mower against the heading (m).
  double behind = 0.0;
  int zone_behind = 0;
};

// obstacles/status: whether every sensor sees, and the tracks. A status with a track that holds a number that is not
// finite counts as one without sight, and such a track is never driven around.
struct ObstacleSample {
  bool sight = true;
  std::vector<ObstacleTrackSample> tracks;
  // Whether every watch sensor sees (true without one), else why not and which.
  bool watch_sight = true;
  std::string watch_reason{};
  std::string watch_source{};
  // slow of ObstacleStatus.msg: also a person or animal without a place.
  bool slow = false;
  // Without sight only for want of a pose: the sensors run.
  bool no_pose = false;
};

// The sensors ahead without sight this long (s) while obstacles hold the mower: it drives slow (DriveGate slow, the
// speed_slow of the follower) until they see again for kBlindClear s.
constexpr double kBlindSlowAfter = 10.0;
constexpr double kBlindClear = 3.0;

struct ObstacleConfig {
  // s the stop zone has to be seen free before the mower goes on; near_wait when a thing in it came nearer to the nose
  // than near_ahead (m), where the sensor sees only what stands higher.
  double free_wait = 10.0;
  double near_wait = 30.0;
  double near_ahead = 0.5;
  // An obstacles/status older than this (s) counts as one without sight: it starts no hold and frees none. With
  // obstacle_mode show or more one older than stale + missing_after counts as missing (OBSTACLE_STATUS_MISSING).
  double stale = 1.0;
  double missing_after = 2.0;
  // obstacle_mode avoid: objects alone that held the mower avoid_wait s and moved no more than avoid_still (m) since
  // become circles kept out of: their radius, avoid_sigma times their spread and avoid_clearance between them and the
  // body on the way around; lanes that pass them straight keep avoid_pass_clearance from their radius, the spread
  // within it. A circle goes once its track ends in view (seen free), after avoid_keep s or with the job.
  double avoid_wait = 3.0;
  double avoid_still = 0.2;
  double avoid_sigma = 2.0;
  double avoid_clearance = 0.30;
  double avoid_pass_clearance = 0.10;
  double avoid_keep = 1800.0;
  // m/s at most on the way around them, with the blade on.
  double avoid_speed = 0.3;
  // s docking waits for the watch sensors to see before a leg backwards, from when it first asked them; then it drives
  // without them and tells so (REVERSING_WITHOUT_SIGHT).
  double watch_wait = 5.0;
  // A hit of the bumper while the mower drove forwards by itself, with any obstacle_mode: a circle ahead of the nose
  // as wide as the body, bump_gap (m) beyond where the body reaches when it turns on the spot, so that the mower can
  // turn away from it: the planner checks that turn with its spin_margin (0.05 m), the rest is for the noise of the
  // position. Forwards: the last bump_travel m of its trail lie within bump_angle (rad) of its heading. The
  // circle is made bump_settle s after the hit from where the mower stands then, if that is no farther than bump_drift
  // (m) from where it was hit.
  double bump_gap = 0.08;
  double bump_travel = 0.10;
  double bump_angle = 0.44;
  double bump_settle = 1.0;
  double bump_drift = 0.10;
};

// A circle the mower keeps out of, in the map frame: around an object a sensor saw (obstacle_mode avoid) or ahead of
// where the bumper hit.
struct AvoidCircle {
  // The track it was made for (its entry in the list), 0 for one of the bumper; and the track that lies in it now: 0
  // once that ended out of view.
  uint32_t track_id = 0;
  uint32_t follows = 0;
  double x = 0.0;
  double y = 0.0;
  // m, the thing with its spread and the clearance on the way around, and with the one of a lane passing it.
  double r = 0.0;
  double pass_r = 0.0;
  // s, when it was made.
  double since = 0.0;
  // Made from what the sensors saw far off; the way taken goes around it. For ObstaclePart alone (Covers).
  bool ahead = false;
  bool way = false;
};

// m the circles of a question for a way ahead are wider: the place and size of an object settle as the mower gets
// nearer.
inline constexpr double kAheadSpare = 0.10;

// The polygon around a circle of radius r (pass_r for the inner one): corners outside it, its edges touching it.
inline constexpr int kKeepOutCorners = 24;
Ring KeepOutRing(const AvoidCircle& circle, bool inner = false);

// keep_out/json for the map of the app: {"circles": [{x, y, r, source, since}]} in the map frame (m), r the circle the
// mower keeps out of; source bumper, or vision with the track_id of its entry in vision.obstacles.list; since in unix
// s, wall_offset being the s from the clock of the circles to the wall clock.
json KeepOutMessage(const std::vector<AvoidCircle>& circles, double wall_offset);

// A confirmed object no circle holds yet, as a way around it is planned while the mower drives: the circle it would
// get, and the s sensors saw it stand there on end (0 while none sees it).
struct ObjectAhead {
  AvoidCircle circle;
  double stood = 0.0;
};

// What the mower did about a track, for its entry in vision.obstacles.list.
struct ObstacleNote {
  uint32_t track_id = 0;
  // slowed, would_stop, stopped, avoided.
  std::string action;
  // avoided: the circle (0 once it is gone), the m of the job left unmowed for it, the area.
  double keep_out_r = 0.0;
  double left_out = 0.0;
  std::string area_id;
  std::string area_name;
};

// The hold for obstacles (FP30 stop): with obstacle_mode stop on a platform proven for it, the mower stands while a
// confirmed track lies in the stop zone of the way it drives (SetMotion), and goes on once that zone is seen free for free_wait (near_wait after a thing
// right at the nose). A place out of view or without sight is never free; a status that stops coming starts nothing.
// obstacle_mode show only notes where the mower would have stopped. The core applies the hold to MOWING, to the legs
// of DOCKING (DockingPart::ObstacleLeg) and to a start of mowing (WaiveForStart, StartProblem), as undocking does not
// wait for it. With obstacle_mode avoid, objects alone that hold the mower and stand become
// circles to drive around (AvoidDue, Avoid); a confirmed object inside a circle holds the mower no more, a person or
// animal there still does.
// The bumper leaves circles of its own (OnBump, TakeBumped), whatever the mode: they stay until DropBumped, no track
// and no time ends them, as the bumper found what no sensor stopped for.
class ObstaclePart {
 public:
  explicit ObstaclePart(const ObstacleConfig& config = {}) : config_(config) {}

  // obstacle_mode and the highest mode of the platform; below avoid the circles go.
  void SetMode(int setting, int mode_max);
  int mode() const;
  bool Armed() const {
    return mode() >= 2;
  }
  // A status of mowbite_obstacles; driving: the mower drives by itself now (a leg of the job or of docking in the map),
  // for the notes.
  void OnStatus(const ObstacleSample& sample, double now_s, bool driving);
  // A status older than stale frees nothing.
  void Tick(double now_s);
  // Whether Tick at now_s would find the status stale that is fresh until then.
  bool GoesStale(double now_s) const {
    return fresh_ && last_at_ && now_s - *last_at_ > config_.stale;
  }
  // The first of obstacle_watch_sources of hw/capabilities, empty without one: the sensors that look only while asked.
  void SetWatch(const std::string& source) {
    if (source != watch_) watch_missing_ = false;
    watch_ = source;
  }
  const std::string& watch() const {
    return watch_;
  }
  // The watch sensors see, by a status that is not stale; else why not and which.
  bool WatchSees() const {
    return fresh_ && last_.watch_sight;
  }
  std::string WatchReason() const;
  std::string WatchSource() const;
  // The watch sensors belong to the mower and are armed: a way backwards goes only while they see. One that is not set
  // up is no sensor of this mower.
  bool Watches() const {
    return !watch().empty() && Armed() && WatchReason() != "NOT_SET_UP";
  }
  // They do not see yet: a way backwards waits for them.
  bool WatchAwaited() const {
    return Watches() && !WatchSees();
  }
  // rear_watch of RobotState.msg. Asked for only now and then, a sensor that said it is not set up stays so until it
  // sees or says why else it does not.
  const char* RearWatch() const {
    if (watch().empty() || watch_missing_) return "none";
    return Watches() ? "watching" : "off";
  }
  // The sensors ahead have seen for s, in statuses without a gap.
  bool SeesFor(double s, double now_s) const {
    return fresh_ && seeing_since_ && now_s - *seeing_since_ >= s;
  }
  // The same for sensors that see or only lack the pose.
  bool RunsFor(double s, double now_s) const {
    return fresh_ && running_since_ && now_s - *running_since_ >= s;
  }
  // What the statuses told so far counts no more, as if none had come.
  void Forget();
  // Which way the mower drives, for the zone that holds it: behind its back while it drives backwards; living_only:
  // only persons and animals hold it. The next status counts with it.
  void SetMotion(bool reverse, bool living_only) {
    reverse_ = reverse;
    living_only_ = living_only;
  }
  // The mower goes the other way from here on, off the station or back onto it: what the last status told of that way
  // holds it, what held it on the way so far does not. Nothing changes where it goes on the same way.
  void TurnTo(bool reverse);
  // The last status came within stale.
  bool Fresh() const {
    return fresh_;
  }
  // The mower is to stand for an obstacle.
  bool Holding() const {
    return hold_;
  }
  // A person or animal lies ahead in the zone to go slow, or the sensors ahead are blind (BlindSlow); a stale status
  // keeps what the last one said.
  bool Slow() const {
    return Armed() && (slow_ || blind_);
  }
  // The sensors ahead did not see, or no status came, for kBlindSlowAfter s, and they have not seen kBlindClear s
  // since (why: OBSTACLE_SIGHT, OBSTACLE_STATUS_MISSING).
  bool BlindSlow() const {
    return Armed() && blind_;
  }
  // OBSTACLE with kind (the most of what held it: PERSON, ANIMAL, then OBJECT, UNKNOWN).
  Reason Why() const;
  // With obstacle_mode show or more: s since the last status, counted from the tick that first expected one; none
  // otherwise.
  std::optional<double> StatusAge(double now_s) const;
  bool StatusMissing(double now_s) const {
    const auto age = StatusAge(now_s);
    return age && *age > config_.stale + config_.missing_after;
  }
  // mowing.continue in a hold: the things that held it and lie out of view now count no more until a sensor sees them
  // again, and the hold ends. False, and nothing changes, while one of them is in view, or while the status is stale
  // and so tells nothing of where they are. A hold nothing holds any more ends with it also on a stale status: the
  // sensors failing holds the mower no more than it starts a hold. Without act only whether it would.
  bool Waive(bool act = true);
  // A start of mowing: of what holds the mower a person or animal counts, an object only if objects is set (the way out
  // of the station leads forwards; objects hold only ahead of the nose, and mowing holds for them as before).
  // mowing.start lets go what of that lies out of view, like Waive; false, and nothing changes, while one is in view
  // or the status with one of them is stale. Without act only whether it would.
  bool WaiveForStart(bool objects, bool act = true);
  // OBSTACLE while such a thing holds the mower, else empty: a run of the schedule waives nothing.
  Reason StartProblem(bool objects) const;
  // WaiveForStart for a start the user asked for: empty when it may go, else OBSTACLE.
  Reason LetGoForStart(bool objects, bool act = true);
  std::vector<ObstacleNote> TakeNotes();

  // In a hold of objects alone that stood avoid_wait s and was not refused: the circles to keep out of around them;
  // else none.
  std::vector<AvoidCircle> AvoidDue(double now_s) const;
  // Whether circles AvoidDue gave earlier are due still as they were, at the time of the last status: the same
  // objects alone, each no farther than avoid_still from the middle of its circle.
  bool StillDue(const std::vector<AvoidCircle>& circles) const;
  // The objects no circle holds yet, for a way around them planned while the mower drives. Nothing while the mower
  // holds, a sensor ahead does not see, the status is stale, a person or animal is near (slow), or any track is
  // something else than an object or cannot be read: then only the hold decides.
  std::optional<std::vector<ObjectAhead>> ObjectsAhead() const;
  const ObstacleConfig& config() const {
    return config_;
  }
  // The circles are driven around: the hold ends, they count until they go.
  // One made ahead before around the same thing goes.
  void Avoid(const std::vector<AvoidCircle>& circles);
  // The circles as they are once Avoid took added.
  std::vector<AvoidCircle> CirclesWith(const std::vector<AvoidCircle>& added) const;
  // Whether a way around circles is taken, and whether the mower is on one. Without one no circle has a way.
  void SetOnWay(bool taken, bool on_way) {
    on_way_ = on_way;
    if (taken) return;
    for (AvoidCircle& circle : circles_) circle.way = false;
  }
  // No way around them: this hold waits like one of obstacle_mode stop.
  void AvoidRefused() {
    avoid_refused_ = true;
  }
  const std::vector<AvoidCircle>& circles() const {
    return circles_;
  }
  // Whether circles came or went since the last call.
  bool TakeCirclesChanged() {
    return std::exchange(circles_changed_, false);
  }
  // No way with them: all circles go.
  void ClearCircles();
  // The session of mowing ended: the circles of the sensors go, the ones of the bumper stay.
  void ClearSeen();

  // The body for the circles of the bumper: m it reaches from base_link when it turns on the spot, and its width.
  void SetReach(double reach) {
    reach_ = reach;
  }
  void SetWidth(double width) {
    width_ = width;
  }
  double width() const {
    return width_;
  }
  double reach() const {
    return reach_;
  }
  // A pose of the mower with a good position and heading, for the direction it travels in; TrailLost without one or
  // after a jump of the position.
  void OnGoodPose(double x, double y, double heading);
  void TrailLost();
  // The bumper hit while the mower drove by itself in the map. False, and no circle comes: no good pose, the body not
  // known, or the mower did not travel forwards (turning on the spot, backwards, the trail shorter than bump_travel).
  bool OnBump(double now_s);
  // The circle of a hit bump_settle s after it, once: it counts from here on. At most kBumpMax of them, the oldest
  // goes.
  std::optional<AvoidCircle> TakeBumped(double now_s);
  bool HasBumped() const;
  // The circles of the bumper go, and a hit without its circle yet: whether there was one.
  bool DropBumped();
  static constexpr size_t kBumpMax = 8;

 private:
  // The tracks that hold the mower: confirmed in the stop zone, unless waived and out of view.
  std::vector<const ObstacleTrackSample*> Holders(const ObstacleSample& sample) const;
  // The holders a start counts (WaiveForStart).
  std::vector<const ObstacleTrackSample*> StartHolders(bool objects) const;
  void Note(uint32_t id, const std::string& action);
  // Takes the last status into seen_.
  void SeeStanding(bool after_gap, double now_s);
  AvoidCircle CircleFor(const ObstacleTrackSample& track, double now_s) const;
  // A confirmed object inside a circle, with avoid_still to spare: the circle is of it.
  bool Belongs(const ObstacleTrackSample& track, const AvoidCircle& circle) const;
  // It also lies where the mower keeps off it by the circle: it does not hold the mower. One made ahead has less to
  // spare.
  bool Covers(const ObstacleTrackSample& track, const AvoidCircle& circle) const;
  const AvoidCircle* CircleOf(const ObstacleTrackSample& track) const;
  void DropCircle(size_t index);
  void EndHold();
  struct Stand {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
  };
  // Whether the trail shows travel along the heading of here_.
  bool TravelsForwards() const;

  ObstacleConfig config_;
  std::string watch_;
  bool watch_missing_ = false;
  bool reverse_ = false;
  bool living_only_ = false;
  int setting_ = 0;
  int mode_max_ = 0;
  ObstacleSample last_;
  std::optional<double> last_at_;
  bool fresh_ = false;
  // The first tick with obstacle_mode show or more since it was off.
  std::optional<double> expected_since_;
  bool slow_ = false;
  // Since when the sensors ahead do not see, since when they see again, and whether that makes the mower slow.
  std::optional<double> blind_since_;
  std::optional<double> seeing_since_;
  // Since when they run (RunsFor).
  std::optional<double> running_since_;
  bool blind_ = false;
  bool hold_ = false;
  // The worst kind that held it, and whether a thing came within near_ahead, in this hold.
  std::string kind_;
  bool near_ = false;
  // Since when the zone is seen free in this hold.
  std::optional<double> free_since_;
  std::set<uint32_t> waived_;
  bool on_way_ = false;
  // Where the things of this hold stand and since when, whether driving around them was refused.
  struct Standing {
    double x = 0.0;
    double y = 0.0;
    double since = 0.0;
  };
  std::map<uint32_t, Standing> standing_;
  // The same for every confirmed object a sensor sees, held or not, in statuses with sight and without a gap; the
  // time counts for a hold that begins with it.
  std::map<uint32_t, Standing> seen_;
  bool avoid_refused_ = false;
  std::vector<AvoidCircle> circles_;
  bool circles_changed_ = false;
  double reach_ = 0.0;
  double width_ = 0.0;
  // Where the mower is, and places it passed before, kTrailStep apart, the latest last.
  std::optional<Stand> here_;
  std::deque<Stand> trail_;
  // The hit that waits for its circle: where and when.
  struct Hit {
    Stand at;
    double time = 0.0;
  };
  std::optional<Hit> hit_;
  // Tracks already noted, by action.
  std::set<std::pair<uint32_t, std::string>> noted_;
  std::vector<ObstacleNote> notes_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_OBSTACLE_PART_H
