#ifndef MOWBITE_FOLLOWER_GUARD_H
#define MOWBITE_FOLLOWER_GUARD_H

#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_follower/path.h"

namespace mowbite_follower {

struct Point2 {
  double x = 0;
  double y = 0;
};

// Open or closed, either way.
using Ring = std::vector<Point2>;

bool InsideRing(const Ring& ring, double x, double y);
// m from the point to the edge of the ring.
double DistanceToRing(const Ring& ring, double x, double y);

// Where base_link may be: in one of the allowed areas or at most margin (m) outside of all of them, never in an
// obstacle or a hard obstacle, at most the line allowance (m) into an obstacle of the map, whose edge is the line of
// the mower's middle.
class Geofence {
 public:
  Geofence() = default;
  Geofence(std::vector<Ring> allowed, std::vector<Ring> obstacles, double margin, std::vector<Ring> lines = {},
           double line_allowance = 0);

  // Empty if the point may be there, else why not.
  std::string Check(double x, double y) const;
  // m the point is in the deepest obstacle of the map it is in, 0 outside of them.
  double LineDepth(double x, double y) const;
  void SetLineAllowance(double allowance) { line_allowance_ = allowance; }
  // The hard edges of the map: obstacles the body stays out of, and per allowed area from the first on whether the
  // body stays inside it (FollowPath hard_obstacles, hard_area_edges).
  void SetHard(std::vector<Ring> obstacles, std::vector<bool> area_edges);
  const std::vector<Ring>& hard() const { return hard_; }
  bool HardEdge(size_t allowed) const { return allowed < hard_edges_.size() && hard_edges_[allowed]; }
  // Why the areas cannot be a geofence, empty if they can.
  std::string Problem() const;
  const std::vector<Ring>& allowed() const { return allowed_; }
  const std::vector<Ring>& obstacles() const { return obstacles_; }
  const std::vector<Ring>& lines() const { return lines_; }
  double margin() const { return margin_; }

 private:
  std::vector<Ring> allowed_;
  std::vector<Ring> obstacles_;
  double margin_ = 0;
  std::vector<Ring> lines_;
  double line_allowance_ = 0;
  std::vector<Ring> hard_;
  std::vector<bool> hard_edges_;
};

// A line of the mower's middle prepared for the band: its edges, and per square of side reach those within reach of
// it.
struct LineBand {
  struct Edge {
    Point2 a, b;
    double heading, length;
  };
  LineBand(const Ring& line, double reach);
  // Whether a body (reach m round base_link at most) covers q with its middle somewhere on the line, either way round:
  // along each edge facing along it, and turning on the spot at each corner from the heading of one edge to the next
  // (the planner's space._driven).
  bool Covers(const Ring& body, const Point2& q) const;

  std::vector<Edge> edges;
  double reach = 0;
  double x0 = 0;
  double y0 = 0;
  int columns = 0;
  int rows = 0;
  std::vector<std::vector<int>> near;
};

// The pose metres along way from at.
Pose2 AlongWay(const Pose2& at, const EscapeWay& way);

// A way to get unstuck and m it is free for (BodyRoom::StuckWays).
struct FreeWay {
  EscapeWay way;
  double free = 0;
};

// The room of the body (base_link) for turns on the spot within a geofence. The rule of the planner (space._body_space,
// the user 05.12.): an obstacle of the map is a line of the mower's middle, the body may be where it was with its
// middle on that line either way round (its band); of one smaller than that band nothing is (less than kRestArea
// left), its line is its edge then, as with obstacles. The edge of an allowed area is such a line too: a turn may
// take the body over it within its band, unless it is hard. Hard obstacles count as obstacles. The band here is that
// of the body grown by tolerance, for the noise of the pose.
class BodyRoom {
 public:
  BodyRoom(Geofence fence, Ring body, double tolerance);
  // Empty if the body, turned on the spot at the place of at from its heading by delta rad, gets at most tolerance m
  // further out of the allowed areas beyond the band of their edges, into an obstacle and beyond the band of an
  // obstacle of the map than it is before the turn; else by how much more. Not for more than one thread at a time (it
  // keeps what it worked out).
  std::string Check(const Pose2& at, double delta) const;
  // m the body at pose is beyond the band of the obstacles of the map: how far its deepest such point is from their
  // lines, 0 within it.
  double BeyondBand(const Pose2& pose) const;
  // The ways to where the turn by delta that Check refuses at at, onto the heading it was to reach, is allowed:
  // straight ahead, an arc of kEscapeRadius ahead to the left and to the right, straight back. Along each the nearest
  // such place in steps of kEscapeStep up to max_m; shortest first, in that order when equal; empty for none. On the
  // way base_link stays in the allowed areas, out of the obstacles and no deeper in an obstacle of the map, and the
  // body gets no deeper out of the allowed areas, into an obstacle or beyond a band at any step.
  std::vector<EscapeWay> Escapes(const Pose2& at, double delta, double max_m) const;
  // Whether the body at pose is where a way may start, as the planner has it: no point of it beyond the band of an
  // obstacle of the map, more than tolerance m in one that is an edge itself, or out of the allowed areas beyond the
  // band of their edges (the body with its middle on the edge, as with the obstacles).
  bool InRoom(const Pose2& pose) const;
  // The ways for a body that is not InRoom at at to where it is: those of Escapes with the same rules on the way.
  // Empty for none, also for a body in room already.
  std::vector<EscapeWay> WaysIn(const Pose2& at, double max_m) const;
  // m from at along the direction of way (the sign of its metres, its curve) the steps of Ways keep to, up to max_m.
  double FreeLength(const Pose2& at, const EscapeWay& way, double max_m) const;
  // The ways to get unstuck stuck_m from at (the user 20.12.): straight back and an arc of kEscapeRadius ahead to the
  // left and to the right, those with stuck_m plus kStuckClearance free (FreeLength). Back first, then the arcs, the
  // freer first (left when equal); metres of each is stuck_m with its sign.
  std::vector<FreeWay> StuckWays(const Pose2& at, double stuck_m) const;
  // m the body at pose is beyond the hard edges: the deepest point of its outline in a hard obstacle, or out of the
  // allowed areas where the nearest of them, or the one the body reaches out of, has a hard edge; one the body reaches
  // over or through (a wall, a fence, a stone) by the least way that takes the body off it. 0 within. grow: of the body
  // with its edges moved out that far (m), so above 0 where the body is closer than that to a hard edge.
  double HardDepth(const Pose2& pose, double grow = 0.0) const;

 private:
  // The most the body gets out of the allowed areas, into an obstacle and beyond a band of an obstacle of the map;
  // past: out of the allowed areas where the band of their edges does not reach.
  struct Depth {
    double out = 0;
    double into = 0;
    double beyond = 0;
    double past = 0;
  };
  // Over the turn by delta from at, and at its start in at_start.
  Depth Measure(const Pose2& at, double delta, Depth* at_start) const;
  // The obstacles of the map within reach of (x, y) that have a band, and those that are edges themselves.
  void LinesInReach(double x, double y, std::vector<std::pair<const Ring*, const LineBand*>>* banded,
                    std::vector<const Ring*>* edges) const;
  // Whether the band of the edge of an allowed area within reach of q covers it.
  bool InAreaBand(const Point2& q) const;
  // The ways of Escapes to the nearest place along each where there holds.
  std::vector<EscapeWay> Ways(const Pose2& at, double max_m, const std::function<bool(const Pose2&)>& there) const;
  // Whether base_link crosses an edge of a hard obstacle on the straight line between the two.
  bool OverHard(const Pose2& from, const Pose2& to) const;
  // The fence for base_link on those ways: the allowed areas and hard obstacles, an obstacle of the map not deeper.
  Geofence BaseLinkFence() const;
  // m walked from at in the direction of way in steps of kEscapeStep up to max_m while the rules of Ways hold; stops
  // at the first place where there holds (*found), if given.
  double Walk(const Geofence& areas, const Pose2& at, const EscapeWay& way, double max_m,
              const std::function<bool(const Pose2&)>& there, bool* found) const;

  Geofence fence_;
  Ring body_;
  Ring grown_;
  double tolerance_ = 0;
  double radius_ = 0;
  double grown_radius_ = 0;
  // The points of the body checked against the bands, its edges and inside, in base_link; those of its edges alone.
  std::vector<Point2> samples_;
  std::vector<Point2> edge_;
  // Per obstacle of the map, worked out once it is in reach: 1 its band takes all of it, 0 not; the band of the grown
  // body.
  mutable std::vector<signed char> whole_;
  mutable std::vector<std::shared_ptr<const LineBand>> bands_;
  // Per allowed area, once it is in reach: the band of the grown body along its edge.
  mutable std::vector<std::shared_ptr<const LineBand>> area_bands_;
};

// m^2: an obstacle of the map with less than this beyond its band is an edge of itself (the planner's DRAWN).
constexpr double kRestArea = 1e-4;
// m between the places Escape tries, and what a depth may grow by on the way as noise of the measure.
constexpr double kEscapeStep = 0.05;
// m: the radius of the arcs Escapes tries, wider than the follower's min_arc_radius.
constexpr double kEscapeRadius = 0.5;
constexpr double kDepthNoise = 0.005;
// m the body may be out of its room where the planner still plans a way from (its START_DEPTH), and how much less
// the follower takes for in room (BodyRoom::InRoom with their difference as tolerance): where a way to get free ends
// the planner has to take the start, with the noise of the pose and the end of that way.
constexpr double kStartDepth = 0.05;
constexpr double kStartMargin = 0.02;
// m a way to get unstuck has to be free for beyond its length, as the maker keeps from things in the way; m each is
// measured up to at least, so that the freer arc is known.
constexpr double kStuckClearance = 0.3;
constexpr double kStuckLook = 1.0;

// The user 03.12.: a path whose first pose lies within tolerance (m) of the obstacles of the map may start with
// base_link deeper in one, up to max_escape m, and get out of it never deeper than it was plus noise m, until it is
// within tolerance again. Step gives the line allowance of the geofence for each step of the path from its first on.
class LineEscape {
 public:
  LineEscape() = default;
  LineEscape(double tolerance, double max_escape, double noise, bool way_out)
      : tolerance_(tolerance), max_escape_(max_escape), noise_(noise), way_out_(way_out) {}
  double Step(double depth);

 private:
  double tolerance_ = 0;
  double max_escape_ = 0;
  double noise_ = 0;
  bool way_out_ = false;
  bool first_ = true;
  // m base_link may still be in, 0 without such a start or once out.
  double escape_ = 0;
};

// The user 20.12. (mikey's idea 2): the body against the hard edges of the map while driving. A path ends once the body
// is more than tolerance m deeper beyond them (BodyRoom::HardDepth) for kHardEdgeHold s in a row than both the least
// it was since the path began (the deepest of kHardEdgeHold s, so that one pose that jumps sets nothing) and the path
// has it there (planned: where the planner let the body out, a start or goal beside the areas, a corridor).
constexpr double kHardEdgeHold = 0.3;
class HardEdgeWatch {
 public:
  HardEdgeWatch() = default;
  explicit HardEdgeWatch(double tolerance) : tolerance_(tolerance) {}
  // With the depth and the planned one at now (s): true once the path has to end.
  bool Step(double depth, double planned, double now);
  // m the body may be beyond the hard edges at the last step.
  double limit() const { return limit_; }

 private:
  double tolerance_ = 0;
  double least_ = std::numeric_limits<double>::infinity();
  double limit_ = std::numeric_limits<double>::infinity();
  // The depths of the last kHardEdgeHold s, and since when the body is beyond the limit.
  std::deque<std::pair<double, double>> recent_;
  std::optional<double> since_;
};

// m a turn on the spot may slide beyond max_turn_slide while the follower drives back to its place itself: one step
// of the slide and the noise of the pose.
constexpr double kTurnSlideAllowance = 0.05;

// Why the follower stops before the path is done. The numbers are the reasons of FollowPath.action.
enum class StopReason {
  kNone = 0,
  kCanceled = 1,
  kInvalid = 2,
  kNotAllowed = 3,
  kEmergency = 4,
  kPoseLost = 5,
  kPositionAccuracy = 6,
  kHeading = 7,
  kCrossTrack = 8,
  kOutside = 9,
  kTimeout = 10,
  kTurnSlide = 11,
};

struct GuardConfig {
  // s without a pose of the localization until the follower stops.
  double pose_timeout = 0.5;
  // s without hw/status.
  double hw_timeout = 1.0;
  // m, the shared max_position_accuracy.
  double max_position_accuracy = 0.1;
  // m from the path.
  double max_cross_track = 0.5;
  // m base_link may get from the place a turn on the spot began at; 0: no such limit.
  double max_turn_slide = 0;
};

// What the follower knows when it checks, ages in s.
struct GuardInput {
  // hw/capabilities has a safety measurement of the platform.
  bool safety_measured = false;
  // The driver's limits on hw/capabilities let the wheels move (both above 0).
  bool driver_moves = false;
  double hw_age = 1e9;
  bool emergency = true;
  double pose_age = 1e9;
  Pose2 pose;
  double position_accuracy = 999;
  bool heading_valid = false;
  double cross_track = 0;
  // Per path, from the goal (FollowPath.action): m base_link is from the nearest point of the path, and how far it
  // may be; 0: no such limit.
  double off_path = 0;
  double max_off_path = 0;
  // m base_link is from the place the turn on the spot going on began at, 0 outside of such a turn, and whether the
  // follower drives back to that place itself (max_turn_slide plus kTurnSlideAllowance then).
  double turn_slide = 0;
  bool turn_slide_returns = false;
};

struct GuardResult {
  StopReason reason = StopReason::kNone;
  std::string message;
};

// The checks before every command, in order of importance: the first that fails is the reason.
GuardResult CheckGuard(const GuardConfig& config, const GuardInput& in, const Geofence& fence);

// Whether a turn on the spot may start: the last fix is at most limit s old now, its age at the pose plus the age of
// the pose. A limit <= 0 is no such rule.
bool TurnFixFresh(double fix_age, double pose_age, double limit);

// logic/drive_gate for a path with gate: it moves only while the last gate said go and is at most timeout s old
// (age below 0: none came yet). A path without gate always may.
bool GateOpen(bool gate, double age, bool go, double timeout);
// The logic that sent a path with gate is gone: no gate for more than lost s, counted from the start of the path
// (waiting) while none came yet (age below 0). The path ends then instead of waiting without end.
bool GateLost(bool gate, double age, double waiting, double lost);
// ask_back of FollowPath: whether the path may move, asked in every step and once more with what the step decided.
class BackGate {
 public:
  // goes_back: the path goes straight back next. fresh, back, on: the last logic/drive_gate. Once it goes back the path
  // moves on back alone, afterwards on on alone.
  bool Open(bool goes_back, bool fresh, bool back, bool on);
  // It waits for the gate to go back, goes back, or waits to go on.
  bool asked() const { return asked_; }

 private:
  bool asked_ = false;
};
// The command at most max_linear fast forwards or backwards, scaled down whole so the curve stays.
void CapLinear(double max_linear, double* linear, double* angular);
// The same for the rate of turn, at most max_angular either way.
void CapAngular(double max_angular, double* linear, double* angular);

}  // namespace mowbite_follower

#endif  // MOWBITE_FOLLOWER_GUARD_H
