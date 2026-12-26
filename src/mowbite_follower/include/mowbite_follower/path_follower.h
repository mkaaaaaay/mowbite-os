#ifndef MOWBITE_FOLLOWER_PATH_FOLLOWER_H
#define MOWBITE_FOLLOWER_PATH_FOLLOWER_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_follower/path.h"
#include "mowbite_follower/speed_plan.h"
#include "mowbite_follower/steering.h"

namespace mowbite_follower {

struct FollowerConfig {
  SpeedLimits speed;
  SteeringConfig steering;
  // rad/s at most for every command.
  double max_angular = 0.3;
  // rad/s at least when turning on the spot, above the dead band of the wheels, and within how many rad of the
  // target such a turn ends.
  double min_turn_rate = 0.28;
  double turn_tolerance = 2.0 * M_PI / 180.0;
  // rad/s at most when turning on the spot, 0 for max_angular.
  double spot_max_angular = 0;
  // rad/s² a turn on the spot slows down with before its target, from sqrt(2 * turn_deceleration * error); 0 for
  // heading_gain * error.
  double turn_deceleration = 0;
  // A turn on the spot that the heading follows slower than commanded (slipping wheels) gets turn_feedback times the
  // missing rate on top, at most turn_feedback_max rad/s and never above the limit of such turns; 0: none.
  double turn_feedback = 0;
  double turn_feedback_max = 0;
  // A turn on the spot holds the place it began at, since wheels that slip unevenly move base_link along its
  // heading: the mower drives turn_hold_gain (1/s) times what base_link is off that place along its heading beyond
  // turn_hold_deadband m, plus the sum of that offset over the turn at turn_hold_gain squared / 4, as far as the
  // slower wheel keeps wheel_min_speed m/s on a track of wheel_distance m (hw/capabilities). Gain or track 0: no
  // such drive.
  double turn_hold_gain = 0;
  double turn_hold_deadband = 0.02;
  double wheel_min_speed = 0;
  double wheel_distance = 0;
  // The user 04.12.: a turn on the spot whose base_link slides more than turn_slide_limit m from the place it began at
  // stops, drives straight along its heading back to the point nearest to that place and turns again there at
  // turn_retry_rate times its rate (never below min_turn_rate), up to turn_slide_retries times in a row; a start turn
  // that may not turn where the mower is drives back to the start of the path the same way first, once. 0: neither,
  // the guard ends the path with TURN_SLIDE.
  double turn_slide_limit = 0;
  int turn_slide_retries = 0;
  double turn_retry_rate = 0.5;
  // m from the start pose at most when the path begins.
  double max_start_distance = 1.0;
  // m from the last pose at most when the mower got there.
  double goal_tolerance = 0.1;
  // rad the direction of travel turns by at a corner, which the mower takes by turning on the spot.
  double corner_angle = 15.0 * M_PI / 180.0;
  // m: arcs tighter than this are taken as corners too, since the inner wheel would stand in its dead band.
  double min_arc_radius = 0.3;
  // rad off the course at most to drive; further off it turns on the spot first.
  double max_drive_angle = 45.0 * M_PI / 180.0;
  // s a turn on the spot may take.
  double phase_timeout = 20.0;
  // s without 5 cm of progress along the path while it drives, when stall_time is 0.
  double progress_timeout = 10.0;

  // Per path, from the goal (FollowPath.action).
  double stall_time = 0;
  bool straight = false;
  bool reverse = false;
  double end_tolerance = 0;
};

// The speeds the follower drives at most under the driver's limits (hw/capabilities): what the planner plans with.
struct EffectiveSpeeds {
  double speed_fast = 0;
  double speed_slow = 0;
  double max_angular = 0;
};

// The follower's own values, each under max_linear or max_angular and under the driver's limit; a limit of the driver
// that is no number above 0 counts as none.
EffectiveSpeeds Effective(const FollowerConfig& config, double driver_max_linear, double driver_max_angular);
// The message for bridge/params: {"node":"<node>","params":{"speed_fast":…,"speed_slow":…,"max_angular":…}}.
std::string ParamsJson(const std::string& node, const EffectiveSpeeds& speeds);

enum class Phase {
  kIdle,
  kStartTurn,   // on the spot towards the path before driving
  kFollowing,
  kCornerTurn,  // on the spot at a corner, to the direction after it
  kRealign,     // on the spot after the heading got too far off the course
  kGoalTurn,    // on the spot at the end, to the heading of the last pose
  kReturn,      // straight back to the place a turn on the spot began at, then that turn again
  kDone,
  kFailed,
};

enum class Failure {
  kNone,
  kStart,    // the path cannot begin where the mower is
  kTimeout,  // stuck, no progress or a turn took too long
  kTurnRoom,  // a turn on the spot would take the body out of its room
  kTurnSlide,  // a turn on the spot slid off its place and cannot go back to it
  kWheelsSlipping,  // stuck as kTimeout, while the wheels drove at least kSlipTravel m by their odometry, or kSlipLoss
};

// m the wheels drive at least, by their odometry, while the mower stands or makes no progress, for that to count as
// wheels that slip rather than stand.
constexpr double kSlipTravel = 0.15;
// Wheels that drive kSlipLoss m more than the mower makes within their last kSlipWindow m slip: it is stuck, whatever
// the timeouts say. The lawn is spared, and GNSS that stays put takes the mower no further; GNSS that makes a quarter
// of the way or more looks like wheels that get free again, half or more like none that slip. On a lawn they lose up to
// 0.4 m on 10 m, and a mower that still makes more than half of the way goes on.
constexpr double kSlipWindow = 2.0;
constexpr double kSlipLoss = 1.0;

// What a turn on the spot did, by the commands, the wheels and the pose.
struct TurnRecord {
  Phase phase = Phase::kIdle;
  double seconds = 0;
  // rad commanded, reported by the wheels (NaN without their odometry) and turned by the heading.
  double commanded = 0;
  double wheels = 0;
  double turned = 0;
  // m base_link got from the place the turn began at, at most and at its end, and m driven to hold that place.
  double slide = 0;
  double end_slide = 0;
  double hold = 0;
};

// Drives a mower along a path of base_link poses: turns on the spot at the start, at corners and at the end, steers
// along the path in between at the speed of its speed plan. Without ROS; the follower node calls Step with every
// pose and sends what it returns.
class PathFollower {
 public:
  struct Command {
    double linear = 0;
    double angular = 0;
  };

  // Empty if the body may turn on the spot at the place of at from its heading by delta rad, else why not.
  using TurnRoom = std::function<std::string(const Pose2& at, double delta)>;
  // The ways to where that turn would be allowed (BodyRoom::Escapes), shortest first; empty for none.
  using Escape = std::function<std::vector<EscapeWay>(const Pose2& at, double delta)>;

  explicit PathFollower(const FollowerConfig& config) : config_(config) {}

  // Asked once at the start of every turn on the spot but those at corners of the path; without it no such check.
  void SetTurnRoom(TurnRoom turn_room) { turn_room_ = std::move(turn_room); }
  // Asked when the room refuses the turn at the start of the path: the way out of escape() for the logic.
  void SetEscape(Escape escape) { escape_ = std::move(escape); }

  // Empty if the path can be followed from start_index, else why not. pose_speeds: as SpeedPlan has them, empty or one
  // per pose.
  std::string Start(const std::vector<Pose2>& poses, const std::vector<Kind>& kinds, size_t start_index,
                    const std::vector<double>& pose_speeds = {});
  // The command for the pose of base_link, dt s after the last step; wheel_turn is the rad the wheels turned the
  // base by since then, by their odometry, NaN without. Without a fresh fix behind the pose the mower does not turn
  // on the spot: wheels that slip there move it unseen. It stands until the fix is back, at most phase_timeout, which
  // counts neither for the turn nor as a lack of progress. wheel_travel is the m the wheels drove the base either way
  // since the last step, NaN without their odometry.
  Command Step(const Pose2& pose, double dt, double wheel_turn = std::numeric_limits<double>::quiet_NaN(),
               bool fresh_fix = true, double wheel_travel = std::numeric_limits<double>::quiet_NaN());
  void Cancel();
  // The mower stood for the gate of the logic: it starts again from the floor of the speed plan, with its ramp.
  void Halted() { speed_ = 0; }
  // m/s the mower drives at along the path now.
  double speed() const { return speed_; }
  // After Start, taking over from a path the mower drives along at speed m/s: it goes on at that, not from the floor.
  void TakeOver(double speed) { speed_ = std::isfinite(speed) ? std::max(0.0, speed) : 0.0; }
  // m/s the mower drives at most (SlopeCap), braking onto it at the deceleration, infinite for no such cap; turns on
  // the spot keep their rate.
  void SetSpeedCap(double cap) { speed_cap_ = cap; }

  Phase phase() const { return phase_; }
  Failure failure_kind() const { return failure_kind_; }
  const std::string& failure() const { return failure_; }
  // After kTurnRoom at the start of the path: the ways to where the turn would go, shortest first; empty for none.
  const std::vector<EscapeWay>& escape() const { return escape_ways_; }
  // The pose the mower got to: a path started from here goes on where this one stopped.
  size_t index() const;
  // The mower came onto the path (a straight one from its start) and has not left it by finishing or failing.
  bool OnPath() const;
  // m beside the path, left positive.
  double CrossTrack(const Pose2& pose) const;
  // Before it came onto the path: m it is farther beside the path than when it began to follow it, else 0.
  double CrossBeyondStart(const Pose2& pose) const;
  // m to the nearest point of the whole path, its ends included.
  double OffPath(const Pose2& pose) const;
  // m the pose is from the place the turn on the spot going on began at, or from where the drive back to it ends; 0
  // outside of both.
  double TurnSlide(const Pose2& pose) const;
  // A slide beyond turn_slide_limit now is the follower's: it drives back to the place of the turn itself, and the
  // guard stops only kTurnSlideAllowance m further.
  bool ReturnsOnSlide() const;
  // It goes straight back to the place of a turn, on a path forwards.
  bool GoesBack() const { return phase_ == Phase::kReturn && return_side_ < 0 && !config_.reverse; }
  // s the mower has stood in a turn on the spot since the last fresh fix, 0 while it does not wait for one.
  double fix_gap() const { return fix_gap_; }
  // The drives back to the place of a turn since the path began, and why the last one.
  size_t returns() const { return returns_; }
  const std::string& return_reason() const { return return_reason_; }
  // The turns on the spot ended since the path began, and the last of them.
  size_t turns() const { return turns_; }
  const TurnRecord& last_turn() const { return last_turn_; }

 private:
  Projection Foot(const Pose2& pose) const;
  Pose2 Travel(const Pose2& pose) const;
  Command Fail(Failure kind, const std::string& message);
  // Turns on the spot towards target (rad, for the heading of travel); empty once within turn_tolerance.
  std::optional<Command> TurnTowards(double heading, double target);
  // Starts the drive straight back to target (the place of a turn on the spot) for the turn of phase, or fails with
  // kind when the body may not turn there by delta rad; why goes into the reason.
  Command BackTo(const Pose2& target, Phase phase, double delta, Failure kind, const std::string& why);
  // The command of the drive back.
  Command Return();
  // Takes what the mower did since the last step of the turn on the spot going on.
  void TrackTurn(double heading);
  // Ends the record of the turn going on.
  void EndTurn();
  // rad/s to add to a turn towards sign: what the heading stayed behind the commands so far.
  double TurnBoost(double sign) const;
  // m/s to hold the place of the turn while it turns at rate.
  double HoldSpeed(double rate);
  void Enter(Phase phase);
  Command Follow(const Pose2& pose, const Pose2& travel);
  Command FromTravel(double speed, double angular) const;
  // Fails the path if the mower stands while driven or makes no progress along it.
  bool CheckMoving(const Pose2& pose, const Projection& foot);
  // Adds what the wheels drove in this step to what they drove since the mower last moved.
  void CountWheels();
  // Fails the path if the wheels lost kSlipLoss m of their way; the mower drives towards course (rad).
  bool CheckSlip(double course);
  // Fails as stuck after seconds without moving: kWheelsSlipping if the wheels drove meanwhile, else kTimeout.
  bool Stuck(double seconds, const std::string& message);

  FollowerConfig config_;
  Path path_;
  SpeedPlan plan_;
  Phase phase_ = Phase::kIdle;
  Failure failure_kind_ = Failure::kNone;
  std::string failure_;
  bool begun_ = false;
  bool joined_ = false;
  // m beside the path at the first step with a pose.
  std::optional<double> start_cross_;
  size_t segment_ = 0;
  size_t stop_ = 0;
  // m along the path the foot point got to.
  double along_ = 0;
  double time_ = 0;
  double phase_start_ = 0;
  // s a turn on the spot has waited for a fresh fix, all in all and since the last one.
  double fix_wait_ = 0;
  double fix_gap_ = 0;
  // The turn on the spot going on was asked about its room.
  bool room_checked_ = false;
  TurnRoom turn_room_;
  Escape escape_;
  std::vector<EscapeWay> escape_ways_;
  double speed_ = 0;
  double speed_cap_ = std::numeric_limits<double>::infinity();
  double step_dt_ = 0;
  // Of this step: the pose, the turn of the wheels, a fresh fix behind the pose and the travel of the wheels.
  Pose2 at_;
  double wheel_turn_ = 0;
  bool fresh_fix_ = true;
  double wheel_travel_ = 0;
  // m the wheels drove by their odometry since the mower last moved; steps without it count none.
  double stuck_wheels_ = 0;
  // The pose of the last step of this drive, and what the wheels drove and the mower made in the last kSlipWindow m of
  // them, in pieces of kMoved m.
  std::optional<Pose2> driven_from_;
  struct Way {
    double wheels = 0;
    double made = 0;
  };
  std::deque<Way> ways_;
  // Of the turn on the spot going on: the place it began at, the heading of the last step, its command, the rad/s
  // the turn stayed behind the commands, smoothed, what holds its place, and its record.
  std::optional<Pose2> pivot_;
  std::optional<double> turn_heading_;
  Command turn_command_;
  double turn_missing_ = 0;
  double hold_sum_ = 0;
  TurnRecord turn_;
  TurnRecord last_turn_;
  size_t turns_ = 0;
  // The turn on the spot that slid or may not start: tries back to its place so far, where the drive back ends, the
  // turn to go on with there, the side of that end the drive back started on (1 ahead, -1 behind), and turns after a
  // slide go slower.
  int slide_tries_ = 0;
  bool start_returned_ = false;
  Pose2 return_target_;
  Phase return_phase_ = Phase::kIdle;
  double return_side_ = 0;
  bool slow_turn_ = false;
  size_t returns_ = 0;
  std::string return_reason_;
  std::optional<Pose2> still_at_;
  double still_since_ = 0;
  double progress_along_ = 0;
  double progress_since_ = 0;
};

}  // namespace mowbite_follower

#endif  // MOWBITE_FOLLOWER_PATH_FOLLOWER_H
