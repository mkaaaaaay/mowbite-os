#ifndef MOWBITE_SAFETY_SAFETY_FILTER_H
#define MOWBITE_SAFETY_SAFETY_FILTER_H

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_hold/restart.h"
#include "mowbite_hold/tilt_watch.h"
#include "mowbite_safety/region.h"

namespace mowbite_safety {

// Sources of drive commands, numbered like DriveCommand; kStop is the logic stopping the mower. The calibration drive
// moves autonomously like the follower, and forward only. kDock is the follower in the station frame, by the pose from
// the dock marker. kSetup is a step of the setup program, jacked up or on the ground, within the limits of its
// setup/motion. kAlign is the alignment drive of the logic, straight forwards while the heading is not known yet.
enum class Source : uint8_t {
  kStop = 0,
  kTeleop = 1,
  kFollower = 2,
  kCalibration = 3,
  kDock = 4,
  kSetup = 5,
  kAlign = 6
};

// The hard limits of a step of the setup program, whatever setup/motion says: m/s of the body and rad/s, with the
// mower jacked up and on the ground. On the ground it drives without pose and fence, like the remote control. A move
// of kSetup lasts kSetupMaxMove s at most: then it stops and moves again only after a zero or at the end of the step.
// A setup/motion older than kSetupMotionTimeout s lets nothing of kSetup pass.
constexpr double kSetupMaxLinear = 0.1;
constexpr double kSetupMaxAngular = 0.4;
constexpr double kSetupGroundMaxLinear = 0.3;
constexpr double kSetupGroundMaxAngular = 0.4;
constexpr double kSetupMaxMove = 10.0;
constexpr double kSetupMotionTimeout = 0.6;

// The alignment drive (G9: nothing watches behind the mower, and without a heading S2 cannot tell where ahead is):
// straight forwards only, at most kAlignMaxLinear m/s, with the body known and a pose of dock_max_position_accuracy
// (RTK fixed) at its start. Its first move takes the pose as its start, and only if the circle of the body radius +
// kAlignDistance + kAlignMargin around it lies inside one allowed area, or with the blade at rest one inactive area,
// and clear of every obstacle. A move lasts kAlignMaxMove s at most, too short to leave that circle with wheels that
// count 7 % short and the way to a stop, even where the position stands still or jumps under way; then it waits for a
// zero, and so it does after a new map. base_link farther than kAlignDistance + kAlignMargin from the start latches
// FENCE while the heading is not known. Under way every m between two fixes goes into an unknown direction and the
// accuracy grows by about 3 m per m: kAlignAccuracy lets a few fixes go missing. RTK float ends the drive. A zero of
// its own, a stop or another source that drives ends the start.
constexpr double kAlignMaxLinear = 0.2;
constexpr double kAlignDistance = 1.0;
constexpr double kAlignMargin = 0.2;
constexpr double kAlignMaxMove = 5.3;
constexpr double kAlignAccuracy = 0.5;

// m into an inactive area from which on the logic takes the mower for standing on it.
constexpr double kInactiveDepth = 0.1;

// The reason bits of hw/status the filter latches over hw/emergency.
constexpr uint32_t kReasonTilt = 1u << 13;
constexpr uint32_t kReasonFence = 1u << 14;
constexpr uint32_t kReasonHighLevel = 1u << 7;
using mowbite_hold::kReasonRemoteStop;
using mowbite_hold::kReasonUnexpectedRestart;

// robot_state of the logic comes once a second; older, the stop without a login does not know the job and latches.
constexpr double kLogicStateTimeout = 2.5;
// s from a stop at rest in which a job that begins was sent before it: the logic may still have had its start to read.
constexpr double kStopSettles = 1.0;

// Bounds of this filter of its own, beside those of the logic: max_position_accuracy never above this (m), and the
// mounting of the IMU taken only up to this from level (rad, 15 deg).
constexpr double kMaxPositionAccuracyCeiling = 0.3;
constexpr double kMaxImuMounting = 0.26;

// A mounting of the IMU from /mowbite_geometry this filter takes: numbers, each within kMaxImuMounting.
inline bool ImuMountingFits(double roll, double pitch) {
  return std::isfinite(roll) && std::isfinite(pitch) && std::abs(roll) <= kMaxImuMounting &&
         std::abs(pitch) <= kMaxImuMounting;
}

struct SafetyConfig {
  // TILT: the body more than tilt_limit degrees off the vertical for tilt_time s; a release needs it below
  // tilt_release. The values here are those of the tests, each platform sets its own.
  double tilt_limit = 31.0;
  double tilt_time = 1.0;
  double tilt_release = 26.0;
  // Nothing moves without an IMU sample for imu_timeout s or without hw/status for hw_timeout s.
  double imu_timeout = 0.5;
  double hw_timeout = 1.0;
  // Autonomous drives need a pose not older than pose_timeout s, max_position_accuracy m or better, with a heading;
  // drives in the station frame one from the dock marker of dock_max_position_accuracy m or better at the docked place,
  // dock_accuracy_per_m worse per m away from it: the direction of the marker errs some degrees (M3b), which moves the
  // pose sideways by that angle times the distance and less the nearer the station.
  double pose_timeout = 0.5;
  double max_position_accuracy = 0.1;
  double dock_max_position_accuracy = 0.03;
  double dock_accuracy_per_m = 0.09;
  // FENCE: an autonomous drive with base_link farther than fence_margin m outside of the allowed areas, or deeper than
  // obstacle_margin m in an obstacle. The follower stops at 0.5 m already, so this only acts when it does not.
  // A drive of the follower that begins on an inactive area, deeper than kInactiveDepth, may leave it with the blade at
  // rest, and so may one under way when the map changes: that area counts as allowed until base_link is off it and on
  // an allowed one. The blade commanded on ends that; while it only runs down the drive waits.
  // The planner leads ways up to 0.05 m into an obstacle: a smaller obstacle_margin needs a planner that fits first.
  double fence_margin = 0.6;
  double obstacle_margin = 0.1;
  // The zone of the docking station: the longest approach and undocking of params.set (2 m) and the corridor of the
  // logic (0.1 m) on its line, and the overshoot of docking behind it. Drives in the station frame stay in it, with
  // fence_margin as in the map.
  double station_ahead = 2.1;
  double station_behind = 0.15;
  double station_half_width = 0.1;
  // After an emergency, and for the others when a source starts to move, a source moves only after a zero or arm_quiet
  // s without commands of its own; the app sends teleop every 0.1 s while the joystick is held.
  double arm_quiet = 1.0;
  // A source keeps the drive for owner_timeout s after its last moving command, the cmd_vel timeout of the driver.
  double owner_timeout = 0.5;
  // m/s² and rad/s² a moving command of a source grows at most from the one of it that went out before; less, a
  // stop and the way to the other direction go out at once. 0 for no limit.
  double ramp_linear = 0;
  double ramp_angular = 0;
};

struct Twist2 {
  double linear = 0;
  double angular = 0;
};

// What to send on hw/cmd_vel for a command (a zero stops), nothing if empty; why a moving command did not pass.
struct Decision {
  std::optional<Twist2> out;
  std::string refusal;
  // The refusal is a second source while another one drives (G14).
  bool conflict = false;
};

// A latch for hw/emergency; again: sent before, hw/status does not show it yet.
struct LatchRequest {
  uint32_t bits = 0;
  std::string reason;
  bool again = false;
};

// A stop of mowbite/stop, which needs no login: REMOTE_STOP latches unless the mower is proven at rest.
struct StopDecision {
  // REMOTE_STOP latches or was latched already: answered once hw/status shows it.
  bool latch = false;
  // This stop latched it, nothing had it latched before: one event for each latch.
  bool first = false;
  // Why the mower is not proven at rest, empty at rest.
  std::string why;
};

struct Release {
  bool allowed = false;
  std::string message;
  // Why not: STILL_TILTED with the angle and the limit in degrees, or TILT_UNKNOWN with the seconds since the last
  // IMU sample (NaN without one).
  std::string code;
  double value = std::numeric_limits<double>::quiet_NaN();
  double limit = std::numeric_limits<double>::quiet_NaN();
};

// S2 between all sources of drive commands and the driver: one source at a time, armed after every emergency, a
// tilt limit for all of them, and for autonomous drives a recent accurate pose with a heading and the fence of the
// map; the alignment drive goes without a heading within its circle (kAlign*). Drives in the station frame (kDock) need neither map nor map pose: a recent accurate pose from the dock marker
// with a heading, the zone of the station in that frame, at most 0.17 m/s forwards. The follower reverses at most
// 0.12 m/s in either frame, the remote control too while the blade may turn. Time is passed in (monotonic s), nothing here talks to ROS.
class SafetyFilter {
 public:
  explicit SafetyFilter(const SafetyConfig& config);

  // hw/status: emergency is set while the driver blocks or has no telemetry; reason as it shows it.
  void OnHardware(bool emergency, uint32_t reason, double now);
  // hw/capabilities: the safety measurement of the platform and the limits of the driver.
  void OnCapabilities(bool safety_measured, double max_linear, double max_angular);
  // The angle of the body to the vertical (degrees) of an IMU sample.
  void OnTilt(double tilt_deg, double now);
  void OnPose(double x, double y, double accuracy, bool heading_valid, double now);
  // Whether the poses of OnPose rest on RTK float.
  void SetRtkFloat(bool rtk_float);
  // localization/dock_pose: base_link in the station frame (origin base_link of the docked mower, x the way in).
  void OnDockPose(double x, double y, double accuracy, bool heading_valid, double now);
  // map/json, and whether map/status says it fits the datum
  // and no part of it waits for map.frame.confirm.
  void SetMap(const std::string& map_json);
  void SetMapFits(bool fits);
  // Above kMaxPositionAccuracyCeiling counts as the ceiling; 0, below or no number is ignored.
  void SetMaxPositionAccuracy(double accuracy);
  // m from base_link to the farthest point of the body (robot.geometry); 0 or less: not known, kAlign does not pass.
  void SetBodyRadius(double radius);
  // setup/motion: a step of the setup program moves (active) within these limits; raised: the mower is jacked up.
  void OnSetupMotion(bool active, bool raised, double max_linear, double max_angular, double now);

  Decision OnCommand(Source source, double linear, double angular, double now);
  // A stop when an emergency began or the IMU went silent while the mower moves.
  std::optional<Twist2> Tick(double now);
  // Whether <data_dir>/restart-hold.json is there: when it appears, UNEXPECTED_RESTART latches like TILT and goes only
  // with a release; the logic removes the file before it asks for one.
  void OnRestartHold(bool present);
  // <data_dir>/safety_lock.json of the setup program (mowbite_hold::ReadSafetyLock): while closed, autonomous drives
  // and those in the station frame do not pass, whatever the date says. When a closed lock shows more failures than
  // the last closed one (none: 0 after an open lock at the start), HIGH_LEVEL latches like TILT; the first look at a
  // closed lock after the start only takes the count. An open lock or an unreadable file keeps the count, so closing
  // again with the same count (the summary of the setup program) latches nothing. A release does not open the lock.
  void OnSafetyLock(bool closed, bool unreadable, uint32_t failures);
  // The firmware hold (mowbite_hold/firmware.h): while closed no source moves the mower, the setup and the joystick
  // included, and one that does stops. No emergency and no latch: STOP and its release go on beside it.
  void OnFirmwareHold(bool closed);
  // The own latch for hw/emergency: once when it is new, again every second while hw/status does not show it.
  std::optional<LatchRequest> TakeLatchRequest(double now);
  // A release asked for by the logic: refused while tilted or without an IMU sample; else the own latch is gone, every
  // source has to arm again, and the node asks the driver.
  Release OnRelease(double now);
  // What became of the release the node asked the driver for: refused or without an answer (released false), the
  // latch OnRelease took comes back, so that the emergency stays whatever the driver shows.
  void OnReleaseAnswer(bool released, double now);

  // From the hw/status of OnHardware: its proof of rest (wheels_at_rest, blade_at_rest) and BladeMayTurn.
  void OnRest(bool wheels_at_rest, bool blade_at_rest, bool blade_may_turn, double now);
  // From the same hw/status: the blade is commanded on.
  void OnBlade(bool on);
  // robot_state of the logic: idle is IDLE without a sub state and without a start on its way, no job that may move
  // the mower or the blade. A job that begins within kStopSettles after a stop at rest latches: it was under way.
  void OnLogicState(bool idle, double now);
  // The stop without a login (G51, N1): at rest only with a recent hw/status that proves wheels and blade at rest, the
  // blade not commanded, a recent robot_state of an idle logic, no source driving and no step of the setup program;
  // anything else or unknown latches REMOTE_STOP. A release goes the usual way only.
  StopDecision OnStop(double now);
  // A recent hw/status shows REMOTE_STOP latched.
  bool RemoteStopShown(double now) const;

  uint32_t Latched() const;
  bool LockClosed() const;
  // NaN without a recent IMU sample.
  double TiltDeg(double now) const;
  // m base_link lies outside of the allowed areas (0 inside), NaN without a map that fits or a recent pose.
  double FenceDistance(double now) const;
  bool AutonomousOk(double now) const;
  bool DockOk(double now) const;
  // The source that moves the mower, kStop while none does.
  Source Owner(double now) const;
  uint32_t Refused() const;
  const std::string& LastRefusal() const;

 private:
  struct SourceState {
    bool armed = false;
    std::optional<double> last_s;
  };
  struct SetupMotion {
    bool raised = false;
    double max_linear = 0;
    double max_angular = 0;
    double s = 0;
  };
  struct Pose {
    double x;
    double y;
    double accuracy;
    bool heading_valid;
    double s;
  };

  bool Emergency(double now) const;
  // Disarms every source when an emergency begins or ends.
  void UpdateEmergency(double now);
  void DisarmAll();
  bool ImuFresh(double now) const;
  // The blade may turn by the last hw/status, or none is recent.
  bool BladeMayTurn(double now) const;
  // Why the mower is not proven at rest for OnStop, empty when it is.
  std::string RestProblem(double now) const;
  std::string AutonomousProblem(double now) const;
  std::string DockProblem(double now) const;
  // m (x, y) lies outside of the allowed areas and the zone of the station, 0 inside.
  double OutsideDistance(double x, double y) const;
  // Empty if base_link may be at (x, y), else why not.
  std::string FenceProblem(double x, double y) const;
  // Whether the follower may leave the inactive area it stands on: takes it into leaving_. Why it has to wait for the
  // blade first, else empty.
  std::string LeaveProblem(double x, double y, double now);
  // The same for (x, y) in the station frame.
  std::string DockFenceProblem(double x, double y) const;
  // Why a moving command of source may not pass, empty if it may; latches FENCE.
  std::string MoveProblem(Source source, double linear, double angular, double quiet, double now, bool* conflict);
  void Latch(uint32_t bits, const std::string& reason);
  SourceState& State(Source source);

  SafetyConfig config_;
  std::optional<double> hw_s_;
  bool hw_emergency_ = true;
  uint32_t hw_reason_ = 0;
  // The proof of rest of the last hw/status and when it came.
  std::optional<double> rest_s_;
  bool wheels_at_rest_ = false;
  bool blade_at_rest_ = false;
  bool blade_may_turn_ = true;
  bool blade_on_ = true;
  // The last robot_state and when it came.
  std::optional<double> logic_s_;
  bool logic_idle_ = false;
  // The last stop that found the mower at rest.
  std::optional<double> stop_at_rest_s_;
  bool emergency_ = true;
  bool safety_measured_ = false;
  bool capabilities_ = false;
  double max_linear_ = 0;
  double max_angular_ = 0;
  std::optional<double> imu_s_;
  double tilt_deg_ = 0;
  mowbite_hold::TiltWatch tilt_;
  std::optional<Pose> pose_;
  bool rtk_float_ = false;
  std::optional<Pose> dock_pose_;
  // The last active setup/motion, none after one that ended.
  std::optional<SetupMotion> setup_;
  // Why kSetup may not move now, empty if it may.
  std::string SetupProblem(double now) const;
  // When the move of kSetup that goes on began, and whether one ran out of kSetupMaxMove: none until a zero.
  std::optional<double> setup_move_s_;
  bool setup_spent_ = false;
  // The move of kSetup that goes on lasts longer than kSetupMaxMove.
  bool SetupMoveOver(double now) const;
  // Why kAlign may not move now (pose, body, map), empty if it may; the circle and the time are checked on the move.
  std::string AlignProblem(double now) const;
  // Why the move of kAlign may not go on from its start, empty if it may; latches FENCE out of its circle.
  std::string AlignMoveProblem(double now);
  void EndAlign();
  double body_radius_ = 0;
  // Where the drive of kAlign began and when, none between drives; spent: it ran kAlignMaxMove s, until a zero.
  std::optional<Point2> align_start_;
  double align_start_s_ = 0;
  bool align_spent_ = false;
  // The zone of the station in the station frame.
  Ring dock_zone_;
  std::optional<Region> region_;
  // The allowed areas of the region and the zone of its station.
  std::vector<Ring> allowed_;
  // The inactive areas the follower leaves now, and whether the map is new since its last move.
  std::vector<Ring> leaving_;
  bool map_new_ = false;
  std::string region_error_ = "no map yet";
  bool map_fits_ = false;
  std::array<SourceState, 7> sources_;
  Source owner_ = Source::kStop;
  double owner_s_ = 0;
  // The source whose moving command went out last, empty after a stop.
  std::optional<Source> moving_;
  // That command and when.
  Twist2 out_;
  double out_s_ = 0;
  uint32_t latched_ = 0;
  bool restart_hold_ = false;
  bool firmware_held_ = false;
  bool lock_closed_ = false;
  // failures of the last closed lock, 0 after an open one at the start, none before the first look.
  std::optional<uint32_t> lock_failures_;
  std::string latch_reason_;
  // The latch a release took, until the driver answered.
  uint32_t released_ = 0;
  std::string released_reason_;
  bool latch_new_ = false;
  std::optional<double> latch_sent_s_;
  uint32_t refused_ = 0;
  std::string last_refusal_;
};

const char* SourceName(Source source);

// Angle of the body to the vertical in degrees, from the orientation of an IMU sample (normalized here) or from
// gravity in its acceleration, with the IMU mounted at roll and pitch (rad, robot.geometry imu_roll and imu_pitch:
// what it reads on level ground); NaN for an orientation or acceleration of length 0.
double TiltFromOrientation(double x, double y, double z, double w, double roll = 0.0, double pitch = 0.0);
double TiltFromGravity(double ax, double ay, double az, double roll = 0.0, double pitch = 0.0);

}  // namespace mowbite_safety

#endif  // MOWBITE_SAFETY_SAFETY_FILTER_H
