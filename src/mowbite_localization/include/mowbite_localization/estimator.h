#ifndef MOWBITE_LOCALIZATION_ESTIMATOR_H
#define MOWBITE_LOCALIZATION_ESTIMATOR_H

#include <Eigen/Core>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_localization/course_alignment.h"
#include "mowbite_localization/fix_gate.h"
#include "mowbite_localization/gyro_bias.h"
#include "mowbite_localization/pose_filter.h"
#include "mowbite_localization/position_accuracy.h"
#include "mowbite_localization/state_history.h"
#include "mowbite_localization/tilt.h"

namespace mowbite_localization {

// One RTK fixed far off is dropped and nothing more; from the second in a row on the position is in doubt.
constexpr int kDisagreeing = 2;
// Wheels that slip claim more way than the mower makes. Two RTK fixed in a row that contradict the estimate show it:
// each at most kSlipFixAge s after the one before, moved from there at most kSlipShare of the way the estimate made
// and at most kSlipBack m against it, and at most max_position_accuracy beside it. The first alone may be a single
// wrong fix, and a second that keeps up with the estimate says that the position jumped. For kSlipLasts s from then on
// one is enough. A wrong RTK fixed taken for slip moves the estimate back by hardly more than the way of kSlipFixAge s.
constexpr double kSlipFixAge = 0.5;
constexpr double kSlipShare = 0.9;
constexpr double kSlipBack = 0.04;
constexpr double kSlipLasts = 2.0;

struct EstimatorConfig {
  GyroBiasConfig gyro;
  // The turn: enough to follow an antenna 0.3 m beside where the geometry says, on the turns of the calibration drive
  // that measures it.
  FilterNoise noise{0.03, 0.005, 0.02};
  // What RTK fixed teaches on a drive; the gyro offset is that beside the one measured at rest, which it goes over into
  // there.
  FilterLearning learning{{0.001, 2e-5, 0.005}, {0.1, 0.003, 0.2}, {0.1, 5e-4, 0.15}};
  GateConfig gate;
  CourseConfig course;
  AccuracyConfig accuracy;
  // Gyro samples further apart than max_imu_gap s are not integrated: after such a gap heading and position count as
  // disturbed, after one of more than heading_gap s the heading is not known any more, someone may have turned the
  // mower. Further apart than imu_step s the mean of both samples is taken, and what the turn may have been besides
  // makes the heading less sure. A wheel speed older than wheel_timeout s is 0, and the position gets as much less
  // accurate as the mower could drive meanwhile at stale_wheel_speed (m/s).
  double max_imu_gap = 0.5;
  double heading_gap = 3.0;
  double imu_step = 0.05;
  double wheel_timeout = 0.5;
  double stale_wheel_speed = 0.6;
  // Wheels slower than min_speed (m/s, and rad/s for their turn) stand. They count as moving only after
  // motion_confirm_time s above it, so single noise samples of a standing mower do not end a still window.
  double min_speed = 0.01;
  double motion_confirm_time = 0.0;
  // How old (s) a GNSS position and velocity are when they arrive.
  double gnss_latency = 0.0;
  // A valid heading that run courses in a row contradict by more than this (rad) and by more than three standard
  // deviations is set from them; a single course that far off is not fused.
  double heading_reset_angle = 10.0 * M_PI / 180.0;
  // A fix further from the expected antenna position than its covariance allows (chi-square of two axes above
  // contradiction_chi2, 99.9 %) and by more than max_position_accuracy is not fused; contradiction_reset of them in a
  // row over contradiction_time s that mean one place set the position onto GNSS, e.g. after the mower was carried less
  // than an outlier's distance. An RTK fixed that is wrong for a shorter time moves nothing. Where the wheels slip the
  // second one sets the position, and is no jump.
  double contradiction_chi2 = 13.8;
  int contradiction_reset = 5;
  double contradiction_time = 3.0;
  // A single course corrects the heading only when the gyro turned no faster than this (rad/s) since the start of its
  // window; runs of courses align an unknown or contradicted heading in turns as well.
  double steady_turn_rate = 0.05;
  // Variances after set_pose (m², rad²) and of a heading given by set_heading (rad²).
  double pose_variance = 1.0;
  double pose_heading_variance = 0.0025;
  double set_heading_variance = 0.0004;
  // After a jump of the position or a lift the heading may be off (a gyro tilted while carried): its standard deviation
  // (rad) is at least this, so that the next course corrects it at once.
  double disturbed_heading_sigma = 20.0 * M_PI / 180.0;
  // The antenna above the ground (m): on a slope it stands that lever times the sine of the tilt beside the ground
  // point under base_link, which the pose follows.
  double antenna_height = 0.0;
};

// base_link in the map frame: m, and rad counterclockwise from east.
struct Pose2 {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
};

// GNSS set the estimate again, after a gap or a run of outliers, and moved it from one place to the other.
struct Jump {
  WarmupReason reason = WarmupReason::kGap;
  double from_x = 0.0;
  double from_y = 0.0;
  double to_x = 0.0;
  double to_y = 0.0;
  double distance() const;
};

// What one gyro sample moved the estimate by, so that a second estimate on the same gyro and wheels (DockEstimator)
// moves the same way: m along the mean heading, rad, and the s of gyro noise. still: wheels and gyro stand, the gyro
// offset holds.
struct Motion {
  double time = 0.0;
  double distance = 0.0;
  double turn = 0.0;
  double gyro_time = 0.0;
  bool still = false;
};

// The localization without ROS: gyro and wheel speed move the pose of base_link, RTK fixes of the antenna and its
// course correct it. Without a valid heading the position comes from the fixes alone. Times are seconds of one
// monotonic clock.
class Estimator {
 public:
  explicit Estimator(const EstimatorConfig& config);

  // A yaw rate (rad/s) at t; true when it moved the estimate, from the sample after the gyro calibration on.
  bool AddImu(double t, double rate);
  // Wheel speed (m/s) and turn rate (rad/s) at t, as the driver computed them; the wheel scale corrects both.
  void AddWheels(double t, double speed, double turn_rate);
  // The ticks per m the driver computes with against those of robot.geometry: the driver's speeds count times
  // driver/geometry. Values that are not positive leave the scale at 1.
  void SetWheelScale(double driver_ticks_per_m, double ticks_per_m);
  double wheel_scale() const { return wheel_scale_; }
  // The distance between the drive wheels (m) the driver computes the turn rate of the wheels with. With it, wheels
  // that turn the base more or less than the gyro shows count as slipping: base_link may then move by up to half that
  // distance times the difference without the wheels reporting it (one wheel grips, the base swings around it), which
  // the accuracy and the covariance of the position take. Not positive: unknown, no such slip.
  void SetWheelDistance(double wheel_distance);
  FixResult AddFix(const GnssFix& fix, double t);

  void SetGpsEnabled(bool enabled) { gps_enabled_ = enabled; }
  // max_position_accuracy and gps_timeout of the logic.
  void SetGpsLimits(double max_accuracy, double timeout);
  // The antenna offset (m, frame of base_link); with a recent fix base_link moves behind it.
  void SetAntennaOffset(double x, double y, double t);
  // Starts again at a pose with a valid heading; GNSS sets the position again after a warmup, as a first one.
  void SetPose(const Pose2& pose);
  // Sets the heading and puts base_link behind the antenna of the last fix, if the estimate took a recent one.
  std::optional<Pose2> SetHeading(double heading, double t);
  // A move of the position from before to where the estimate is now: kept as a jump when farther than max_accuracy.
  void TellJump(const State& before, WarmupReason reason);
  // The mower was lifted or moved by other means than its wheels: a valid heading gets disturbed_heading_sigma.
  void LoosenHeading();
  // A lift ended: the mower may stand elsewhere, so the heading is loosened and the position unknown until the next fix
  // that counts.
  void Lifted();
  // The heading is not known until a run of courses or the docking station sets it again.
  void ForgetHeading();
  // Roll and pitch (rad) of base_link at t; without one for max_imu_gap s the lever counts level.
  void AddTilt(double t, double roll, double pitch);
  // The last roll and pitch, none older than max_imu_gap s at t.
  std::optional<Tilt> RecentTilt(double t) const;

  // The last jump, once.
  std::optional<Jump> TakeJump();
  // True once after the course set the heading.
  bool TakeAligned();
  // Courses dropped because they point away from the track of the fixes, since the last call.
  int TakeCourseRejections();
  // A lift, a gap of the gyro longer than max_imu_gap or of the wheels longer than wheel_timeout since the last
  // TakeDisturbed: whatever gyro and wheels alone carry on is off.
  bool disturbed() const { return disturbed_; }
  void TakeDisturbed() { disturbed_ = false; }

  Pose2 pose() const;
  Covariance covariance() const { return filter_.covariance(); }
  // With what it learned about the sensors.
  const PoseFilter& filter() const { return filter_; }
  // m/s and rad/s of the last step.
  double speed() const { return speed_; }
  double turn_rate() const { return turn_rate_; }
  // The step of the last AddImu that returned true.
  const Motion& motion() const { return motion_; }
  bool calibrated() const { return bias_.calibrated(); }
  double gyro_offset() const { return bias_.offset(); }
  // Calibration windows of the gyro thrown away since the last call, for the log.
  std::vector<std::string> TakeGyroWarnings() { return bias_.TakeWarnings(); }
  bool holding() const { return bias_.holding(); }
  bool heading_valid() const { return heading_valid_; }
  // Standard deviation (rad) of the heading, kNoAccuracy while it is not valid.
  double HeadingAccuracy() const;
  // GNSS set the estimate and no warmup started since.
  bool gps_valid() const { return gate_.initialized(); }
  // A fix counted (warmup included) within gps_timeout before t.
  bool RecentGps(double t) const;
  // From kDisagreeing RTK fixed in a row on that the estimate did not take, no better than the last of them was off.
  double PositionAccuracy(double t) const;
  // PositionAccuracy without the part of the heading: what a check needs that sets the heading itself (on the station).
  double PositionAccuracyAtHeading(double t) const;
  // s since the estimate took its last fix, kNoAccuracy without one.
  double FixAge(double t) const;
  // The last fix the estimate took was RTK float.
  bool OnFloat() const { return gate_.initialized() && last_fix_ && !last_fix_->fixed; }
  bool geometry_known() const { return geometry_known_; }
  const Eigen::Vector2d& antenna_offset() const { return lever_; }
  // Measured minus expected antenna position of the last fused fix (m).
  const std::optional<Eigen::Vector2d>& last_innovation() const { return last_innovation_; }

 private:
  struct LastFix {
    Eigen::Vector2d antenna;
    double time;
    bool fixed;
    // The accuracy it was taken with.
    double accuracy;
  };
  // An RTK fixed that fell short of the way of the estimate, and where that had the antenna then.
  struct ShortFix {
    Eigen::Vector2d antenna;
    Eigen::Vector2d expected;
    double time;
  };
  // The estimate, the heading of the gyro alone, the tilt, the speed and the turn rate at a moment.
  struct Moment {
    double time;
    State state;
    double gyro_heading;
    Tilt tilt;
    double speed;
    double turn_rate;
  };

  // An RTK fixed the estimate at then did not take.
  void Disagree(const Eigen::Vector2d& antenna, const Moment& then);
  // The wheels slip, as an RTK fixed that contradicts the estimate at then shows after the one before, given if that
  // fell short too (kSlipShare).
  bool Slips(const Eigen::Vector2d& antenna, const Moment& then, double t, const std::optional<ShortFix>& before);
  // The wheels slipped at most kSlipLasts s ago.
  bool Slipping(double t) const { return slip_time_ && t - *slip_time_ <= kSlipLasts; }
  Moment MomentNow(double t) const;
  // From the history, moved on from the sample before t.
  Moment MomentAt(double t) const;
  Tilt TiltAt(double t) const;
  // The horizontal lever of the antenna (m, frame of base_link turned by the heading) at that tilt.
  Eigen::Vector2d Lever(const Tilt& tilt) const;
  // How the antenna moved at that moment (m/s, map frame).
  Eigen::Vector2d AntennaVelocity(const Moment& then) const;
  // With a recent fix base_link moves behind its antenna for the lever and the heading now.
  void PlaceBehindLastFix(double t);
  // Not driven since the last fix: placing behind it loses no way.
  bool StillSinceFix() const;
  void Remember(double t);
  void ShiftHistory(const State& before);
  // Puts base_link behind the antenna of a fix, the way since its moment turned by turn, what its course changed the
  // heading by; with a reason it may be a jump.
  void SetOntoFix(const Eigen::Vector2d& antenna, double accuracy, const Moment& then, double t, double turn,
                  std::optional<WarmupReason> jump_reason);
  // The fix lies further from the estimate than max_position_accuracy.
  bool Far(const Eigen::Vector2d& antenna, const Moment& then) const;
  // The fix is Far, and further from the estimate than its covariance allows.
  // widen: variance by which the position of the estimate counts as less sure for this test.
  bool Contradicts(const Eigen::Vector2d& antenna, double accuracy, const Moment& then, double widen = 0.0) const;
  // Corrects the estimate by the fix; the heading too while driving, only by RTK fixed.
  void Fuse(const Eigen::Vector2d& antenna, double accuracy, const Moment& then, double t, bool fixed);
  // True when the course of a fix at t set the heading; then is the moment the course belongs to.
  bool Course(const GnssFix& fix, const Moment& then, double t);
  // The gyro turned no faster than steady_turn_rate from t until now.
  bool SteadySince(double t);

  EstimatorConfig config_;
  GyroBias bias_;
  PoseFilter filter_;
  FixGate gate_;
  CourseAlignment course_;
  CourseTrack track_;
  int course_rejections_ = 0;
  FixAccuracy accuracy_;
  Eigen::Vector2d lever_ = Eigen::Vector2d::Zero();
  Tilt tilt_;
  std::optional<double> tilt_time_;
  bool geometry_known_ = false;
  double wheel_scale_ = 1.0;
  double wheel_distance_ = 0.0;
  bool gps_enabled_ = true;
  bool heading_valid_ = false;
  bool aligned_ = false;
  bool disturbed_ = false;
  std::optional<double> last_imu_;
  double last_rate_ = 0.0;
  std::optional<double> wheel_time_;
  std::optional<double> fast_since_;
  double wheel_speed_ = 0.0;
  double wheel_turn_ = 0.0;
  double speed_ = 0.0;
  double turn_rate_ = 0.0;
  Motion motion_;
  // The gyro integrated since the start, never corrected: courses in a row are compared on it.
  double gyro_heading_ = 0.0;
  std::optional<LastFix> last_fix_;
  int contradictions_ = 0;
  double contradicting_for_ = 0.0;
  double contradicted_at_ = 0.0;
  // How far off the estimate the last one was, and the way driven since the last fused fix by then.
  Eigen::Vector2d contradicted_by_ = Eigen::Vector2d::Zero();
  double contradicted_way_ = 0.0;
  // The slow mean of the share of the way that is learned.
  double usual_way_ = 0.0;
  // RTK fixed in a row that the estimate did not take (contradicting or outliers), and how far off the last one was.
  int disagreeing_ = 0;
  double doubt_ = 0.0;
  // The last RTK fixed if it fell short of the way of the estimate, and when one last showed that the wheels slip.
  std::optional<ShortFix> short_fix_;
  std::optional<double> slip_time_;
  std::optional<Jump> jump_;
  std::optional<Eigen::Vector2d> last_innovation_;
  // The last moments, to compare late GNSS data with.
  StateHistory<Moment> history_;
};

}  // namespace mowbite_localization

#endif  // MOWBITE_LOCALIZATION_ESTIMATOR_H
