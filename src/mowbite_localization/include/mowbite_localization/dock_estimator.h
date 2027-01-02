#ifndef MOWBITE_LOCALIZATION_DOCK_ESTIMATOR_H
#define MOWBITE_LOCALIZATION_DOCK_ESTIMATOR_H

#include <array>
#include <cmath>
#include <deque>
#include <optional>
#include <utility>

#include "mowbite_localization/estimator.h"
#include "mowbite_localization/pose_filter.h"
#include "mowbite_localization/state_history.h"

namespace mowbite_localization {

struct DockConfig {
  FilterNoise noise;
  // The marker in base_link of the docked mower: m, and the direction it faces, rad.
  double marker_x = 0.0;
  double marker_y = 0.0;
  double marker_yaw = 0.0;
  // An image older than max_age s when it arrives is dropped.
  double max_age = 0.3;
  // The start, at rest, takes the last start_images images in a row that agree with each other: the heading from the
  // median of their directions with the spread of one image if all have one, else from the hints of the logic at most
  // hint_hold s old: the bearing of the marker from the position hint or the heading hint with hint_sigma rad, the one
  // with the smaller spread; else there is no estimate.
  int start_images = 10;
  double hint_hold = 3.0;
  double hint_sigma = 5.0 * M_PI / 180.0;
  // An image is an outlier when the chi-square of its position (two axes) or of its direction (one axis) lies above
  // position_chi2 or yaw_chi2 (99.9 %) and the miss above min_outlier m or min_outlier_yaw rad; outlier_reset of them
  // in a row drop the estimate.
  double position_chi2 = 13.8;
  double yaw_chi2 = 10.8;
  double min_outlier = 0.02;
  double min_outlier_yaw = 2.0 * M_PI / 180.0;
  int outlier_reset = 3;
  // Good while at most good_way m driven and good_time s passed since the image of the last fix. Within
  // blind_distance m before the docked pose, after a fix taken at most good_way m before that, final_way m and
  // final_time s instead: there the marker leaves the image.
  double good_way = 0.05;
  double good_time = 1.0;
  double blind_distance = 0.07;
  double final_way = 0.14;
  double final_time = 12.0;
  // Driven lost_way m since the last image that counted and since the contacts the estimate ends: carried by the gyro
  // through the garden and corrected by an image on the move its heading would be worse than it says. The next one
  // starts at rest.
  double lost_way = 0.5;
  // The contacts hold the mower contact_sigma m and contact_yaw_sigma rad on the docked pose. StartAtContacts: from
  // there the wheels err wheel_noise m per square root of m driven, 0 without a measurement of it: no such start. The
  // estimate is good for wheel_way m, 1 m out and back again with 0.3 m to spare, and wheel_time s: after a longer
  // way the spread is above what mowbite_safety lets the mower drive back onto the station with.
  double wheel_noise = 0.0;
  double contact_sigma = 0.01;
  // AtContacts: they touch before the mower is all the way in, 1.3 to 2.5 cm on a Tron (measured 28.12.).
  double contact_along_sigma = 0.02;
  double contact_yaw_sigma = 2.0 * M_PI / 180.0;
  double wheel_way = 2.3;
  double wheel_time = 300.0;
  // The direction of the marker errs by degrees that stay put at one place of the mower (measured 13./14.11.), so the
  // images of one place are one heading measurement: a direction counts only yaw_move_way m or yaw_move_turn rad after
  // the last one that counted, and never pulls the spread of the heading below that of its image.
  double yaw_move_way = 0.05;
  double yaw_move_turn = 2.0 * M_PI / 180.0;
};

// One image of the marker: when it was taken (s, the clock of the motions), its centre in base_link (m), the direction
// it faces (rad, only with yaw_valid) and the covariance of x, y and yaw, row by row.
struct MarkerImage {
  double time = 0.0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  bool yaw_valid = false;
  std::array<double, 9> covariance{};
};

// Where the heading of the start came from.
enum class StartHeading {
  kMarker,   // the directions of the marker
  kHint,     // the heading hint of the logic
  kBearing,  // the bearing of the marker from the position hint of the logic
  kContacts,  // the contacts of the docked mower
};

enum class MarkerResult {
  kNoFrame,     // the heading of the docked mower is not known yet
  kInvalid,     // not a number, or a variance that is not above 0
  kTooOld,      // older than max_age, taken after it arrived or before the image of the last fix
  kCollecting,  // no estimate: kept for the start while the mower stands, else dropped
  kStarted,     // the images of the start set the estimate
  kFused,       // corrected the estimate
  kOutlier,     // dropped
  kDropped,     // one outlier too many: the estimate is gone
};

// base_link in the station frame from the dock marker, without ROS: origin at base_link of the docked mower, x the
// way in. The motions of the map estimate move it, images of the marker correct it; nothing goes from one estimate
// to the other. Times are seconds of the clock of the motions.
class DockEstimator {
 public:
  explicit DockEstimator(const DockConfig& config);

  void AddMotion(const Motion& motion);
  MarkerResult AddMarker(const MarkerImage& image, double t);
  // The heading of the logic in the station frame (rad) at t, for a start without the direction of the marker.
  void SetHint(double heading, double t);
  // base_link in the station frame by the map and the recorded station at t, with the standard deviation accuracy (m)
  // of both together, for a start without the direction of the marker: the heading from the bearing of the marker,
  // where the distance to it agrees with the image and the mower drove at most good_way m since.
  void SetPositionHint(double x, double y, double accuracy, double t);
  // The heading of the docked mower in the station frame: 0 with the contacts in front, pi with them behind. A new one
  // drops the estimate.
  void SetDockedHeading(double heading);
  // The charging contacts touch at t (hw/status dock_contact). While the estimate is good at the station they confirm
  // it, and leaving them it stays good for blind_distance + good_way m, until the marker is in the image again. Once
  // per docking, at rest, they also tell how far in the mower is: the wheels slip on the way onto them.
  void AtContacts(double t);
  // A new estimate from the contacts, which touch at t, for the way off a station without RTK fixed: the wheels and the
  // gyro alone carry it. False, and nothing changes, without wheel_noise, before the docked heading is known or while
  // the mower moves.
  bool StartAtContacts(double t);
  // The marker is measured from now on: an estimate of the wheels ends, since it stays good without the marker and a
  // loss of it would not show.
  void MarkerMeasures();
  // The mower was lifted or nobody knows what it turned meanwhile: no estimate until the next start.
  void Disturbed() { Drop(); }

  bool has_estimate() const { return estimate_; }
  bool by_wheels() const { return by_wheels_; }
  StartHeading start_heading() const { return start_heading_; }
  // Directions of the marker that corrected the heading since the start.
  int yaw_fixes() const { return yaw_fixes_; }
  Pose2 pose() const;
  Covariance covariance() const { return filter_.covariance(); }
  bool Good(double t) const;
  // Standard deviation (m) of the position along its worst axis while good, else kNoAccuracy.
  double PositionAccuracy(double t) const;
  // Standard deviation (rad) of the heading while there is an estimate, else kNoAccuracy.
  double HeadingAccuracy() const;

 private:
  // The state and its covariance are numbers.
  bool Finite() const;
  // The motion that led to a moment and the estimate after it; the way driven and the gyro heading then, and since
  // when the mower stood, none while it moved.
  struct Moment {
    double time;
    Motion motion;
    State state;
    Covariance covariance;
    double way;
    double gyro;
    std::optional<double> rest;
  };

  // Where the marker is in the station frame.
  State Marker() const;
  bool TryStart(double t);
  // x and its spread from the contacts, for every moment since the mower stands.
  void SetAlong();
  // The heading of base_link and its variance by the bearing of the marker seen at lever (m in base_link, with the
  // covariance of one image) from the position hint, none without a fresh hint or where the distances disagree.
  std::optional<std::pair<double, double>> Bearing(const State& marker, const Eigen::Vector2d& lever,
                                                   const Eigen::Matrix2d& lever_covariance, double t) const;
  bool YawMoved(const Moment& then) const;
  void FuseYaw(PoseFilter& filter, double innovation, double variance, const Moment& then);
  bool Outlier(const Covariance& p, const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian,
               const Eigen::Matrix2d& noise, std::optional<double> yaw_innovation, double yaw_variance) const;
  void Drop();

  DockConfig config_;
  PoseFilter filter_;
  std::optional<double> docked_heading_;
  bool estimate_ = false;
  StartHeading start_heading_ = StartHeading::kMarker;
  // The gyro integrated since the start and the way driven either way, never corrected.
  double gyro_heading_ = 0.0;
  double way_ = 0.0;
  std::optional<double> still_since_;
  std::deque<MarkerImage> start_;
  std::optional<double> hint_offset_;
  double hint_time_ = 0.0;
  std::optional<Eigen::Vector2d> position_hint_;
  double position_hint_accuracy_ = 0.0;
  double position_hint_time_ = 0.0;
  double position_hint_way_ = 0.0;
  int outliers_ = 0;
  // The rest (since when the mower stood) of the last image that went into the estimate.
  std::optional<double> fused_rest_;
  // The last direction that counted: whether there is one, and the way and the gyro heading when it was taken.
  bool yaw_used_ = false;
  double yaw_way_ = 0.0;
  double yaw_gyro_ = 0.0;
  int yaw_fixes_ = 0;
  // The image of the last fix: when it was taken, the way and x in the station frame then.
  double fix_time_ = 0.0;
  double fix_way_ = 0.0;
  double fix_x_ = 0.0;
  // The last confirmation by the contacts: when, and the way then.
  std::optional<double> contact_time_;
  double contact_way_ = 0.0;
  // The way when the contacts last set x. Their end is told late, so they set it again only lost_way m further.
  std::optional<double> along_way_;
  // The estimate comes from StartAtContacts.
  bool by_wheels_ = false;
  StateHistory<Moment> history_;
};

}  // namespace mowbite_localization

#endif  // MOWBITE_LOCALIZATION_DOCK_ESTIMATOR_H
