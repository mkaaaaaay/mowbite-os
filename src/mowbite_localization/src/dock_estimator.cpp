#include "mowbite_localization/dock_estimator.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>
#include <vector>

#include "mowbite_localization/position_accuracy.h"

namespace mowbite_localization {

namespace {

// Clock skew between the camera and the motions that still counts as taken now.
constexpr double kFutureSlack = 0.05;

Eigen::Matrix2d Rotation(double angle) {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  Eigen::Matrix2d r;
  r << c, -s, s, c;
  return r;
}

Eigen::Matrix2d PositionCovariance(const MarkerImage& image) {
  Eigen::Matrix2d covariance;
  covariance << image.covariance[0], image.covariance[1], image.covariance[3], image.covariance[4];
  return 0.5 * (covariance + covariance.transpose());
}

// Two images of the start that disagree beyond their spread: something moved or one is an outlier.
bool Disagree(const MarkerImage& a, const MarkerImage& b, const DockConfig& config) {
  const double spread =
      std::sqrt(std::max(a.covariance[0], a.covariance[4]) + std::max(b.covariance[0], b.covariance[4]));
  if (std::hypot(a.x - b.x, a.y - b.y) > std::max(config.min_outlier, 3.0 * spread)) return true;
  if (!a.yaw_valid || !b.yaw_valid) return false;
  const double yaw_spread = std::sqrt(a.covariance[8] + b.covariance[8]);
  return std::abs(WrapAngle(a.yaw - b.yaw)) > std::max(config.min_outlier_yaw, 3.0 * yaw_spread);
}

bool Usable(const MarkerImage& image) {
  for (double value : image.covariance) {
    if (!std::isfinite(value)) return false;
  }
  if (!std::isfinite(image.time) || !std::isfinite(image.x) || !std::isfinite(image.y)) return false;
  if (!(image.covariance[0] > 0.0) || !(image.covariance[4] > 0.0)) return false;
  return !image.yaw_valid || (std::isfinite(image.yaw) && image.covariance[8] > 0.0);
}

}  // namespace

DockEstimator::DockEstimator(const DockConfig& config) : config_(config), filter_(config.noise) {
}

State DockEstimator::Marker() const {
  const double docked = docked_heading_.value_or(0.0);
  const Eigen::Vector2d at = Rotation(docked) * Eigen::Vector2d(config_.marker_x, config_.marker_y);
  return State(at(0), at(1), WrapAngle(docked + config_.marker_yaw));
}

void DockEstimator::AddMotion(const Motion& motion) {
  gyro_heading_ = WrapAngle(gyro_heading_ + motion.turn);
  way_ += std::abs(motion.distance);
  if (!motion.still) {
    still_since_.reset();
    start_.clear();
  } else if (!still_since_) {
    still_since_ = motion.time;
  }
  const double from_contacts = by_wheels_ ? config_.wheel_way : config_.lost_way;
  if (estimate_ && way_ - fix_way_ > config_.lost_way &&
      !(contact_time_ && way_ - contact_way_ <= from_contacts)) {
    Drop();
  }
  if (!estimate_) return;
  filter_.Predict(motion.distance, motion.turn, motion.gyro_time);
  history_.Add(Moment{motion.time, motion, filter_.state(), filter_.covariance(), way_, gyro_heading_, still_since_},
               motion.time - config_.max_age - 0.5);
}

void DockEstimator::SetHint(double heading, double t) {
  if (!std::isfinite(heading) || !std::isfinite(t)) return;
  hint_offset_ = WrapAngle(heading - gyro_heading_);
  hint_time_ = t;
}

void DockEstimator::SetPositionHint(double x, double y, double accuracy, double t) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(t) || !std::isfinite(accuracy) || !(accuracy > 0.0)) {
    return;
  }
  position_hint_ = Eigen::Vector2d(x, y);
  position_hint_accuracy_ = accuracy;
  position_hint_time_ = t;
  position_hint_way_ = way_;
}

std::optional<std::pair<double, double>> DockEstimator::Bearing(const State& marker, const Eigen::Vector2d& lever,
                                                                const Eigen::Matrix2d& lever_covariance,
                                                                double t) const {
  const double range = lever.norm();
  // A hint from before the mower moved puts it at the wrong place.
  if (!position_hint_ || t - position_hint_time_ > config_.hint_hold || way_ - position_hint_way_ > config_.good_way ||
      !(range > 0.0)) {
    return std::nullopt;
  }
  const Eigen::Vector2d to_marker = marker.head<2>() - *position_hint_;
  const Eigen::Vector2d along = lever / range;
  const Eigen::Vector2d across(-along(1), along(0));
  const double hint_variance = position_hint_accuracy_ * position_hint_accuracy_;
  // A distance by the map that the image does not confirm: the map or the station is off, the bearing tells nothing.
  const double radial = std::sqrt(hint_variance + along.dot(lever_covariance * along));
  if (std::abs(to_marker.norm() - range) > std::max(config_.min_outlier, 3.0 * radial)) return std::nullopt;
  const double heading = WrapAngle(std::atan2(to_marker(1), to_marker(0)) - std::atan2(lever(1), lever(0)));
  return std::make_pair(heading, (hint_variance + across.dot(lever_covariance * across)) / (range * range));
}

void DockEstimator::SetDockedHeading(double heading) {
  if (!std::isfinite(heading)) return;
  heading = WrapAngle(heading);
  if (docked_heading_ && *docked_heading_ == heading) return;
  docked_heading_ = heading;
  Drop();
}

MarkerResult DockEstimator::AddMarker(const MarkerImage& image, double t) {
  if (!docked_heading_) return MarkerResult::kNoFrame;
  if (!Usable(image)) return MarkerResult::kInvalid;
  if (t - image.time > config_.max_age || image.time > t + kFutureSlack) return MarkerResult::kTooOld;
  MarkerMeasures();
  if (!estimate_) {
    if (!still_since_ || image.time < *still_since_) {
      start_.clear();
      return MarkerResult::kCollecting;
    }
    if (!start_.empty() && Disagree(start_.back(), image, config_)) start_.clear();
    start_.push_back(image);
    while (static_cast<int>(start_.size()) > config_.start_images) start_.pop_front();
    return TryStart(t) ? MarkerResult::kStarted : MarkerResult::kCollecting;
  }

  // Images go in in the order they were taken: an older one would undo what a newer one corrected.
  if (image.time < fix_time_) return MarkerResult::kTooOld;
  const auto [taken, end] = history_.From(image.time);
  if (taken == end) return MarkerResult::kTooOld;
  const State marker = Marker();
  const State& then = taken->state;
  // The marker as base_link sees it: R(heading)^T (marker - position). The Jacobian comes from the state, not from the
  // noisy image, so that images of one place tell nothing about the heading.
  const Eigen::Vector2d to_marker = marker.head<2>() - then.head<2>();
  const Eigen::Matrix2d turned = Rotation(then(2)).transpose();
  const Eigen::Vector2d innovation = Eigen::Vector2d(image.x, image.y) - turned * to_marker;
  AntennaJacobian jacobian;
  jacobian.leftCols<2>() = -turned;
  jacobian.col(2) = Rotation(then(2) + 0.5 * M_PI).transpose() * to_marker;
  const Eigen::Matrix2d noise = PositionCovariance(image);
  std::optional<double> yaw_innovation;
  if (image.yaw_valid) yaw_innovation = WrapAngle(marker(2) - image.yaw - then(2));
  if (Outlier(taken->covariance, innovation, jacobian, noise, yaw_innovation, image.covariance[8])) {
    if (++outliers_ < config_.outlier_reset) return MarkerResult::kOutlier;
    Drop();
    return MarkerResult::kDropped;
  }
  outliers_ = 0;
  // Taken standing, the first image is the measurement of this place; the next ones only confirm it. Fused they
  // would add no knowledge but feed the error of the linearization back from image to image.
  if (!taken->rest || taken->rest != fused_rest_) {
    fused_rest_ = taken->rest;
    // Fused into the estimate of the moment it was taken, which the motions since then carry on to now.
    PoseFilter at = filter_;
    at.Reset(then, taken->covariance);
    at.UpdatePosition(innovation, jacobian, noise);
    if (yaw_innovation && YawMoved(*taken)) {
      FuseYaw(at, WrapAngle(marker(2) - image.yaw - at.state()(2)), image.covariance[8], *taken);
    }
    for (auto it = taken; it != end; ++it) {
      if (it != taken) at.Predict(it->motion.distance, it->motion.turn, it->motion.gyro_time);
      it->state = at.state();
      it->covariance = at.covariance();
    }
    filter_ = at;
  }
  fix_time_ = image.time;
  fix_way_ = taken->way;
  fix_x_ = taken->state(0);
  return MarkerResult::kFused;
}

bool DockEstimator::YawMoved(const Moment& then) const {
  return !yaw_used_ || then.way - yaw_way_ >= config_.yaw_move_way ||
         std::abs(WrapAngle(then.gyro - yaw_gyro_)) >= config_.yaw_move_turn;
}

void DockEstimator::FuseYaw(PoseFilter& filter, double innovation, double variance, const Moment& then) {
  const double spread = filter.covariance()(2, 2);
  // A heading known better than one image keeps it; else the fix leaves exactly the spread of the image.
  if (spread - variance <= 1e-12) return;
  filter.UpdateHeading(innovation, spread * variance / (spread - variance));
  yaw_used_ = true;
  yaw_way_ = then.way;
  yaw_gyro_ = then.gyro;
  yaw_fixes_++;
}

bool DockEstimator::Outlier(const Covariance& p, const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian,
                            const Eigen::Matrix2d& noise, std::optional<double> yaw_innovation,
                            double yaw_variance) const {
  if (innovation.norm() > config_.min_outlier) {
    const Eigen::Matrix2d s = jacobian * p * jacobian.transpose() + noise;
    if (innovation.dot(s.ldlt().solve(innovation)) > config_.position_chi2) return true;
  }
  if (yaw_innovation && std::abs(*yaw_innovation) > config_.min_outlier_yaw) {
    const double s = p(2, 2) + yaw_variance;
    if (*yaw_innovation * *yaw_innovation / s > config_.yaw_chi2) return true;
  }
  return false;
}

bool DockEstimator::TryStart(double t) {
  const int count = static_cast<int>(start_.size());
  if (count < config_.start_images) return false;
  const State marker = Marker();
  Eigen::Vector2d lever = Eigen::Vector2d::Zero();
  Eigen::Matrix2d lever_covariance = Eigen::Matrix2d::Zero();
  // Headings around that of the first image, and the variances of the directions.
  const double first = marker(2) - start_.front().yaw;
  std::vector<double> headings;
  std::vector<double> variances;
  bool all_yaw = true;
  for (const MarkerImage& image : start_) {
    lever += Eigen::Vector2d(image.x, image.y) / count;
    lever_covariance += PositionCovariance(image) / count;
    all_yaw = all_yaw && image.yaw_valid;
    headings.push_back(WrapAngle(marker(2) - image.yaw - first));
    variances.push_back(image.covariance[8]);
  }
  double heading = 0.0;
  double heading_variance = 0.0;
  if (all_yaw) {
    // Images of one place share the error of their direction: the median, as good as one image.
    std::nth_element(headings.begin(), headings.begin() + count / 2, headings.end());
    std::nth_element(variances.begin(), variances.begin() + count / 2, variances.end());
    heading = WrapAngle(first + headings[count / 2]);
    heading_variance = variances[count / 2];
  } else {
    // The images of one place share their error: the bearing has the spread of one of them.
    const auto bearing = Bearing(marker, lever, lever_covariance, t);
    const bool hinted = hint_offset_ && t - hint_time_ <= config_.hint_hold;
    const double hint_variance = config_.hint_sigma * config_.hint_sigma;
    if (bearing && (!hinted || bearing->second < hint_variance)) {
      heading = bearing->first;
      heading_variance = bearing->second;
      start_heading_ = StartHeading::kBearing;
    } else if (hinted) {
      heading = WrapAngle(*hint_offset_ + gyro_heading_);
      heading_variance = hint_variance;
      start_heading_ = StartHeading::kHint;
    } else {
      return false;
    }
  }
  if (all_yaw) start_heading_ = StartHeading::kMarker;
  // base_link = marker - R(heading) lever, and how that moves with the heading.
  const Eigen::Matrix2d rotation = Rotation(heading);
  const Eigen::Vector2d position = marker.head<2>() - rotation * lever;
  const Eigen::Vector2d slope = -Rotation(heading + 0.5 * M_PI) * lever;
  Covariance covariance = Covariance::Zero();
  covariance.topLeftCorner<2, 2>() = rotation * (lever_covariance / count) * rotation.transpose() +
                                     slope * slope.transpose() * heading_variance;
  covariance.block<2, 1>(0, 2) = slope * heading_variance;
  covariance.block<1, 2>(2, 0) = (slope * heading_variance).transpose();
  covariance(2, 2) = heading_variance;
  filter_ = PoseFilter(config_.noise);
  filter_.Reset(State(position(0), position(1), heading), covariance);
  by_wheels_ = false;
  estimate_ = true;
  yaw_used_ = all_yaw;
  fused_rest_ = still_since_;
  yaw_way_ = way_;
  yaw_gyro_ = gyro_heading_;
  yaw_fixes_ = 0;
  outliers_ = 0;
  fix_time_ = start_.back().time;
  fix_way_ = way_;
  fix_x_ = position(0);
  start_.clear();
  history_.Clear();
  // The mower stood since the first image of the start: the estimate holds for every image taken until now.
  history_.Add(Moment{t, Motion{}, filter_.state(), filter_.covariance(), way_, gyro_heading_, still_since_}, t);
  return true;
}

void DockEstimator::AtContacts(double t) {
  if (!std::isfinite(t) || !Good(t) || filter_.state()(0) < -config_.blind_distance - config_.good_way) return;
  contact_time_ = t;
  contact_way_ = way_;
  if (still_since_ && !(along_way_ && way_ - *along_way_ <= config_.lost_way)) SetAlong();
}

void DockEstimator::SetAlong() {
  along_way_ = way_;
  const auto set = [this](State state, Covariance covariance) {
    state(0) = 0.0;
    covariance.row(0).setZero();
    covariance.col(0).setZero();
    covariance(0, 0) = config_.contact_along_sigma * config_.contact_along_sigma;
    return std::make_pair(state, covariance);
  };
  const auto [state, covariance] = set(filter_.state(), filter_.covariance());
  filter_.Reset(state, covariance);
  // A late image is fused into its own moment and carried on from there.
  const auto [first, end] = history_.From(*still_since_);
  for (auto it = first; it != end; ++it) std::tie(it->state, it->covariance) = set(it->state, it->covariance);
}

bool DockEstimator::StartAtContacts(double t) {
  if (!(config_.wheel_noise > 0.0) || !docked_heading_ || !still_since_ || !std::isfinite(t)) return false;
  Drop();
  FilterNoise noise = config_.noise;
  noise.odometry = config_.wheel_noise;
  filter_ = PoseFilter(noise);
  Covariance covariance = Covariance::Zero();
  covariance(0, 0) = covariance(1, 1) = config_.contact_sigma * config_.contact_sigma;
  covariance(2, 2) = config_.contact_yaw_sigma * config_.contact_yaw_sigma;
  filter_.Reset(State(0.0, 0.0, *docked_heading_), covariance);
  estimate_ = by_wheels_ = true;
  start_heading_ = StartHeading::kContacts;
  yaw_used_ = false;
  yaw_fixes_ = 0;
  fused_rest_.reset();
  fix_time_ = t;
  fix_way_ = way_;
  fix_x_ = 0.0;
  contact_time_ = t;
  contact_way_ = way_;
  along_way_ = way_;
  history_.Add(Moment{t, Motion{}, filter_.state(), filter_.covariance(), way_, gyro_heading_, still_since_}, t);
  return true;
}

void DockEstimator::MarkerMeasures() {
  if (by_wheels_) Drop();
}

void DockEstimator::Drop() {
  contact_time_.reset();
  along_way_.reset();
  estimate_ = false;
  by_wheels_ = false;
  start_heading_ = StartHeading::kMarker;
  outliers_ = 0;
  start_.clear();
  history_.Clear();
}

Pose2 DockEstimator::pose() const {
  const State& state = filter_.state();
  return Pose2{state(0), state(1), state(2)};
}

bool DockEstimator::Good(double t) const {
  if (!estimate_) return false;
  const double way = way_ - fix_way_;
  const double age = t - fix_time_;
  if (way <= config_.good_way && age <= config_.good_time) return true;
  const double from_contacts = by_wheels_ ? config_.wheel_way : config_.blind_distance + config_.good_way;
  const double contact_time = by_wheels_ ? config_.wheel_time : config_.final_time;
  if (contact_time_ && way_ - contact_way_ <= from_contacts && t - *contact_time_ <= contact_time) return true;
  const bool closing = filter_.state()(0) >= -config_.blind_distance &&
                     fix_x_ >= -config_.blind_distance - config_.good_way;
  return closing && way <= config_.final_way && age <= config_.final_time;
}

double DockEstimator::PositionAccuracy(double t) const {
  if (!Good(t) || !Finite()) return kNoAccuracy;
  const Covariance& p = filter_.covariance();
  const double mean = 0.5 * (p(0, 0) + p(1, 1));
  const double half = 0.5 * (p(0, 0) - p(1, 1));
  return std::sqrt(std::max(0.0, mean + std::sqrt(half * half + p(0, 1) * p(0, 1))));
}

bool DockEstimator::Finite() const {
  return filter_.state().allFinite() && filter_.covariance().allFinite();
}

double DockEstimator::HeadingAccuracy() const {
  return estimate_ && Finite() ? std::sqrt(std::max(0.0, filter_.covariance()(2, 2))) : kNoAccuracy;
}

}  // namespace mowbite_localization
