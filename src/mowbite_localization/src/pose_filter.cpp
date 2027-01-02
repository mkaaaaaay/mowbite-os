#include "mowbite_localization/pose_filter.h"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>

namespace mowbite_localization {

// A position further off than 95 % of those that fit (chi-square of two axes) corrects the pose and teaches nothing:
// wheels that slip look like late positions and too long a way.
constexpr double kLearnChi2 = 6.0;

double WrapAngle(double angle) {
  const double wrapped = std::remainder(angle, 2.0 * M_PI);
  return wrapped <= -M_PI ? wrapped + 2.0 * M_PI : wrapped;
}

Eigen::Vector2d AntennaPosition(const State& state, const Eigen::Vector2d& lever) {
  const double c = std::cos(state(2));
  const double s = std::sin(state(2));
  return {state(0) + c * lever(0) - s * lever(1), state(1) + s * lever(0) + c * lever(1)};
}

AntennaJacobian AntennaPositionJacobian(const State& state, const Eigen::Vector2d& lever) {
  const double c = std::cos(state(2));
  const double s = std::sin(state(2));
  AntennaJacobian jacobian;
  jacobian << 1.0, 0.0, -s * lever(0) - c * lever(1),
              0.0, 1.0, c * lever(0) - s * lever(1);
  return jacobian;
}

PoseFilter::PoseFilter(const FilterNoise& noise, const FilterLearning& learning, double latency)
    : noise_(noise),
      learning_{learning.gyro_offset, learning.way, learning.delay},
      latency_(std::max(0.0, latency)) {
  for (int i = 0; i < kLearned; ++i) Uncorrelate(kGyroOffset + i, 1, learning_[i].sigma * learning_[i].sigma);
}

void PoseFilter::Reset(const State& state, const Covariance& covariance) {
  state_.head<3>() = state;
  state_(kHeading) = WrapAngle(state_(kHeading));
  Uncorrelate(kX, 3, 0.0);
  covariance_.topLeftCorner<3, 3>() = covariance;
}

PoseFilter::Step PoseFilter::Corrected(double distance, double turn, double gyro_time) const {
  return {distance * (1.0 + state_(kWay)), turn - state_(kGyroOffset) * gyro_time};
}

void PoseFilter::Predict(double distance, double turn, double gyro_time, double slip) {
  const Step step = Corrected(distance, turn, gyro_time);
  const double mid = state_(kHeading) + 0.5 * step.turn;
  const Eigen::Vector2d along(std::cos(mid), std::sin(mid));
  // How the end of the step moves with the heading at its middle.
  const Eigen::Vector2d swing(-step.distance * along(1), step.distance * along(0));
  Matrix transition = Matrix::Identity();
  transition.block<2, 1>(kX, kHeading) = swing;
  transition.block<2, 1>(kX, kGyroOffset) = -0.5 * gyro_time * swing;
  transition.block<2, 1>(kX, kWay) = distance * along;
  transition(kHeading, kGyroOffset) = -gyro_time;
  state_.head<2>() += step.distance * along;
  state_(kHeading) = WrapAngle(state_(kHeading) + step.turn);
  covariance_ = transition * covariance_ * transition.transpose();
  for (int axis : {kX, kY}) {
    covariance_(axis, axis) += noise_.odometry * noise_.odometry * std::abs(distance);
    covariance_(axis, axis) += noise_.turn * noise_.turn * std::abs(step.turn);
  }
  covariance_(kHeading, kHeading) += noise_.gyro * noise_.gyro * gyro_time;
  for (int i = 0; i < kLearned; ++i) {
    const LearnedError& error = learning_[i];
    double& variance = covariance_(kGyroOffset + i, kGyroOffset + i);
    if (variance < error.sigma * error.sigma) variance += error.walk * error.walk * gyro_time;
  }
  if (slip > 0.0) {
    for (int axis : {kX, kY}) {
      const double sigma = std::sqrt(std::max(0.0, covariance_(axis, axis))) + slip;
      covariance_(axis, axis) = sigma * sigma;
    }
  }
}

template <int N>
void PoseFilter::Update(const Eigen::Matrix<double, N, 1>& innovation, const Jacobian<N>& jacobian,
                        const Eigen::Matrix<double, N, N>& noise, int corrected) {
  const Eigen::Matrix<double, N, N> s = jacobian * covariance_ * jacobian.transpose() + noise;
  Eigen::Matrix<double, kSize, N> gain = covariance_ * jacobian.transpose() * s.inverse();
  gain.bottomRows(kSize - corrected).setZero();
  const Matrix keep = Matrix::Identity() - gain * jacobian;
  covariance_ = keep * covariance_ * keep.transpose() + gain * noise * gain.transpose();
  covariance_ = (0.5 * (covariance_ + covariance_.transpose())).eval();
  state_ += gain * innovation;
  state_(kHeading) = WrapAngle(state_(kHeading));
  for (int i = 0; i < kLearned; ++i) {
    double& value = state_(kGyroOffset + i);
    value = std::clamp(value, -learning_[i].limit, learning_[i].limit);
  }
  state_(kDelay) = std::max(state_(kDelay), -latency_);
}

PoseFilter::Jacobian<2> PoseFilter::WithDelay(const AntennaJacobian& jacobian, const Eigen::Vector2d& velocity) {
  Jacobian<2> full = Jacobian<2>::Zero();
  full.leftCols<3>() = jacobian;
  full.col(kDelay) = -velocity;
  return full;
}

void PoseFilter::UpdatePosition(const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian, double variance,
                                bool correct_heading, const Eigen::Vector2d& velocity) {
  UpdatePosition(innovation, jacobian, Eigen::Matrix2d(Eigen::Matrix2d::Identity() * variance), correct_heading,
                 velocity);
}

void PoseFilter::UpdatePosition(const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian,
                                const Eigen::Matrix2d& noise, bool correct_heading, const Eigen::Vector2d& velocity) {
  const Eigen::Matrix2d spread = Spread(jacobian, velocity) + noise;
  const bool learn = innovation.dot(spread.inverse() * innovation) <= kLearnChi2;
  const int corrected = !correct_heading ? kHeading : learn ? kSize : kGyroOffset;
  Update<2>(innovation, WithDelay(jacobian, velocity), noise, corrected);
}

Eigen::Matrix2d PoseFilter::Spread(const AntennaJacobian& jacobian, const Eigen::Vector2d& velocity) const {
  const Jacobian<2> full = WithDelay(jacobian, velocity);
  return full * covariance_ * full.transpose();
}

void PoseFilter::UpdateHeading(double innovation, double variance) {
  Jacobian<1> jacobian = Jacobian<1>::Zero();
  jacobian(kHeading) = 1.0;
  Update<1>(Eigen::Matrix<double, 1, 1>(innovation), jacobian, Eigen::Matrix<double, 1, 1>(variance));
}

void PoseFilter::Uncorrelate(int first, int count, double variance) {
  covariance_.middleRows(first, count).setZero();
  covariance_.middleCols(first, count).setZero();
  covariance_.block(first, first, count, count).diagonal().setConstant(variance);
}

void PoseFilter::SetPosition(double x, double y, double variance) {
  state_(kX) = x;
  state_(kY) = y;
  Uncorrelate(kX, 2, variance);
}

void PoseFilter::WidenPosition(double variance) {
  covariance_.topLeftCorner<2, 2>() += Eigen::Matrix2d::Identity() * variance;
}

void PoseFilter::WidenHeading(double variance) {
  covariance_(kHeading, kHeading) += variance;
}

void PoseFilter::SetHeading(double heading, double variance) {
  state_(kHeading) = WrapAngle(heading);
  Uncorrelate(kHeading, 1, variance);
}

void PoseFilter::Shift(const State& delta) {
  state_.head<3>() += delta;
  state_(kHeading) = WrapAngle(state_(kHeading));
}

void PoseFilter::HandOverGyroOffset(double share) {
  state_(kGyroOffset) *= share;
  covariance_.row(kGyroOffset) *= share;
  covariance_.col(kGyroOffset) *= share;
}

void PoseFilter::ForgetWay() {
  const LearnedError& way = learning_[kWay - kGyroOffset];
  state_(kWay) = 0.0;
  Uncorrelate(kWay, 1, way.sigma * way.sigma);
}

}  // namespace mowbite_localization
