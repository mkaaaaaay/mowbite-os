#ifndef MOWBITE_LOCALIZATION_POSE_FILTER_H
#define MOWBITE_LOCALIZATION_POSE_FILTER_H

#include <Eigen/Core>
#include <array>

namespace mowbite_localization {

// x, y (m) and heading (rad, counterclockwise from east) of base_link in the map frame.
using State = Eigen::Vector3d;
using Covariance = Eigen::Matrix3d;
using AntennaJacobian = Eigen::Matrix<double, 2, 3>;

// To (-pi, pi].
double WrapAngle(double angle);

// Where an antenna at lever (m, in the frame of base_link) is for a state, and how that changes with the state.
Eigen::Vector2d AntennaPosition(const State& state, const Eigen::Vector2d& lever);
AntennaJacobian AntennaPositionJacobian(const State& state, const Eigen::Vector2d& lever);

struct FilterNoise {
  // Random walk of the position, m per square root of m driven, and of the heading, rad per square root of s the gyro
  // is integrated.
  double odometry = 0.03;
  double gyro = 0.005;
  // Random walk of the position in a turn, m per square root of rad: base_link slides, and an antenna beside where the
  // geometry says goes around it.
  double turn = 0.0;
};

// One error of the sensors the filter learns: its standard deviation at first, which it does not grow beyond later, its
// random walk per square root of s driven, and the most it may be either way. All 0: not learned.
struct LearnedError {
  double sigma = 0.0;
  double walk = 0.0;
  double limit = 0.0;
};

// What the filter learns beside the pose, from the positions of the antenna on a drive.
struct FilterLearning {
  LearnedError gyro_offset;  // rad/s the gyro shows too much
  LearnedError way;          // share of the way of the wheels that base_link drives more
  LearnedError delay;        // s a position is older than latency says, never less than 0 s old
};

// Extended Kalman filter of the pose of base_link: the distance of the wheels and the turn of the gyro move it, GNSS
// positions of the antenna and headings from its course correct it and what it learns. Updates use the Joseph form.
class PoseFilter {
 public:
  // A way (m) and a turn (rad) of base_link.
  struct Step {
    double distance;
    double turn;
  };

  // latency: s the caller already takes a position to be old.
  explicit PoseFilter(const FilterNoise& noise, const FilterLearning& learning = {}, double latency = 0.0);

  // Starts at a pose; what the filter learned stays.
  void Reset(const State& state, const Covariance& covariance);
  // What base_link moved by when the wheels say distance m and the gyro turn rad over gyro_time s of integration.
  Step Corrected(double distance, double turn, double gyro_time) const;
  // Moves by the corrected way along the mean heading of the corrected turn; gyro_time s of gyro integration add their
  // noise. slip: m base_link may have moved besides, any way; they add to the standard deviation of both axes, since
  // slip pushes one way for as long as it lasts.
  void Predict(double distance, double turn, double gyro_time, double slip = 0.0);
  // A position of the antenna: innovation is the measured minus the expected position, jacobian the one of the
  // expected position, variance that of each axis. Without correct_heading only the position moves. velocity (m/s) is
  // that of the antenna at the moment of the position, by which the delay shows.
  void UpdatePosition(const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian, double variance,
                      bool correct_heading = true, const Eigen::Vector2d& velocity = Eigen::Vector2d::Zero());
  // The same with the covariance of the two axes.
  void UpdatePosition(const Eigen::Vector2d& innovation, const AntennaJacobian& jacobian, const Eigen::Matrix2d& noise,
                      bool correct_heading = true, const Eigen::Vector2d& velocity = Eigen::Vector2d::Zero());
  // The covariance of an expected position of the antenna, by the same jacobian and velocity.
  Eigen::Matrix2d Spread(const AntennaJacobian& jacobian, const Eigen::Vector2d& velocity) const;
  // A heading: innovation is the measured minus the expected heading.
  void UpdateHeading(double innovation, double variance);
  // Sets the position and its variance, keeps the heading; the two are no longer correlated.
  void SetPosition(double x, double y, double variance);
  // The position is less sure by this variance.
  void WidenPosition(double variance);
  // The heading is less sure by this variance.
  void WidenHeading(double variance);
  // Sets the heading and its variance, keeps the position; the two are no longer correlated.
  void SetHeading(double heading, double variance);
  // Moves the state by delta without touching the covariance.
  void Shift(const State& delta);
  // The gyro offset is measured elsewhere (at rest) and goes over there: what is learned here shrinks to share.
  void HandOverGyroOffset(double share);
  // The wheels count anew: what was learned about their way is void.
  void ForgetWay();

  State state() const { return state_.head<3>(); }
  Covariance covariance() const { return covariance_.topLeftCorner<3, 3>(); }
  double gyro_offset() const { return state_(kGyroOffset); }
  double way() const { return state_(kWay); }
  double delay() const { return state_(kDelay); }
  bool Finite() const { return state_.allFinite() && covariance_.allFinite(); }

 private:
  enum Index { kX, kY, kHeading, kGyroOffset, kWay, kDelay, kSize };
  static constexpr int kLearned = kSize - kGyroOffset;
  using Vector = Eigen::Matrix<double, kSize, 1>;
  using Matrix = Eigen::Matrix<double, kSize, kSize>;
  template <int N>
  using Jacobian = Eigen::Matrix<double, N, kSize>;

  static Jacobian<2> WithDelay(const AntennaJacobian& jacobian, const Eigen::Vector2d& velocity);
  template <int N>
  void Update(const Eigen::Matrix<double, N, 1>& innovation, const Jacobian<N>& jacobian,
              const Eigen::Matrix<double, N, N>& noise, int corrected = kSize);
  // Sets the variance of count entries from first on and drops their correlation with all others.
  void Uncorrelate(int first, int count, double variance);

  FilterNoise noise_;
  std::array<LearnedError, kLearned> learning_;
  double latency_;
  Vector state_ = Vector::Zero();
  Matrix covariance_ = Matrix::Identity();
};

}  // namespace mowbite_localization

#endif  // MOWBITE_LOCALIZATION_POSE_FILTER_H
