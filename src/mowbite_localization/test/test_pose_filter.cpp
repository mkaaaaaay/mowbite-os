#include <gtest/gtest.h>

#include <Eigen/LU>

#include <cmath>

#include "mowbite_localization/pose_filter.h"

using namespace mowbite_localization;

namespace {

TEST(Angles, WrapToTheHalfOpenRange) {
  EXPECT_NEAR(WrapAngle(3 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(WrapAngle(-M_PI), M_PI, 1e-12);
  EXPECT_NEAR(WrapAngle(-3 * M_PI / 2), M_PI / 2, 1e-12);
  EXPECT_NEAR(WrapAngle(10.0), 10.0 - 4 * M_PI, 1e-12);
  EXPECT_DOUBLE_EQ(WrapAngle(0.5), 0.5);
}

TEST(Antenna, TurnsWithTheHeading) {
  const Eigen::Vector2d antenna = AntennaPosition(State(1.0, 2.0, M_PI / 2), Eigen::Vector2d(0.3, 0.1));
  // Facing north: 0.3 m ahead is north, 0.1 m to the left is west.
  EXPECT_NEAR(antenna(0), 0.9, 1e-12);
  EXPECT_NEAR(antenna(1), 2.3, 1e-12);
}

TEST(Antenna, JacobianMatchesTheNumericDerivative) {
  const State state(1.0, -2.0, 0.7);
  const Eigen::Vector2d lever(0.25, -0.08);
  const AntennaJacobian jacobian = AntennaPositionJacobian(state, lever);
  for (int i = 0; i < 3; ++i) {
    State step = State::Zero();
    step(i) = 1e-6;
    const Eigen::Vector2d numeric =
        (AntennaPosition(state + step, lever) - AntennaPosition(state - step, lever)) / 2e-6;
    EXPECT_NEAR(jacobian(0, i), numeric(0), 1e-8);
    EXPECT_NEAR(jacobian(1, i), numeric(1), 1e-8);
  }
}

TEST(Predict, ClosesAQuarterCircleExactly) {
  PoseFilter filter({});
  filter.Reset(State::Zero(), Covariance::Identity() * 1e-4);
  // 100 steps of a quarter circle of radius 1 m.
  const double turn = M_PI / 2 / 100;
  for (int i = 0; i < 100; ++i) filter.Predict(2.0 * std::sin(turn / 2), turn, 0.02);
  EXPECT_NEAR(filter.state()(0), 1.0, 1e-9);
  EXPECT_NEAR(filter.state()(1), 1.0, 1e-9);
  EXPECT_NEAR(filter.state()(2), M_PI / 2, 1e-12);
}

TEST(Predict, NoiseGrowsWithTheWayAndTheGyroTime) {
  FilterNoise noise;
  noise.odometry = 0.1;
  noise.gyro = 0.01;
  PoseFilter filter(noise);
  filter.Reset(State::Zero(), Covariance::Zero());
  filter.Predict(-2.0, 0.0, 0.0);
  EXPECT_NEAR(filter.covariance()(0, 0), 0.01 * 2.0, 1e-12);
  EXPECT_NEAR(filter.covariance()(2, 2), 0.0, 1e-12);
  filter.Predict(0.0, 0.0, 4.0);
  EXPECT_NEAR(filter.covariance()(2, 2), 1e-4 * 4.0, 1e-12);
  // The heading error spreads across the way driven next.
  filter.Predict(1.0, 0.0, 0.0);
  EXPECT_NEAR(filter.covariance()(1, 1), 0.01 * 3.0 + 4e-4, 1e-12);
  EXPECT_NEAR(filter.covariance()(1, 2), 4e-4, 1e-12);
}

TEST(Update, PositionPullsTowardsTheFixByTheVariances) {
  PoseFilter filter({});
  filter.Reset(State(0.0, 0.0, 0.0), Covariance::Identity() * 0.01);
  const Eigen::Vector2d lever(0.0, 0.0);
  filter.UpdatePosition(Eigen::Vector2d(0.2, 0.0), AntennaPositionJacobian(filter.state(), lever), 0.01);
  // Equal variances: half way, and half the variance.
  EXPECT_NEAR(filter.state()(0), 0.1, 1e-12);
  EXPECT_NEAR(filter.covariance()(0, 0), 0.005, 1e-12);
  EXPECT_NEAR(filter.state()(2), 0.0, 1e-12);
}

TEST(Update, KeepsACovariance) {
  PoseFilter filter({});
  Covariance covariance = Covariance::Identity() * 0.01;
  covariance(0, 2) = covariance(2, 0) = 0.005;
  filter.Reset(State(0.0, 0.0, 0.3), covariance);
  const Eigen::Vector2d lever(0.3, 0.0);
  for (int i = 0; i < 100; ++i) {
    filter.UpdatePosition(Eigen::Vector2d(0.01, -0.01), AntennaPositionJacobian(filter.state(), lever), 0.0004);
    filter.UpdateHeading(0.01, 0.004);
    filter.Predict(0.006, 0.001, 0.02);
  }
  // Symmetric and positive definite.
  EXPECT_TRUE(filter.covariance().isApprox(filter.covariance().transpose()));
  EXPECT_GT(filter.covariance().determinant(), 0.0);
  EXPECT_GT(filter.covariance().diagonal().minCoeff(), 0.0);
}

TEST(Update, TheLeverMakesTheHeadingObservable) {
  PoseFilter filter({});
  filter.Reset(State(0.0, 0.0, 0.0), Eigen::Vector3d(1e-6, 1e-6, 0.01).asDiagonal());
  // The antenna 0.5 m ahead shows up 0.05 m to the left: the body turned, not moved.
  const Eigen::Vector2d lever(0.5, 0.0);
  filter.UpdatePosition(Eigen::Vector2d(0.0, 0.05), AntennaPositionJacobian(filter.state(), lever), 1e-6);
  EXPECT_NEAR(filter.state()(2), 0.1, 0.01);
  EXPECT_NEAR(filter.state()(1), 0.0, 0.002);
}

TEST(Update, WithoutCorrectHeadingOnlyThePositionMoves) {
  PoseFilter filter({});
  Covariance covariance = Eigen::Vector3d(0.01, 0.01, 0.01).asDiagonal();
  covariance(1, 2) = covariance(2, 1) = 0.005;
  filter.Reset(State(0.0, 0.0, 0.0), covariance);
  const Eigen::Vector2d lever(0.5, 0.0);
  filter.UpdatePosition(Eigen::Vector2d(0.0, 0.05), AntennaPositionJacobian(filter.state(), lever), 1e-4, false);
  EXPECT_GT(filter.state()(1), 0.01);
  EXPECT_DOUBLE_EQ(filter.state()(2), 0.0);
  EXPECT_DOUBLE_EQ(filter.covariance()(2, 2), 0.01);
  EXPECT_LT(filter.covariance()(1, 1), 0.01);
  EXPECT_GT(filter.covariance().determinant(), 0.0);
}

TEST(Update, HeadingWrapsAcrossPi) {
  PoseFilter filter({});
  filter.Reset(State(0.0, 0.0, M_PI - 0.05), Covariance::Identity() * 0.01);
  filter.UpdateHeading(0.1, 1e-9);
  EXPECT_NEAR(filter.state()(2), -M_PI + 0.05, 1e-6);
}

TEST(Set, PositionAndHeadingDropTheirCorrelation) {
  PoseFilter filter({});
  Covariance covariance = Covariance::Identity() * 0.01;
  covariance(0, 2) = covariance(2, 0) = 0.005;
  filter.Reset(State(1.0, 2.0, 0.3), covariance);
  filter.SetPosition(3.0, 4.0, 0.0004);
  EXPECT_DOUBLE_EQ(filter.state()(0), 3.0);
  EXPECT_DOUBLE_EQ(filter.state()(2), 0.3);
  EXPECT_DOUBLE_EQ(filter.covariance()(0, 0), 0.0004);
  EXPECT_DOUBLE_EQ(filter.covariance()(0, 2), 0.0);
  EXPECT_DOUBLE_EQ(filter.covariance()(2, 2), 0.01);
  filter.SetHeading(4.0, 0.001);
  EXPECT_NEAR(filter.state()(2), 4.0 - 2 * M_PI, 1e-12);
  EXPECT_DOUBLE_EQ(filter.covariance()(2, 2), 0.001);
}

const FilterLearning kLearning{{0.002, 1e-5, 0.01}, {0.1, 0.003, 0.2}, {0.1, 5e-4, 0.15}};

// The errors to learn spread the predicted pose as the numeric derivative of the motion says.
TEST(Learning, PredictSpreadsThePoseByWhatIsNotKnownYet) {
  const double distance = 0.8, turn = 0.6, time = 2.0;
  const auto pose = [&](double offset, double way) {
    const double turned = turn - offset * time;
    const double mid = 0.4 + 0.5 * turned;
    return State(distance * (1.0 + way) * std::cos(mid), distance * (1.0 + way) * std::sin(mid), 0.4 + turned);
  };
  const FilterNoise none{0.0, 0.0};
  PoseFilter filter(none, kLearning);
  filter.Reset(State(0.0, 0.0, 0.4), Covariance::Zero());
  filter.Predict(distance, turn, time);
  EXPECT_LT((filter.state() - pose(0.0, 0.0)).norm(), 1e-12);
  const double h = 1e-6;
  const State by_offset = (pose(h, 0.0) - pose(-h, 0.0)) / (2 * h) * kLearning.gyro_offset.sigma;
  const State by_way = (pose(0.0, h) - pose(0.0, -h)) / (2 * h) * kLearning.way.sigma;
  const Covariance expected = by_offset * by_offset.transpose() + by_way * by_way.transpose();
  EXPECT_LT((filter.covariance() - expected).norm(), 1e-9);
}

TEST(Learning, APositionShortOfTheWayTeachesTheWayAndADistantOneNothing) {
  for (const double off : {-0.05, -1.0}) {
    PoseFilter filter(FilterNoise(), kLearning);
    filter.Reset(State::Zero(), Covariance::Identity() * 1e-4);
    filter.Predict(1.0, 0.0, 2.0);
    const AntennaJacobian jacobian = AntennaPositionJacobian(filter.state(), Eigen::Vector2d(0.1, 0.0));
    filter.UpdatePosition({off, 0.0}, jacobian, 4e-4, true, {0.5, 0.0});
    EXPECT_LT(filter.state()(0), 1.0 + 0.5 * off);
    if (off > -0.5) {
      EXPECT_LT(filter.way(), -0.03);
      EXPECT_GT(filter.delay(), 0.001);
    } else {
      EXPECT_EQ(filter.way(), 0.0);
      EXPECT_EQ(filter.delay(), 0.0);
    }
  }
}

TEST(Learning, NothingWithoutCorrectHeadingOrAnErrorToLearn) {
  for (const bool learn : {true, false}) {
    PoseFilter filter(FilterNoise(), learn ? kLearning : FilterLearning());
    filter.Reset(State::Zero(), Covariance::Identity() * 1e-4);
    filter.Predict(1.0, 0.2, 2.0);
    const AntennaJacobian jacobian = AntennaPositionJacobian(filter.state(), Eigen::Vector2d(0.1, 0.0));
    filter.UpdatePosition({-0.03, 0.02}, jacobian, 4e-4, !learn, {0.5, 0.0});
    EXPECT_EQ(filter.gyro_offset(), 0.0);
    EXPECT_EQ(filter.way(), 0.0);
    EXPECT_EQ(filter.delay(), 0.0);
  }
}

TEST(Learning, StaysWithinItsLimitAndIsHandedOver) {
  PoseFilter filter(FilterNoise(), kLearning);
  filter.Reset(State::Zero(), Covariance::Identity() * 1e-4);
  // 0.4 m of each m missing.
  for (int i = 0; i < 400; ++i) {
    filter.Predict(0.06, 0.0, 0.2);
    const AntennaJacobian jacobian = AntennaPositionJacobian(filter.state(), Eigen::Vector2d(0.1, 0.0));
    filter.UpdatePosition({0.036 * (i + 1) - filter.state()(0), 0.0}, jacobian, 4e-4, true, {0.3, 0.0});
  }
  EXPECT_DOUBLE_EQ(filter.way(), -0.2);
  EXPECT_LE(std::abs(filter.delay()), 0.15);
  filter.ForgetWay();
  EXPECT_EQ(filter.way(), 0.0);
  // 0.005 rad/s that the gyro shows too much, on a drive.
  for (int i = 0; i < 400; ++i) {
    filter.Predict(0.06, 0.001, 0.2);
    filter.UpdateHeading(-filter.state()(2), 1e-4);
  }
  const double learned = filter.gyro_offset();
  EXPECT_GT(learned, 0.002);
  filter.HandOverGyroOffset(0.25);
  EXPECT_NEAR(filter.gyro_offset(), 0.25 * learned, 1e-12);
}

}  // namespace

// Slip adds its m to the standard deviation of both axes and leaves the heading alone.
TEST(PoseFilter, SlipWidensThePositionByItsMetres) {
  PoseFilter filter{FilterNoise()};
  Covariance start = Covariance::Zero();
  start.diagonal() << 0.0004, 0.0009, 0.01;
  filter.Reset(State::Zero(), start);
  filter.Predict(0.0, 0.1, 0.0, 0.05);
  EXPECT_NEAR(std::sqrt(filter.covariance()(0, 0)), 0.02 + 0.05, 1e-12);
  EXPECT_NEAR(std::sqrt(filter.covariance()(1, 1)), 0.03 + 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(filter.covariance()(2, 2), 0.01);
  EXPECT_DOUBLE_EQ(filter.state()(0), 0.0);
  filter.Predict(0.0, 0.1, 0.0, 0.05);
  EXPECT_NEAR(std::sqrt(filter.covariance()(0, 0)), 0.02 + 0.10, 1e-12);
  // Without slip nothing changes.
  const Covariance before = filter.covariance();
  filter.Predict(0.0, 0.0, 0.0);
  EXPECT_EQ(filter.covariance(), before);
}
