#include <array>
#include <gtest/gtest.h>

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "mowbite_localization/estimator.h"

using namespace mowbite_localization;

namespace {

constexpr double kStep = 0.02;
constexpr double kDeg = M_PI / 180.0;

// A mower on a unicycle without faults unless set: gyro and wheels at 50 Hz, an RTK fix of the antenna with its
// velocity at 5 Hz. Durations that are multiples of 0.2 s keep the fixes at the end of a run.
class World {
 public:
  explicit World(const EstimatorConfig& config = {}, const Eigen::Vector2d& lever = Eigen::Vector2d(0.1, 0.0))
      : est(config), lever(lever) {}

  void Geometry() { est.SetAntennaOffset(lever(0), lever(1), t); }

  // 5.2 s at rest: the gyro calibrates, the fixes until then do not count.
  void Calibrate() {
    Run(5.2, 0.0, 0.0);
    EXPECT_TRUE(est.calibrated());
  }

  // Calibrated, and GNSS has set the estimate.
  void Ready() {
    Geometry();
    Calibrate();
    Run(3.4, 0.0, 0.0);
    EXPECT_TRUE(est.gps_valid());
  }

  // Calibrated, GNSS set, heading aligned by a short drive (fixes up to 0.2 s late included).
  void Aligned() {
    Ready();
    Run(1.4, 0.3, 0.0);
    EXPECT_TRUE(est.heading_valid());
    Run(0.4, 0.0, 0.0);
  }

  // Drives at speed (m/s) and turn rate (rad/s); returns how many steps moved the estimate.
  int Run(double seconds, double speed, double turn) {
    return Move(seconds, speed, turn, odom_scale * speed, odom_scale * turn);
  }

  // The wheels turn on the spot at wheel_turn (rad/s on a track of 0.4 m) and lose slip_left and slip_right of their
  // speed on the ground: the base turns less and moves along its heading, the wheels report neither.
  int Spin(double seconds, double wheel_turn, double slip_left, double slip_right) {
    const double left = -0.2 * wheel_turn * (1.0 - slip_left);
    const double right = 0.2 * wheel_turn * (1.0 - slip_right);
    return Move(seconds, (left + right) / 2, (right - left) / 0.4, 0.0, wheel_turn);
  }

  // Moves at speed and turn while the wheels report wheel_speed and wheel_turn.
  int Move(double seconds, double speed, double turn, double wheel_speed, double wheel_turn) {
    int moved = 0;
    for (long i = 0; i < std::lround(seconds / kStep); ++i) {
      t += kStep;
      const double mid = heading + 0.5 * turn * kStep;
      x += speed * kStep * std::cos(mid);
      y += speed * kStep * std::sin(mid);
      heading = WrapAngle(heading + turn * kStep);
      est.AddWheels(t, wheel_speed, wheel_turn);
      if (tilt) est.AddTilt(t, tilt->roll, tilt->pitch);
      if (est.AddImu(t, turn + gyro_bias)) moved++;
      const Eigen::Vector2d at = true_lever.value_or(lever);
      const Eigen::Vector2d velocity =
          AntennaPosition(State(0.0, 0.0, heading), Eigen::Vector2d(speed - turn * at(1), turn * at(0)));
      past_.push_back({t, AntennaPosition(Truth(), at), velocity});
      while (past_.size() > 200) past_.pop_front();
      if (++steps_ % 10 == 0 && gnss) Fix();
    }
    return moved;
  }

  // Somebody puts the mower down elsewhere: the sensors notice nothing.
  void Place(double nx, double ny, double nheading) {
    x = nx;
    y = ny;
    heading = nheading;
    past_.clear();
  }

  State Truth() const { return State(x, y, heading); }
  double HeadingError() const { return WrapAngle(est.pose().heading - heading); }
  double PositionError() const { return std::hypot(est.pose().x - x, est.pose().y - y); }
  // Of the estimate along the heading: positive ahead of the truth.
  double AlongError() const {
    return (est.pose().x - x) * std::cos(heading) + (est.pose().y - y) * std::sin(heading);
  }
  FixResult last() const { return results.empty() ? FixResult::kNotReady : results.back(); }

  Estimator est;
  Eigen::Vector2d lever;
  double t = 100.0;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double gyro_bias = 0.0;
  double odom_scale = 1.0;
  bool gnss = true;
  double gnss_delay = 0.0;
  double accuracy = 0.02;
  uint8_t solution = kSolutionRtkFixed;
  Eigen::Vector2d fix_offset = Eigen::Vector2d::Zero();
  // The receiver reports its velocity turned by this (rad), at the right speed.
  double course_error = 0.0;
  // The velocity is the chord of the antenna over this many s up to the fix (0: momentary), its window reported or not.
  double chord = 0.0;
  bool report_window = true;
  // The horizontal lever where the antenna really is (frame of base_link), if not lever; the tilt the IMU reports.
  std::optional<Eigen::Vector2d> true_lever;
  std::optional<Tilt> tilt;
  std::vector<FixResult> results;

 private:
  struct Past {
    double t;
    Eigen::Vector2d antenna;
    Eigen::Vector2d velocity;
  };

  void Fix() {
    // The newest moment at least gnss_delay old.
    const Past* then = &past_.back();
    for (auto it = past_.rbegin(); it != past_.rend(); ++it) {
      then = &*it;
      if (it->t <= t - gnss_delay + 1e-9) break;
    }
    GnssFix fix;
    fix.solution = solution;
    fix.accuracy = accuracy;
    fix.x = then->antenna(0) + fix_offset(0);
    fix.y = then->antenna(1) + fix_offset(1);
    fix.motion_valid = true;
    Eigen::Vector2d velocity = then->velocity;
    if (chord > 0.0) {
      const Past* from = then;
      for (const Past& p : past_) {
        if (p.t >= then->t - chord - 1e-9) {
          from = &p;
          break;
        }
      }
      if (from->t >= then->t) return;
      velocity = (then->antenna - from->antenna) / (then->t - from->t);
      if (report_window) fix.motion_window = then->t - from->t;
    }
    fix.motion_x = std::cos(course_error) * velocity(0) - std::sin(course_error) * velocity(1);
    fix.motion_y = std::sin(course_error) * velocity(0) + std::cos(course_error) * velocity(1);
    results.push_back(est.AddFix(fix, t));
  }

  long steps_ = 0;
  std::deque<Past> past_;
};

// L1: nothing is integrated before the gyro offset is known.
TEST(L1GyroCalibration, NothingMovesBeforeTheOffsetIsKnown) {
  World w;
  w.Geometry();
  w.gyro_bias = 0.01;
  EXPECT_EQ(w.Run(4.9, 0.0, 0.0), 0);
  EXPECT_FALSE(w.est.calibrated());
  EXPECT_EQ(w.last(), FixResult::kNotReady);
  w.Run(0.2, 0.0, 0.0);
  ASSERT_TRUE(w.est.calibrated());
  EXPECT_NEAR(w.est.gyro_offset(), 0.01, 1e-9);
  EXPECT_GT(w.Run(10.0, 0.0, 0.0), 490);
  EXPECT_NEAR(w.est.pose().heading, 0.0, 1e-9);
}

TEST(L1GyroCalibration, TurningWheelsStartItAgain) {
  World w;
  w.Geometry();
  w.Run(3.0, 0.2, 0.0);
  w.Run(4.9, 0.0, 0.0);
  EXPECT_FALSE(w.est.calibrated());
  w.Run(0.2, 0.0, 0.0);
  EXPECT_TRUE(w.est.calibrated());
}

TEST(L1GyroCalibration, ASingleNoiseSampleEndsItWithoutConfirmTime) {
  World w;
  w.Geometry();
  w.Run(3.0, 0.0, 0.0);
  w.Run(0.02, 0.05, 0.0);
  w.Run(2.2, 0.0, 0.0);
  EXPECT_FALSE(w.est.calibrated());
}

TEST(L1GyroCalibration, ASingleNoiseSampleDoesNotEndItWithConfirmTime) {
  EstimatorConfig config;
  config.motion_confirm_time = 0.1;
  World w(config);
  w.Geometry();
  w.Run(3.0, 0.0, 0.0);
  w.Run(0.02, 0.05, 0.0);
  w.Run(2.2, 0.0, 0.0);
  EXPECT_TRUE(w.est.calibrated());
}

TEST(L1GyroCalibration, MotionLongerThanTheConfirmTimeStartsItAgain) {
  EstimatorConfig config;
  config.motion_confirm_time = 0.1;
  World w(config);
  w.Geometry();
  w.Run(3.0, 0.0, 0.0);
  w.Run(0.2, 0.2, 0.0);
  w.Run(4.9, 0.0, 0.0);
  EXPECT_FALSE(w.est.calibrated());
  w.Run(0.2, 0.0, 0.0);
  EXPECT_TRUE(w.est.calibrated());
}

TEST(L1GyroCalibration, SkippedItTakesTheOffsetAndTheFirstSampleOnlyStarts) {
  EstimatorConfig config;
  config.gyro.skip_calibration = true;
  config.gyro.initial_offset = 0.01;
  Estimator est(config);
  double t = 1000.0;
  EXPECT_FALSE(est.AddImu(t, 0.11));
  EXPECT_TRUE(est.calibrated());
  int moved = 0;
  for (int i = 0; i < 50; ++i) moved += est.AddImu(t += kStep, 0.11);
  EXPECT_EQ(moved, 50);
  EXPECT_NEAR(est.pose().heading, 0.1, 1e-9);
}

// L1: without wheel reports nobody knows the mower stands, so the gyro offset is not measured and nothing moves.
TEST(L1GyroCalibration, NoWheelReportsNoCalibration) {
  Estimator est({});
  double t = 100.0;
  for (int i = 0; i < 1000; ++i) {
    t += kStep;
    EXPECT_FALSE(est.AddImu(t, 0.001));
  }
  EXPECT_FALSE(est.calibrated());
  // Wheel reports that stand, from now on: 5 s later the offset is known.
  for (int i = 0; i < 260; ++i) {
    t += kStep;
    est.AddWheels(t, 0.0, 0.0);
    est.AddImu(t, 0.001);
  }
  EXPECT_TRUE(est.calibrated());
  EXPECT_NEAR(est.gyro_offset(), 0.001, 1e-9);
}

// L2: each gyro sample moves the estimate by the wheel speed along the heading.
TEST(L2Prediction, StraightAndAQuarterCircle) {
  World w;
  w.Geometry();
  w.Calibrate();
  w.gnss = false;
  w.Run(5.0, 0.2, 0.0);
  EXPECT_NEAR(w.est.pose().x, w.x, 1e-9);
  EXPECT_NEAR(w.est.pose().y, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(w.est.speed(), 0.2);
  w.Run(5.0, 0.2, M_PI / 10);
  EXPECT_NEAR(w.est.pose().heading, M_PI / 2, 1e-9);
  EXPECT_NEAR(w.est.pose().x, w.x, 1e-9);
  EXPECT_NEAR(w.est.pose().y, w.y, 1e-9);
  EXPECT_NEAR(w.est.turn_rate(), M_PI / 10, 1e-12);
}

TEST(L2Prediction, TheWheelScaleOfTheGeometryCorrectsTheDriversSpeed) {
  // The driver computes with 1000 ticks per m, the wheels really make 940: its speeds are 1000/940 too slow.
  World w;
  w.Geometry();
  w.Calibrate();
  w.gnss = false;
  w.odom_scale = 0.94;
  w.est.SetWheelScale(1000.0, 940.0);
  EXPECT_NEAR(w.est.wheel_scale(), 1000.0 / 940.0, 1e-12);
  w.Run(5.0, 0.2, 0.0);
  EXPECT_NEAR(w.est.pose().x, w.x, 1e-9);
  EXPECT_NEAR(w.est.speed(), 0.2, 1e-12);
  // Unknown or nonsense values count as 1.
  const std::vector<std::pair<double, double>> wrong = {{0.0, 940.0}, {1000.0, 0.0}, {-1.0, 940.0}, {NAN, 940.0}};
  for (const auto& [driver, geometry] : wrong) {
    w.est.SetWheelScale(driver, geometry);
    EXPECT_DOUBLE_EQ(w.est.wheel_scale(), 1.0);
  }
}

TEST(L2Prediction, AStaleWheelSpeedCountsAsZero) {
  Estimator est({});
  double t = 100.0;
  for (int i = 0; i < 300; ++i) {
    est.AddWheels(t += kStep, 0.0, 0.0);
    est.AddImu(t, 0.0);
  }
  ASSERT_TRUE(est.calibrated());
  est.AddWheels(t, 0.3, 0.0);
  for (int i = 0; i < 100; ++i) est.AddImu(t += kStep, 0.0);
  // 0.5 s at 0.3 m/s, then nothing.
  EXPECT_NEAR(est.pose().x, 0.15, 0.3 * kStep + 1e-9);
}

TEST(L2Prediction, GapsNanAndTimeGoingBackAreNotIntegrated) {
  Estimator est({});
  double t = 100.0;
  // Standing wheels for the calibration only, so that nothing is held afterwards.
  for (int i = 0; i < 300; ++i) {
    if (i < 260) est.AddWheels(t + kStep, 0.0, 0.0);
    est.AddImu(t += kStep, 0.0);
  }
  ASSERT_TRUE(est.calibrated());
  t += 0.6;
  EXPECT_FALSE(est.AddImu(t, 1.0));
  EXPECT_FALSE(est.AddImu(t + kStep, std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(est.AddImu(t - 1.0, 1.0));
  EXPECT_DOUBLE_EQ(est.pose().heading, 0.0);
  EXPECT_TRUE(est.AddImu(t - 1.0 + kStep, 1.0));
  EXPECT_NEAR(est.pose().heading, kStep, 1e-12);
  est.AddWheels(t, std::numeric_limits<double>::quiet_NaN(), 0.0);
  EXPECT_TRUE(est.AddImu(t - 1.0 + 2 * kStep, 1.0));
  EXPECT_DOUBLE_EQ(est.pose().x, 0.0);
}

TEST(L2Prediction, TheHeadingStaysWrapped) {
  World w;
  w.Geometry();
  w.Calibrate();
  w.Run(10.0, 0.0, 1.0);
  EXPECT_GT(w.est.pose().heading, -M_PI);
  EXPECT_LE(w.est.pose().heading, M_PI);
  EXPECT_NEAR(w.HeadingError(), 0.0, 1e-9);
}

// L3: only RTK fixed fixes within the limit count, with GNSS on and the antenna offset known.
TEST(L3FixesThatCount, NeedCalibrationGeometryAndGnssOn) {
  World w;
  w.Calibrate();
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNoGeometry);
  w.Geometry();
  w.est.SetGpsEnabled(false);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kDisabled);
  EXPECT_FALSE(w.est.RecentGps(w.t));
  w.est.SetGpsEnabled(true);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kRestarted);
  w.accuracy = 0.15;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInaccurate);
  GnssFix fix;
  fix.solution = kSolutionRtkFloat;
  fix.accuracy = 0.02;
  EXPECT_EQ(w.est.AddFix(fix, w.t), FixResult::kNotFixed);
}

// Where RTK float counts, it sets and corrects the position like fixed, but never the heading.
TEST(L3FixesThatCount, RtkFloatStartsNothing) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.08;
  w.x = 10.0;
  w.Geometry();
  w.Calibrate();
  w.Run(5.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  EXPECT_FALSE(w.est.gps_valid());
  // Nor after RTK fixed was gone for restart_gap: the warmup is one of RTK fixed.
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.Run(3.4, 0.0, 0.0);
  EXPECT_TRUE(w.est.gps_valid());
  w.gnss = false;
  w.Run(config.gate.restart_gap + 0.2, 0.0, 0.0);
  w.gnss = true;
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.08;
  w.Run(3.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  EXPECT_FALSE(w.est.OnFloat());
  w.accuracy = 0.15;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInaccurate);
}

TEST(L3FixesThatCount, RtkFloatBridgesThePositionAndLeavesTheHeading) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  const double heading = w.est.pose().heading;
  // 4 cm beside on a straight drive: the position follows, a heading that followed too would turn.
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.05;
  w.fix_offset = Eigen::Vector2d(0.0, 0.04);
  w.Run(10.0, 0.3, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_TRUE(w.est.OnFloat());
  EXPECT_GT(w.est.pose().y, 0.02);
  EXPECT_NEAR(w.est.pose().heading, heading, 1e-9);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.05, 0.02);
}

TEST(L3FixesThatCount, AnRtkFixedThatAgreesAfterFloatTakesThePositionBack) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  // At rest float pulls the estimate to where it says, 8 cm beside, and the filter grows sure of it.
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.fix_offset = Eigen::Vector2d(0.0, 0.08);
  w.Run(30.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_GT(w.PositionError(), 0.06);
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.fix_offset = Eigen::Vector2d::Zero();
  w.results.clear();
  // The first one takes nearly all of it back, and the estimate does not claim more than that fix.
  while (w.results.empty()) w.Run(0.02, 0.0, 0.0);
  EXPECT_LT(w.PositionError(), 0.015);
  EXPECT_GE(w.est.PositionAccuracy(w.t), 0.02 - 1e-9);
  w.Run(0.5, 0.0, 0.0);
  EXPECT_EQ(std::count(w.results.begin(), w.results.end(), FixResult::kFused), static_cast<long>(w.results.size()));
  EXPECT_FALSE(w.est.OnFloat());
  EXPECT_LT(w.PositionError(), 0.005);
  EXPECT_FALSE(w.est.TakeJump());
}

TEST(L3FixesThatCount, AfterFloatAnRtkFixedCountsWithinWhatFloatSaidOfItself) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.Run(30.0, 0.0, 0.0);
  ASSERT_TRUE(w.est.OnFloat());
  // 15 cm beside: more than a filter sure of float would let pass, well within 0.06 m of float itself.
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.fix_offset = Eigen::Vector2d(0.0, 0.15);
  w.results.clear();
  while (w.results.empty()) w.Run(0.02, 0.0, 0.0);
  EXPECT_EQ(w.results, std::vector<FixResult>{FixResult::kFused});
  EXPECT_FALSE(w.est.OnFloat());
  EXPECT_GT(w.PositionError(), 0.12);
  // Farther than max_position_accuracy: told as a jump.
  const auto jump = w.est.TakeJump();
  ASSERT_TRUE(jump);
  EXPECT_EQ(jump->reason, WarmupReason::kGap);
  EXPECT_NEAR(jump->distance(), 0.14, 0.03);
}

TEST(L3FixesThatCount, AWrongRtkFixedAfterFloatIsNotTakenAtOnce) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.Run(55.0, 0.0, 0.0);
  ASSERT_TRUE(w.est.OnFloat());
  // Half a metre beside an estimate that rests on float: one RTK fixed alone moves nothing, but float counts no more.
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.fix_offset = Eigen::Vector2d(0.0, 0.5);
  w.results.clear();
  while (w.results.empty()) w.Run(0.02, 0.0, 0.0);
  EXPECT_EQ(w.results, std::vector<FixResult>{FixResult::kContradicting});
  EXPECT_TRUE(w.est.OnFloat());
  EXPECT_LT(w.PositionError(), 0.02);
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.fix_offset = Eigen::Vector2d(0.0, 0.5);
  // Fixes that stay there set the position as after any contradiction, and the jump is told.
  for (int i = 0; i < 200 && w.last() != FixResult::kContradictionReset; ++i) w.Run(0.02, 0.0, 0.0);
  ASSERT_EQ(w.last(), FixResult::kContradictionReset);
  EXPECT_FALSE(w.est.OnFloat());
  const auto jump = w.est.TakeJump();
  ASSERT_TRUE(jump);
  EXPECT_NEAR(jump->distance(), 0.5, 0.03);
  // That RTK fixed was taken: float has its whole time again.
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.Run(10.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_TRUE(w.est.OnFloat());
}

// Every fix is near the estimate the ones before it moved.
TEST(L3FixesThatCount, AWanderingRtkFloatEndsBeforeItIsFarOff) {
  for (const double wander : {0.005, 0.01, 0.02, 0.05}) {
    SCOPED_TRACE(wander);
    EstimatorConfig config;
    config.gate.float_counts = true;
    World w(config);
    w.Aligned();
    w.solution = kSolutionRtkFloat;
    w.accuracy = 0.05;
    double worst = 0.0;
    for (int i = 0; i < 580; ++i) {
      w.fix_offset.y() += 0.1 * wander;
      w.Run(0.1, 0.3, 0.0);
      worst = std::max(worst, w.PositionError());
    }
    EXPECT_LT(worst, kFloatMaxPull + 0.02);
    EXPECT_EQ(w.last(), FixResult::kNotFixed);
    // From there on the accuracy tells that nothing counts.
    EXPECT_GT(w.est.PositionAccuracy(w.t), 0.2);
  }
}

// One noisy fix is left out, the good ones after it count again.
TEST(L3FixesThatCount, OneRtkFloatTooFarOffDoesNotEndTheRest) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.09;
  w.Run(5.0, 0.3, 0.0);
  ASSERT_EQ(w.last(), FixResult::kFused);
  w.fix_offset = Eigen::Vector2d(0.0, kFloatMaxPull + 0.02);
  w.results.clear();
  while (w.results.empty()) w.Run(0.02, 0.3, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(1.0, 0.3, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_LT(w.PositionError(), 0.02);
}

// Noise around the right place adds up to nothing.
TEST(L3FixesThatCount, ASteadyRtkFloatGoesOnForItsWholeTime) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  for (int i = 0; i < 59; ++i) {
    w.fix_offset.y() = i % 2 == 0 ? 0.08 : -0.08;
    w.Run(1.0, 0.3, 0.0);
    ASSERT_EQ(w.last(), FixResult::kFused) << i;
  }
  EXPECT_LT(w.PositionError(), 0.1);
}

TEST(L3FixesThatCount, AnAntennaMovedAtRestIsNotPlacedBehindRtkFloat) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.Run(5.0, 0.0, 0.0);
  ASSERT_TRUE(w.est.OnFloat());
  const double x = w.est.pose().x;
  const double y = w.est.pose().y;
  w.est.SetAntennaOffset(0.3, 0.1, w.t);
  EXPECT_DOUBLE_EQ(w.est.pose().x, x);
  EXPECT_DOUBLE_EQ(w.est.pose().y, y);
}

TEST(L3FixesThatCount, RtkFloatNeverTakesTheEstimateAway) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  // As far off as an outlier it does not count at all.
  w.fix_offset = Eigen::Vector2d(8.0, 0.0);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  w.fix_offset = Eigen::Vector2d(0.0, 0.3);
  w.Run(4.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kContradicting);
  EXPECT_EQ(std::count(w.results.begin(), w.results.end(), FixResult::kContradictionReset), 0);
  EXPECT_FALSE(w.est.OnFloat());
  EXPECT_LT(w.PositionError(), 0.02);
  // Nor one that is far off, however long: no warmup starts on it.
  w.fix_offset = Eigen::Vector2d(8.0, 0.0);
  w.Run(4.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  EXPECT_TRUE(w.est.gps_valid());
  EXPECT_LT(w.PositionError(), 0.02);
}

TEST(L3FixesThatCount, AnRtkFixedFarFromAnEstimateOnFloatEndsFloat) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.Run(1.0, 0.0, 0.0);
  EXPECT_TRUE(w.est.OnFloat());
  // One RTK fixed 8 m away is an outlier; float in between must not keep it one for good.
  w.solution = kSolutionRtkFixed;
  w.accuracy = 0.02;
  w.fix_offset = Eigen::Vector2d(8.0, 0.0);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kOutlier);
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.06;
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
}

TEST(L3FixesThatCount, RtkFloatIsMarkedLimitedAndNoReference) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Ready();
  EXPECT_FALSE(w.est.OnFloat());
  EXPECT_LT(w.est.PositionAccuracyAtHeading(w.t), kFloatMinAccuracy);
  EXPECT_TRUE(w.est.SetHeading(0.0, w.t).has_value());
  w.solution = kSolutionRtkFloat;
  w.accuracy = 0.02;
  w.Run(1.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_TRUE(w.est.OnFloat());
  EXPECT_GE(w.est.PositionAccuracyAtHeading(w.t), kFloatMinAccuracy);
  EXPECT_FALSE(w.est.SetHeading(0.0, w.t).has_value());
  w.Run(kFloatMaxTime, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kNotFixed);
  // One RTK fixed that the estimate takes, and float may bridge anew.
  w.solution = kSolutionRtkFixed;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_FALSE(w.est.OnFloat());
  EXPECT_TRUE(w.est.SetHeading(0.0, w.t).has_value());
  w.solution = kSolutionRtkFloat;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
}

TEST(L3FixesThatCount, TheTimeOfFloatRunsOnlyWhileNoRtkFixedIsTaken) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  // RTK fixed and a float that does not agree take turns for longer than float may bridge.
  for (int i = 0; i < 160; ++i) {
    w.solution = kSolutionRtkFixed;
    w.accuracy = 0.02;
    w.fix_offset = Eigen::Vector2d::Zero();
    w.Run(0.2, 0.0, 0.0);
    ASSERT_EQ(w.last(), FixResult::kFused);
    w.solution = kSolutionRtkFloat;
    w.accuracy = 0.06;
    w.fix_offset = Eigen::Vector2d(0.0, 0.3);
    w.Run(0.2, 0.0, 0.0);
    ASSERT_EQ(w.last(), FixResult::kContradicting);
  }
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_TRUE(w.est.OnFloat());
}

// L4: a warmup of the first fix and ten more, then GNSS sets the estimate.
TEST(L4Warmup, ThenGnssSetsTheEstimate) {
  EstimatorConfig config;
  config.gate.warmup_time = 0.0;
  World w(config, Eigen::Vector2d(0.3, 0.0));
  w.x = 10.0;
  w.y = 20.0;
  w.Geometry();
  // The fix right after the calibration starts the warmup.
  w.Calibrate();
  EXPECT_EQ(w.last(), FixResult::kRestarted);
  w.Run(2.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kWarmup);
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  EXPECT_TRUE(w.est.RecentGps(w.t));
  EXPECT_NEAR(w.est.pose().x, 0.0, 1e-9);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInitialized);
  // base_link behind the antenna, by the heading of the estimate (east, as the truth).
  EXPECT_NEAR(w.est.pose().x, 10.0, 1e-9);
  EXPECT_NEAR(w.est.pose().y, 20.0, 1e-9);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02, 1e-9);
  EXPECT_FALSE(w.est.TakeJump());
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
}

TEST(L4Warmup, FiveSecondsWithoutAFixStartIt) {
  World w;
  w.Ready();
  w.gnss = false;
  w.Run(5.0, 0.0, 0.0);
  w.gnss = true;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kRestarted);
  EXPECT_FALSE(w.est.gps_valid());
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
}

// L5 and L6: outliers are dropped; the eleventh in a row starts a warmup that ends in a jump.
TEST(L5Outliers, AreDroppedUntilTheEleventhAndThenAJump) {
  EstimatorConfig config;
  config.gate.warmup_time = 0.0;
  World w(config);
  w.x = 10.0;
  w.y = 20.0;
  w.Ready();
  const Pose2 before = w.est.pose();
  w.fix_offset = Eigen::Vector2d(6.0, 0.0);
  w.Run(2.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kOutlier);
  EXPECT_DOUBLE_EQ(w.est.pose().x, before.x);
  EXPECT_TRUE(w.est.gps_valid());
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kOutlierReset);
  EXPECT_FALSE(w.est.gps_valid());
  EXPECT_FALSE(w.est.TakeJump());
  w.Run(2.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInitialized);
  const auto jump = w.est.TakeJump();
  ASSERT_TRUE(jump);
  EXPECT_EQ(jump->reason, WarmupReason::kOutliers);
  EXPECT_NEAR(jump->from_x, 10.0, 1e-6);
  EXPECT_NEAR(jump->to_x, 16.0, 1e-6);
  EXPECT_NEAR(jump->distance(), 6.0, 1e-6);
  EXPECT_FALSE(w.est.TakeJump());
}

// L5: carried by hand less than an outlier's distance while the heading is valid: the fixes contradict the
// covariance, the fifth in a row sets the position onto GNSS as a jump.
TEST(L5Outliers, ContradictingFixesSetThePositionAfterThreeSeconds) {
  World w;
  w.Aligned();
  w.Run(20.0, 0.0, 0.0);
  const Pose2 before = w.est.pose();
  w.Place(w.x - 2.0, w.y + 0.5, w.heading);
  w.Run(3.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kContradicting);
  EXPECT_DOUBLE_EQ(w.est.pose().x, before.x);
  EXPECT_FALSE(w.est.TakeJump());
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kContradictionReset);
  EXPECT_LT(w.PositionError(), 0.03);
  EXPECT_TRUE(w.est.gps_valid());
  EXPECT_TRUE(w.est.heading_valid());
  // The fix, and the loosened heading over the lever of 0.1 m.
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02 + EstimatorConfig().disturbed_heading_sigma * 0.1, 1e-9);
  // Without that part, for the reference check on a station that sets the heading.
  EXPECT_NEAR(w.est.PositionAccuracyAtHeading(w.t), 0.02, 1e-9);
  const auto jump = w.est.TakeJump();
  ASSERT_TRUE(jump);
  EXPECT_EQ(jump->reason, WarmupReason::kOutliers);
  EXPECT_NEAR(jump->distance(), std::hypot(2.0, 0.5), 0.03);
  w.Run(1.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
}

// G7: the second RTK fixed in a row that the estimate does not take puts its position in doubt until one is taken.
TEST(L5Outliers, FixesInARowThatDisagreePutThePositionInDoubt) {
  for (const double off : {0.3, 4.5, 8.0}) {
    World w;
    w.Aligned();
    w.Run(20.0, 0.3, 0.0);
    ASSERT_LT(w.est.PositionAccuracy(w.t), 0.1) << off;
    w.fix_offset = Eigen::Vector2d(-off, 0.0);
    // A single one that is dropped says nothing.
    w.Run(0.2, 0.3, 0.0);
    EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << off;
    w.Run(0.2, 0.3, 0.0);
    EXPECT_NEAR(w.est.PositionAccuracy(w.t), off, 0.1) << off;
    EXPECT_NEAR(w.est.PositionAccuracyAtHeading(w.t), off, 0.1) << off;
    // Agreeing again, it is as good as before.
    w.fix_offset = Eigen::Vector2d::Zero();
    w.Run(0.2, 0.3, 0.0);
    EXPECT_EQ(w.last(), FixResult::kFused) << off;
    EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << off;
  }
}

// Wheels that turn while the base stands, falls behind them or slides back slowly: the position goes with RTK fixed,
// without doubt or jump, so that the follower sees a mower that is stuck. Only the first fix that shows it is dropped.
TEST(L5Outliers, WheelsThatSlipAreNoDoubtInTheFixes) {
  for (const double share : {-0.2, 0.0, 0.5}) {
    for (const double speed : {-0.3, 0.3, 0.55}) {
      World w;
      w.Aligned();
      w.Run(20.0, speed, 0.0);
      int dropped = 0;
      double worst = 0.0;
      for (int i = 0; i < 500; i++) {
        w.Move(kStep, share * speed, 0.0, speed, 0.0);
        dropped += i % 10 == 9 && w.last() != FixResult::kFused;
        EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << speed << " " << share << " " << i;
        worst = std::max(worst, w.PositionError());
      }
      EXPECT_LE(dropped, 1) << speed << " " << share;
      // At most what a fix may be off to be fused, and what the wheels claim too much until the second one after it.
      EXPECT_LT(worst, 0.1 + 0.4 * (1.0 - share) * std::abs(speed)) << speed << " " << share;
      EXPECT_FALSE(w.est.TakeJump()) << speed << " " << share;
      EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg) << speed << " " << share;
    }
  }
}

// Slip with a fix missing meanwhile is none either.
TEST(L5Outliers, WheelsThatSlipWhileAFixIsMissingAreNoDoubt) {
  for (const double speed : {0.3, 0.55}) {
    World w;
    w.Aligned();
    w.Run(20.0, speed, 0.0);
    w.gnss = false;
    w.Move(0.2, 0.0, 0.0, speed, 0.0);
    w.gnss = true;
    for (int i = 0; i < 100; i++) {
      w.Move(kStep, 0.0, 0.0, speed, 0.0);
      EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << speed << " " << i;
    }
    EXPECT_FALSE(w.est.TakeJump()) << speed;
  }
}

// G7: fixes set back along the way that keep up with the mower from there are a jump, not slip, however short: the
// second one puts the position in doubt, also after a pause of the fixes, and where the way of the mower meets them.
TEST(L5Outliers, FixesSetBackAreNoSlip) {
  for (const double speed : {0.3, 0.55}) {
    for (const double back : {0.13, 0.15, 0.2, 0.25, 0.4}) {
      for (const double pause : {0.0, 0.2, 0.6, 1.0}) {
        // After a longer pause the estimate is no surer than that itself.
        if (pause > 0.2 && back < 0.2) continue;
        World w;
        w.Aligned();
        w.Run(20.0, speed, 0.0);
        w.gnss = false;
        w.Run(pause, speed, 0.0);
        w.gnss = true;
        w.fix_offset = Eigen::Vector2d(-back, 0.0);
        w.Run(0.4, speed, 0.0);
        EXPECT_EQ(w.last(), FixResult::kContradicting) << speed << " " << back << " " << pause;
        EXPECT_NEAR(w.est.PositionAccuracy(w.t), back, 0.03) << speed << " " << back << " " << pause;
        w.Run(2.6, speed, 0.0);
        EXPECT_EQ(w.last(), FixResult::kContradicting) << speed << " " << back << " " << pause;
        w.Run(0.2, speed, 0.0);
        EXPECT_EQ(w.last(), FixResult::kContradictionReset) << speed << " " << back << " " << pause;
        EXPECT_TRUE(w.est.TakeJump()) << speed << " " << back << " " << pause;
      }
    }
  }
}

// G7: the noise of the second one may make it fall short as well. No slip either where they lie behind the last fix
// before the pause, or where the pause was long.
TEST(L5Outliers, FixesSetBackAfterAPauseAreNoSlipByTheirNoise) {
  struct Case {
    double pause;
    double back;
  };
  for (const double speed : {0.3, 0.55}) {
    for (const Case& c : {Case{0.2, 0.4 * speed + 0.06}, Case{0.6, 0.2}}) {
      World w;
      w.Aligned();
      w.Run(20.0, speed, 0.0);
      w.gnss = false;
      w.Run(c.pause, speed, 0.0);
      w.gnss = true;
      w.fix_offset = Eigen::Vector2d(-c.back, 0.0);
      w.Run(0.2, speed, 0.0);
      w.fix_offset = Eigen::Vector2d(-c.back - 0.015, 0.0);
      w.Run(0.2, speed, 0.0);
      EXPECT_EQ(w.last(), FixResult::kContradicting) << speed << " " << c.pause;
      EXPECT_NEAR(w.est.PositionAccuracy(w.t), c.back, 0.03) << speed << " " << c.pause;
    }
  }
}

// A single fix that lies back on the way of the mower, wrong or late, is dropped like any other wrong one.
TEST(L5Outliers, OneFixBackOnTheWayIsNoSlip) {
  for (const double speed : {0.3, 0.55}) {
    for (const bool late : {false, true}) {
      World w;
      w.Aligned();
      w.Run(20.0, speed, 0.0);
      if (late) {
        w.gnss_delay = 0.12 / speed;
      } else {
        w.fix_offset = Eigen::Vector2d(-0.15, 0.0);
      }
      w.Run(0.2, speed, 0.0);
      EXPECT_EQ(w.last(), FixResult::kContradicting) << speed << " " << late;
      w.gnss_delay = 0.0;
      w.fix_offset.setZero();
      for (int i = 0; i < 100; i++) {
        w.Run(kStep, speed, 0.0);
        EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << speed << " " << late << " " << i;
        EXPECT_LT(w.PositionError(), 0.03) << speed << " " << late << " " << i;
      }
      EXPECT_FALSE(w.est.TakeJump()) << speed << " " << late;
    }
  }
}

// RTK fixed that is wrong for a short time while the mower stops for it: the position is in doubt and stays.
TEST(L5Outliers, WrongFixesForTwoSecondsMoveNothing) {
  for (const double off : {0.2, 0.5, 4.0}) {
    World w;
    w.Aligned();
    w.Run(20.0, 0.3, 0.0);
    w.fix_offset = Eigen::Vector2d(0.6, 0.8) * off;
    w.Run(0.4, 0.3, 0.0);
    w.Run(1.6, 0.0, 0.0);
    EXPECT_GT(w.est.PositionAccuracy(w.t), 0.1) << off;
    w.fix_offset = Eigen::Vector2d::Zero();
    w.Run(0.2, 0.0, 0.0);
    EXPECT_EQ(w.last(), FixResult::kFused) << off;
    EXPECT_LT(w.est.PositionAccuracy(w.t), 0.1) << off;
    EXPECT_LT(w.PositionError(), 0.03) << off;
    EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg) << off;
    EXPECT_FALSE(w.est.TakeJump()) << off;
  }
}

// One wrong fix, a gap and a few wrong ones after it are no row of three seconds.
TEST(L5Outliers, WrongFixesAroundAGapMoveNothing) {
  World w;
  w.Aligned();
  w.Run(5.0, 0.3, 0.0);
  w.Run(1.0, 0.0, 0.0);
  w.results.clear();
  w.fix_offset = {0.3, 0.4};
  w.Run(0.2, 0.0, 0.0);
  w.gnss = false;
  w.Run(4.0, 0.0, 0.0);
  w.gnss = true;
  w.Run(1.0, 0.0, 0.0);
  EXPECT_EQ(std::count(w.results.begin(), w.results.end(), FixResult::kContradicting), 6);
  EXPECT_LT(w.PositionError(), 0.02);
  // Right ones that come seldom set the position as well: each gap counts 1 s.
  w.results.clear();
  for (int i = 0; i < 6 && w.last() != FixResult::kContradictionReset; ++i) {
    w.gnss = false;
    w.Run(1.8, 0.0, 0.0);
    w.gnss = true;
    w.Run(0.2, 0.0, 0.0);
  }
  EXPECT_EQ(w.last(), FixResult::kContradictionReset);
}

// Set aside by just the distance of an outlier the fixes are now one, now contradicting: they set the position as soon.
TEST(L5Outliers, FixesAroundTheDistanceOfAnOutlierSetThePosition) {
  World w;
  w.Aligned();
  w.Run(5.0, 0.3, 0.0);
  w.Run(1.0, 0.0, 0.0);
  w.results.clear();
  for (int i = 0; i < 50 && w.last() != FixResult::kContradictionReset; ++i) {
    w.fix_offset = {0.0, i % 2 ? 4.98 : 5.02};
    w.Run(0.2, 0.0, 0.0);
  }
  EXPECT_EQ(w.last(), FixResult::kContradictionReset);
  EXPECT_LE(w.results.size(), 40u);
  EXPECT_NE(std::count(w.results.begin(), w.results.end(), FixResult::kOutlier), 0);
}

// Wrong fixes that do not mean one place move nothing, however long they come.
TEST(L5Outliers, WrongFixesHereAndThereMoveNothing) {
  const std::vector<std::vector<Eigen::Vector2d>> cases = {{{1.0, 0.0}, {0.0, 6.0}},
                                                           {{1.0, 0.0}, {-1.0, 0.5}, {0.5, 1.5}},
                                                           {{2.0, 0.0}, {2.5, 0.0}, {0.0, 6.0}, {3.0, 0.0}}};
  for (size_t c = 0; c < cases.size(); ++c) {
    World w;
    w.Aligned();
    w.Run(5.0, 0.3, 0.0);
    w.Run(1.0, 0.0, 0.0);
    w.results.clear();
    for (int i = 0; i < 40; ++i) {
      w.fix_offset = cases[c][i % cases[c].size()];
      w.Run(0.2, 0.0, 0.0);
    }
    EXPECT_NE(std::count(w.results.begin(), w.results.end(), FixResult::kContradicting), 0) << c;
    EXPECT_LT(w.PositionError(), 0.02) << c;
    EXPECT_FALSE(w.est.TakeJump()) << c;
  }
}

TEST(L5Outliers, AFixWithoutATimeDoesNotCount) {
  World w;
  w.Aligned();
  GnssFix fix;
  fix.solution = kSolutionRtkFixed;
  fix.accuracy = 0.02;
  EXPECT_EQ(w.est.AddFix(fix, std::numeric_limits<double>::quiet_NaN()), FixResult::kNotReady);
  w.Run(1.0, 0.3, 0.0);
  EXPECT_LT(w.PositionError(), 0.02);
}

TEST(L5Outliers, SingleContradictionsAndSmallOnesAreNoJump) {
  World w;
  w.Aligned();
  w.Run(20.0, 0.0, 0.0);
  const Pose2 before = w.est.pose();
  w.fix_offset = Eigen::Vector2d(0.5, 0.0);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kContradicting);
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  for (int i = 0; i < 4; i++) {
    w.fix_offset = Eigen::Vector2d(0.5, 0.0);
    w.Run(0.2 * 4, 0.0, 0.0);
    w.fix_offset = Eigen::Vector2d::Zero();
    w.Run(0.2, 0.0, 0.0);
  }
  EXPECT_FALSE(w.est.TakeJump());
  EXPECT_NEAR(w.est.pose().x, before.x, 0.01);
  w.fix_offset = Eigen::Vector2d(0.08, 0.0);
  w.Run(2.0, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_FALSE(w.est.TakeJump());
}

TEST(L6Jumps, AfterAGapOnlyIfTheEstimateMoved) {
  World w;
  w.Ready();
  w.gnss = false;
  w.Run(6.0, 0.0, 0.0);
  w.gnss = true;
  w.Run(2.4, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInitialized);
  EXPECT_FALSE(w.est.TakeJump());
  // The wheels report half the way: 1 m driven, 0.5 m counted.
  w.gnss = false;
  w.odom_scale = 0.5;
  w.Run(6.0, 1.0 / 6.0, 0.0);
  w.odom_scale = 1.0;
  w.gnss = true;
  w.Run(3.4, 0.0, 0.0);
  const auto jump = w.est.TakeJump();
  ASSERT_TRUE(jump);
  EXPECT_EQ(jump->reason, WarmupReason::kGap);
  EXPECT_NEAR(jump->distance(), 0.5, 0.01);
}

// L7: the accuracy of the last fix grows with the way and the time and expires after gps_timeout. The antenna on
// base_link and a heading: the spread of the estimate stays below it.
TEST(L7Accuracy, GrowsWithWayAndTime) {
  World w({}, Eigen::Vector2d::Zero());
  w.Aligned();
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02, 1e-9);
  w.gnss = false;
  w.Run(2.0, 0.0, 0.0);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02 + 0.02, 1e-9);
  w.Run(2.0, 0.3, 0.0);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02 + 0.04 + 0.03, 1e-9);
  // Backwards counts the same.
  w.Run(0.6, -0.3, 0.0);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02 + 0.046 + 0.039, 1e-9);
  w.gnss = true;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kFused);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02, 1e-9);
}

// L7: on a slope the way counts more, none below slope_start, all of it from slope_full; the filter stays as on level.
TEST(L7Accuracy, GrowsFasterOnASlope) {
  EstimatorConfig config;
  config.accuracy.slope_growth_per_m = 0.1;
  const auto drive = [&](double roll, double pitch) {
    World w(config, Eigen::Vector2d::Zero());
    w.Aligned();
    w.tilt = Tilt{roll, pitch};
    w.gnss = false;
    w.Run(2.0, 0.3, 0.0);
    return std::pair(w.est.PositionAccuracy(w.t), std::sqrt(w.est.covariance()(0, 0)));
  };
  const auto [level, level_spread] = drive(0.0, 0.0);
  EXPECT_NEAR(level, 0.02 + 0.03 + 0.02, 1e-9);
  EXPECT_NEAR(drive(3.0 * kDeg, 0.0).first, level, 1e-9);
  // 0.6 m: half of 0.1 per m at 7.5 degrees, all of it at 11 and beyond, whichever way the slope falls.
  EXPECT_NEAR(drive(7.5 * kDeg, 0.0).first, level + 0.03, 1e-6);
  EXPECT_NEAR(drive(0.0, -11.0 * kDeg).first, level + 0.06, 1e-6);
  const auto [steep, steep_spread] = drive(-15.0 * kDeg, 0.0);
  EXPECT_NEAR(steep, level + 0.06, 1e-6);
  EXPECT_NEAR(steep_spread, level_spread, 1e-9);
}

TEST(L7Accuracy, ExpiresAndTheLimitsOfTheLogicReplaceTheDefaults) {
  World w;
  w.Ready();
  const double last = w.t;
  EXPECT_LT(w.est.PositionAccuracy(last + 9.9), 1.0);
  EXPECT_TRUE(w.est.RecentGps(last + 9.9));
  EXPECT_EQ(w.est.PositionAccuracy(last + 10.0), kNoAccuracy);
  EXPECT_FALSE(w.est.RecentGps(last + 10.0));
  w.est.SetGpsLimits(0.1, 3.0);
  EXPECT_EQ(w.est.PositionAccuracy(last + 3.0), kNoAccuracy);
  w.est.SetGpsLimits(0.01, 3.0);
  w.Run(0.2, 0.0, 0.0);
  EXPECT_EQ(w.last(), FixResult::kInaccurate);
}

// L8: a valid heading needs a course, then stays.
TEST(L8Heading, NotValidStandingOrCreeping) {
  World w;
  w.Ready();
  w.Run(10.0, 0.0, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(10.0, 0.05, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_EQ(w.est.HeadingAccuracy(), kNoAccuracy);
}

TEST(L8Heading, PausesDoNotBreakTheRun) {
  World w;
  w.Ready();
  // Short pushes of the joystick with stops between them, as in the app; each counts from 0.1 m of track on.
  w.Run(0.6, 0.3, 0.0);
  w.Run(2.0, 0.0, 0.0);
  w.Run(0.6, 0.3, 0.1);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(1.0, 0.0, 0.0);
  w.Run(0.4, 0.3, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
}

TEST(L8Heading, AnInconsistentCourseBreaksTheRun) {
  World w;
  w.Ready();
  w.Run(0.8, 0.3, 0.0);
  // The wheels report three times the speed the antenna moves at: the four courses before do not count either.
  w.odom_scale = 3.0;
  w.Run(0.2, 0.3, 0.0);
  w.odom_scale = 1.0;
  w.Run(0.8, 0.3, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(0.2, 0.3, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
}

TEST(L8Heading, ValidWithTheFifthAgreeingCourseAndThenStays) {
  World w;
  w.Ready();
  // The first fix after the start has no track of 0.1 m yet.
  w.Run(1.0, 0.3, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(0.2, 0.3, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_TRUE(w.est.TakeAligned());
  EXPECT_FALSE(w.est.TakeAligned());
  w.gnss = false;
  w.Run(30.0, 0.0, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
}

// L9: courses correct the heading; slow ones do nothing.
TEST(L9Courses, CorrectTheHeadingOnly) {
  World w;
  w.Aligned();
  // A gyro off by 0.5 deg/s for 10 s without GNSS: about 5 degrees.
  w.gnss = false;
  w.gyro_bias = 0.5 * kDeg;
  w.Run(10.0, 0.3, 0.0);
  w.gyro_bias = 0.0;
  EXPECT_GT(std::abs(w.HeadingError()), 3.0 * kDeg);
  w.gnss = true;
  w.Run(10.0, 0.3, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  EXPECT_LT(w.PositionError(), 0.02);
}

// Without a valid heading its part is left out (the station, the undock line); a valid one adds its spread over the
// lever.
TEST(L7Accuracy, TheHeadingCountsOnlyWhenValid) {
  World w;
  w.Ready();
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02, 1e-9);
  EXPECT_NEAR(w.est.PositionAccuracyAtHeading(w.t), 0.02, 1e-9);
  World aligned;
  aligned.Aligned();
  EXPECT_TRUE(aligned.est.heading_valid());
  EXPECT_LT(aligned.est.PositionAccuracy(aligned.t), 0.02 + 2 * 0.1);
}

// R3-10: a chord of positions belongs to the middle of its window, and courses over overlapping windows count each.
TEST(CourseWindow, OverlappingWindowsCountEach) {
  World w;
  w.Ready();
  w.chord = 1.0;
  w.Run(1.8, 0.3, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
}

TEST(CourseWindow, InATurnTheChordCountsAtTheMiddleOfItsWindow) {
  World w;
  w.Ready();
  w.chord = 1.0;
  w.Run(7.0, 0.3, 0.04);
  ASSERT_TRUE(w.est.heading_valid());
  w.Run(4.0, 0.3, 0.04);
  EXPECT_LT(std::abs(w.HeadingError()), 0.008) << w.HeadingError();
  // Taken for the moment of the fix it lags by half its window times the turn rate.
  World lag;
  lag.Ready();
  lag.chord = 1.0;
  lag.report_window = false;
  lag.Run(11.0, 0.3, 0.04);
  ASSERT_TRUE(lag.est.heading_valid());
  EXPECT_GT(std::abs(lag.HeadingError()), 0.012) << lag.HeadingError();
}

// A course counts with the speed and the turn rate of its moment, and a single one corrects the heading only if the
// mower turned nowhere from the start of its window on: after a curve the first courses still lie in it (chord of
// 0.4 s, chord of 1 s on a lever of 0.3 m, momentary velocity 0.2 s late).
TEST(CourseWindow, AfterACurveItsCoursesDoNotTurnTheHeading) {
  struct Case {
    double chord, delay, lever, turn;
  };
  for (const Case& c : {Case{0.4, 0.0, 0.07, 0.4}, Case{1.0, 0.0, 0.3, 0.17}, Case{0.0, 0.2, 0.07, 0.4}}) {
    EstimatorConfig config;
    config.gnss_latency = c.delay;
    World w(config, Eigen::Vector2d(c.lever, 0.0));
    w.gnss_delay = c.delay;
    w.Ready();
    w.chord = c.chord;
    w.Run(3.0, 0.3, 0.0);
    ASSERT_TRUE(w.est.heading_valid());
    w.Run(4.0, 0.3, c.turn);
    double worst = 0.0;
    for (int i = 0; i < 100; ++i) {
      w.Run(kStep, 0.3, 0.0);
      worst = std::max(worst, std::abs(w.HeadingError()));
    }
    EXPECT_LT(worst, 0.02 * kDeg) << c.chord << " " << c.delay << " " << c.lever << ": " << worst / kDeg;
    // On the straight the courses count again.
    const double loose = w.est.HeadingAccuracy();
    w.Run(4.0, 0.3, 0.0);
    EXPECT_LT(w.est.HeadingAccuracy(), loose);
  }
}

// L10: the antenna offset moves base_link behind the last fix.
TEST(L10AntennaOffset, AChangeMovesBaseLinkBehindTheLastFix) {
  World w({}, Eigen::Vector2d(0.3, 0.0));
  w.x = 10.0;
  w.y = 5.0;
  w.Ready();
  w.est.SetAntennaOffset(0.1, 0.05, w.t);
  EXPECT_NEAR(w.est.pose().x, 10.2, 1e-9);
  EXPECT_NEAR(w.est.pose().y, 4.95, 1e-9);
  EXPECT_DOUBLE_EQ(w.est.pose().heading, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02, 1e-9);
}

TEST(L10AntennaOffset, WithAValidHeadingTheOffsetTurns) {
  World w({}, Eigen::Vector2d(0.3, 0.0));
  w.x = 10.0;
  w.y = 5.0;
  w.Ready();
  ASSERT_TRUE(w.est.SetHeading(M_PI / 2, w.t));
  w.est.SetAntennaOffset(0.2, -0.1, w.t);
  // Facing north the antenna is 0.2 m north and 0.1 m east of base_link; the last fix was at (10.3, 5).
  EXPECT_NEAR(w.est.pose().x, 10.2, 1e-9);
  EXPECT_NEAR(w.est.pose().y, 4.8, 1e-9);
  EXPECT_NEAR(w.est.pose().heading, M_PI / 2, 1e-12);
  EXPECT_TRUE(w.est.heading_valid());
}

TEST(L10AntennaOffset, WithoutARecentFixOnlyTheOffsetChanges) {
  World w({}, Eigen::Vector2d(0.3, 0.0));
  w.Ready();
  w.est.SetGpsLimits(0.1, 2.0);
  w.gnss = false;
  w.Run(2.4, 0.0, 0.0);
  const Pose2 before = w.est.pose();
  w.est.SetAntennaOffset(0.5, 0.0, w.t);
  EXPECT_DOUBLE_EQ(w.est.pose().x, before.x);
  EXPECT_DOUBLE_EQ(w.est.pose().y, before.y);
  EXPECT_DOUBLE_EQ(w.est.antenna_offset()(0), 0.5);
}

TEST(L10AntennaOffset, TheNewOffsetCountsForTheFixesThatFollow) {
  World w({}, Eigen::Vector2d(0.3, 0.0));
  w.x = 10.0;
  w.y = 5.0;
  w.Ready();
  // The estimate is told the antenna sits on base_link: the fixes at (10.3, 5) put base_link there and keep it.
  w.est.SetAntennaOffset(0.0, 0.0, w.t);
  w.Run(6.0, 0.0, 0.0);
  EXPECT_NEAR(w.est.pose().x, 10.3, 1e-3);
  EXPECT_NEAR(w.est.pose().y, 5.0, 1e-3);
}

// L11: set_pose starts again at a pose with a valid heading.
TEST(L11SetPose, StartsAgainThere) {
  World w;
  w.Aligned();
  w.est.SetPose(Pose2{1.0, 2.0, w.heading});
  EXPECT_DOUBLE_EQ(w.est.pose().x, 1.0);
  EXPECT_DOUBLE_EQ(w.est.pose().y, 2.0);
  EXPECT_DOUBLE_EQ(w.est.pose().heading, w.heading);
  EXPECT_DOUBLE_EQ(w.est.speed(), 0.0);
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_DOUBLE_EQ(w.est.covariance()(0, 1), 0.0);
  EXPECT_FALSE(w.est.gps_valid());
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  // GNSS sets the position again after a warmup, as a first one: no jump.
  w.Run(3.4, 0.0, 0.0);
  EXPECT_TRUE(w.est.gps_valid());
  EXPECT_LT(w.PositionError(), 1e-6);
  EXPECT_FALSE(w.est.TakeJump());
}

// L12: set_heading needs a recent fix the estimate took.
TEST(L12SetHeading, NeedsAFixTheEstimateTook) {
  World w;
  w.Geometry();
  w.Calibrate();
  EXPECT_FALSE(w.est.SetHeading(1.0, w.t));
  w.Run(1.0, 0.0, 0.0);
  EXPECT_TRUE(w.est.RecentGps(w.t));
  EXPECT_FALSE(w.est.SetHeading(1.0, w.t));
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_DOUBLE_EQ(w.est.pose().heading, 0.0);
}

TEST(L12SetHeading, PutsBaseLinkBehindTheAntennaOfTheLastFix) {
  World w({}, Eigen::Vector2d(0.3, 0.1));
  w.x = 10.0;
  w.y = 5.0;
  w.Ready();
  const auto pose = w.est.SetHeading(M_PI / 2, w.t);
  ASSERT_TRUE(pose);
  // The last fix put the antenna at (10.3, 5.1); facing north it is 0.3 m north and 0.1 m west of base_link.
  EXPECT_NEAR(pose->x, 10.4, 1e-9);
  EXPECT_NEAR(pose->y, 4.8, 1e-9);
  EXPECT_NEAR(w.est.pose().x, 10.4, 1e-9);
  EXPECT_NEAR(w.est.pose().heading, M_PI / 2, 1e-12);
  EXPECT_TRUE(w.est.heading_valid());
  // The fix, and the heading set (0.02 rad) over the lever.
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.02 + 0.02 * std::hypot(0.3, 0.1), 1e-9);
  EXPECT_NEAR(w.est.HeadingAccuracy(), 0.02, 1e-9);
}

// Driven since the last fix: the antenna stays where the estimate has it, the way since is kept.
TEST(L12SetHeading, AfterAWaySinceTheFixTheAntennaStaysWhereItIs) {
  World w({}, Eigen::Vector2d(0.3, 0.1));
  w.x = 10.0;
  w.y = 5.0;
  w.Ready();
  w.gnss = false;
  w.Run(1.0, 0.2, 0.0);
  const Pose2 before = w.est.pose();
  ASSERT_GT(before.x, 10.1);
  const auto pose = w.est.SetHeading(M_PI / 2, w.t);
  ASSERT_TRUE(pose);
  // Facing north the antenna, east 0.3 and north 0.1 of base_link before, is 0.3 m north and 0.1 m west of it.
  EXPECT_NEAR(pose->x, before.x + 0.4, 1e-9);
  EXPECT_NEAR(pose->y, before.y - 0.2, 1e-9);
}

TEST(L12SetHeading, NotWithoutARecentFixOrWithNan) {
  World w;
  w.Ready();
  EXPECT_FALSE(w.est.SetHeading(std::numeric_limits<double>::quiet_NaN(), w.t));
  w.est.SetGpsLimits(0.1, 2.0);
  w.gnss = false;
  w.Run(2.4, 0.0, 0.0);
  EXPECT_FALSE(w.est.SetHeading(2.0, w.t));
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_DOUBLE_EQ(w.est.pose().heading, 0.0);
}

// E1: five agreeing courses set the heading from any start, in about a second of driving.
TEST(E1Alignment, FromAHeading90DegreesOff) {
  World w;
  w.heading = M_PI / 2;
  w.Ready();
  w.Run(1.0, 0.3, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(0.2, 0.3, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  w.Run(2.0, 0.3, 0.0);
  EXPECT_LT(w.PositionError(), 0.01);
}

TEST(E1Alignment, BackwardsAndOnACurve) {
  World w({}, Eigen::Vector2d(0.2, 0.05));
  w.heading = -2.0;
  w.Ready();
  w.Run(1.4, -0.2, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  World curve({}, Eigen::Vector2d(0.2, 0.05));
  curve.heading = 2.5;
  curve.Ready();
  curve.Run(1.2, 0.3, 0.3);
  ASSERT_TRUE(curve.est.heading_valid());
  EXPECT_LT(std::abs(curve.HeadingError()), 0.5 * kDeg);
}

TEST(E1Alignment, AValidHeadingTheCoursesContradictIsSetFromThem) {
  World w;
  w.Aligned();
  w.est.TakeAligned();
  // Turned 90 degrees by hand: the gyro did not see it.
  w.Place(w.x, w.y, w.heading + M_PI / 2);
  w.Run(1.2, 0.3, 0.0);
  EXPECT_TRUE(w.est.TakeAligned());
  w.Run(1.0, 0.3, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  EXPECT_TRUE(w.est.heading_valid());
}

TEST(E1Alignment, SmallDifferencesGoThroughTheFilter) {
  World w;
  w.Aligned();
  w.est.TakeAligned();
  w.Place(w.x, w.y, w.heading + 3.0 * kDeg);
  w.Run(10.0, 0.3, 0.0);
  EXPECT_FALSE(w.est.TakeAligned());
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
}

// E2: standing, the heading holds and the gyro offset follows a changed bias.
TEST(E2StandingStill, AChangedBiasDoesNotTurnTheHeading) {
  World w;
  w.Aligned();
  const double heading = w.est.pose().heading;
  w.Run(2.0, 0.0, 0.0);
  w.gyro_bias = 0.3 * kDeg;
  w.Run(60.0, 0.0, 0.0);
  EXPECT_TRUE(w.est.holding());
  EXPECT_LT(std::abs(WrapAngle(w.est.pose().heading - heading)), 0.01 * kDeg);
  EXPECT_NEAR(w.est.gyro_offset(), 0.3 * kDeg, 0.01 * kDeg);
  // Driving on without GNSS the new offset keeps the heading.
  w.gnss = false;
  w.Run(10.0, 0.3, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 0.1 * kDeg);
}

TEST(E2StandingStill, ATurnByHandIsIntegrated) {
  World w;
  w.Aligned();
  w.gnss = false;
  w.Run(2.0, 0.0, 0.0);
  // The wheels stand while somebody turns the mower at 10 deg/s.
  for (int i = 0; i < 300; ++i) {
    w.t += kStep;
    w.heading = WrapAngle(w.heading + 10.0 * kDeg * kStep);
    w.est.AddWheels(w.t, 0.0, 0.0);
    w.est.AddImu(w.t, 10.0 * kDeg);
  }
  EXPECT_LT(std::abs(w.HeadingError()), 0.1 * kDeg);
}

TEST(E2StandingStill, FixesBesideTheEstimateDoNotTurnALooseHeading) {
  World w;
  w.Aligned();
  w.Run(2.0, 0.0, 0.0);
  w.est.LoosenHeading();
  const double heading = w.est.pose().heading;
  // The fixes drift 5 cm to the side while the mower stands.
  w.fix_offset = Eigen::Vector2d(0.0, 0.05);
  w.Run(5.0, 0.0, 0.0);
  EXPECT_EQ(w.est.pose().heading, heading);
  EXPECT_NEAR(w.est.HeadingAccuracy(), 20.0 * kDeg, 0.5 * kDeg);
  // Driving on, the fixes and courses correct it.
  w.fix_offset = Eigen::Vector2d::Zero();
  w.Run(2.0, 0.3, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
  EXPECT_LT(w.est.HeadingAccuracy(), 5.0 * kDeg);
}

TEST(E2StandingStill, AfterATurnOnTheSpotWithAWrongOffsetTheHeadingHolds) {
  // The antenna 10 cm ahead where the geometry says 2 cm, and a filter that takes the turn for exact: the turn throws
  // the position, which loosens the heading.
  EstimatorConfig exact;
  exact.noise.turn = 0.0;
  World w(exact, Eigen::Vector2d(0.02, 0.0));
  w.true_lever = Eigen::Vector2d(0.1, 0.0);
  w.Aligned();
  w.Run(3.0, 0.3, 0.0);
  w.Run(2.0, 0.0, 0.0);
  w.Run(3.0 * M_PI / 0.3, 0.0, -0.3);
  EXPECT_GT(w.est.HeadingAccuracy(), 10.0 * kDeg);
  w.Run(5.0, 0.0, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
}

// E3: the heading accuracy comes from the filter.
TEST(E3HeadingAccuracy, FromTheFilter) {
  World w;
  w.Ready();
  EXPECT_EQ(w.est.HeadingAccuracy(), kNoAccuracy);
  w.Run(1.2, 0.3, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  // A course of 0.3 m/s with 0.02 m/s noise: the five of a run share their fixes.
  const double aligned = w.est.HeadingAccuracy();
  EXPECT_NEAR(aligned, 0.02 / 0.3, 0.005);
  // Standing it does not grow, driving without GNSS it does.
  w.gnss = false;
  w.Run(30.0, 0.0, 0.0);
  EXPECT_NEAR(w.est.HeadingAccuracy(), aligned, 0.002);
  w.Run(100.0, 0.3, 0.0);
  EXPECT_GT(w.est.HeadingAccuracy(), aligned + 0.01);
}

// Lanes of 3 m, a turn on the spot at the end of each.
void Lanes(World& w, int count) {
  for (int i = 0; i < count; ++i) {
    w.Run(10.0, 0.3, 0.0);
    w.Run(0.4, 0.0, 0.0);
    w.Run(M_PI / 0.5, 0.0, i % 2 ? -0.5 : 0.5);
    w.Run(0.4, 0.0, 0.0);
  }
}

// The position error after 10 s of a lane without GNSS.
double Blind(World w) {
  w.gnss = false;
  w.Run(10.0, 0.3, 0.0);
  return w.PositionError();
}

// E9: the fixes of a drive teach what the wheels and the gyro get wrong; without RTK the estimate goes on with it.
TEST(E9Learning, WheelsThatReportTooLittleWay) {
  EstimatorConfig config;
  config.learning = {};
  for (const bool learn : {true, false}) {
    World w = learn ? World() : World(config);
    w.odom_scale = 0.94;
    w.Aligned();
    Lanes(w, 6);
    EXPECT_NEAR(w.est.filter().way(), learn ? 1.0 / 0.94 - 1.0 : 0.0, 0.01);
    const double error = Blind(w);
    if (learn) EXPECT_LT(error, 0.03);
    else EXPECT_GT(error, 0.15);
  }
}

TEST(E9Learning, AGyroOffsetThatChangedOnTheDriveGoesOverToTheOneAtRest) {
  World w;
  w.Aligned();
  w.gyro_bias = 0.001;
  for (int i = 0; i < 12; ++i) w.Run(10.0, 0.3, i % 2 ? -0.3 : 0.3);
  EXPECT_NEAR(w.est.filter().gyro_offset(), 0.001, 0.0003);
  EXPECT_LT(Blind(w), 0.03);
  w.Run(60.0, 0.0, 0.0);
  EXPECT_LT(std::abs(w.est.filter().gyro_offset()), 1e-4);
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  EXPECT_LT(Blind(w), 0.03);
}

TEST(E9Learning, HowLateTheFixesAre) {
  World w;
  w.gnss_delay = 0.1;
  w.Aligned();
  Lanes(w, 6);
  EXPECT_NEAR(w.est.filter().delay(), 0.1, 0.02);
  w.Run(5.0, 0.5, 0.0);
  EXPECT_LT(std::abs(w.AlongError()), 0.01);
}

TEST(E9Learning, NotFromRtkFloatNorAtRest) {
  EstimatorConfig config;
  config.gate.float_counts = true;
  World w(config);
  w.Aligned();
  w.odom_scale = 0.9;
  const auto learned = [&] {
    const PoseFilter& filter = w.est.filter();
    return std::array{filter.gyro_offset(), filter.way(), filter.delay()};
  };
  const auto before = learned();
  w.fix_offset = Eigen::Vector2d(0.05, 0.05);
  w.Run(5.0, 0.0, 0.0);
  EXPECT_EQ(learned()[1], before[1]);
  EXPECT_EQ(learned()[2], before[2]);
  w.fix_offset = Eigen::Vector2d::Zero();
  const auto rested = learned();
  w.solution = kSolutionRtkFloat;
  w.Run(5.0, 0.3, 0.0);
  ASSERT_EQ(w.last(), FixResult::kFused);
  EXPECT_EQ(learned(), rested);
}

TEST(E9Learning, NotFromWheelsThatSlipMuch) {
  for (const double share : {0.0, 0.5}) {
    World w;
    w.Aligned();
    Lanes(w, 4);
    w.Move(10.0, share * 0.3, 0.0, 0.3, 0.0);
    EXPECT_LT(std::abs(w.est.filter().way()), 0.02) << share;
    EXPECT_LE(std::abs(w.est.filter().delay()), 0.15) << share;
    w.Run(5.0, 0.3, 0.0);
    EXPECT_LT(Blind(w), 0.08) << share;
  }
}

// Wheels that slip a little for long are learned like wrong ticks per m. When they grip again as RTK goes, the
// position counts as good only as long as it is.
TEST(E9Learning, AfterALongSlipThePositionIsNoBetterThanItSays) {
  for (const auto& [share, seconds] : {std::pair{0.9, 30.0}, {0.8, 30.0}, {0.7, 30.0}, {0.8, 500.0}}) {
    World w;
    w.Aligned();
    Lanes(w, 4);
    w.Move(seconds, share * 0.4, 0.0, 0.4, 0.0);
    ASSERT_LT(w.est.filter().way(), -0.05) << share;
    w.gnss = false;
    double driven = 0.0;
    for (; w.est.PositionAccuracy(w.t) <= 0.1 && driven < 10.0; driven += 0.1) {
      EXPECT_LE(w.PositionError(), w.est.PositionAccuracy(w.t)) << share << " after " << driven << " s";
      w.Run(0.1, 0.4, 0.0);
    }
    EXPECT_GT(driven, 0.5) << share;
  }
  // Ticks per m that were always wrong count as usual after a while: without RTK it is good as long as with right ones.
  const auto lasts = [](double scale, double m) {
    World w;
    w.odom_scale = scale;
    w.Aligned();
    w.Run(m, 1.0, 0.0);
    w.gnss = false;
    double driven = 0.0;
    for (; w.est.PositionAccuracy(w.t) <= 0.1 && driven < 10.0; driven += 0.1) w.Run(0.1, 0.4, 0.0);
    return driven;
  };
  EXPECT_GT(lasts(0.95, 1200.0), 0.8 * lasts(1.0, 20.0));
}

// Down a slope the wheels slip the other way than up: with what was learned on the lane before, the position counts as
// good only as long as it is.
TEST(E9Learning, AfterALaneDownASlopeThePositionIsNoBetterThanItSays) {
  for (const double slip : {0.15, 0.2}) {
    EstimatorConfig config;
    config.accuracy.slope_growth_per_m = 0.1;
    World w(config);
    w.Aligned();
    Lanes(w, 4);
    w.tilt = Tilt{0.0, config.accuracy.slope_full};
    w.Move(30.0, (1.0 + slip) * 0.4, 0.0, 0.4, 0.0);
    w.Move(0.4, (1.0 - slip) * 0.4, 0.0, 0.4, 0.0);
    w.gnss = false;
    double driven = 0.0;
    for (; w.est.PositionAccuracy(w.t) <= 0.1 && driven < 10.0; driven += 0.1) {
      EXPECT_LE(w.PositionError(), 0.1) << slip << " after " << driven << " s";
      w.Move(0.1, (1.0 - slip) * 0.4, 0.0, 0.4, 0.0);
    }
    EXPECT_GT(driven, 0.1) << slip;
  }
}

// Fixes ahead of the estimate because the wheels come late: none is taken for one of a moment to come.
TEST(E9Learning, NoFixIsFromLaterThanItComes) {
  for (const double latency : {0.0, 0.06}) {
    EstimatorConfig config;
    config.gnss_latency = latency;
    World w(config);
    w.Aligned();
    for (int i = 0; i < 40; ++i) {
      const double speed = i % 2 ? 0.5 : 0.1;
      w.fix_offset = {0.1 * speed, 0.0};
      w.Run(1.0, speed, 0.0);
    }
    EXPECT_NEAR(w.est.filter().delay(), -latency, 0.005) << latency;
  }
}

TEST(E9Learning, WheelsThatCountAnewForgetTheirWay) {
  // The usual share of the way too: what is learned after it does not count against the old one.
  const auto accuracy = [](double m) {
    World w;
    w.odom_scale = 0.9;
    w.Aligned();
    w.Run(m, 1.0, 0.0);
    w.est.SetWheelScale(100.0, 90.0);
    w.Run(30.0, 0.4, 0.0);
    w.gnss = false;
    w.Run(1.0, 0.4, 0.0);
    return w.est.PositionAccuracy(w.t);
  };
  EXPECT_NEAR(accuracy(800.0), accuracy(20.0), 0.003);
  World w;
  w.odom_scale = 0.94;
  w.Aligned();
  Lanes(w, 4);
  ASSERT_GT(w.est.filter().way(), 0.04);
  w.est.SetWheelScale(100.0, 94.0);
  EXPECT_EQ(w.est.filter().way(), 0.0);
  w.Run(5.0, 0.3, 0.0);
  EXPECT_NEAR(w.est.filter().way(), 0.0, 0.01);
}

// E4: with gnss_latency late fixes are compared with the estimate of their moment.
// The calibration drive comes before anything is measured: the antenna sits elsewhere than the geometry says and the
// wheels count short. The estimate goes around with the antenna, off by where it sits, and never doubts the fixes.
TEST(E10Calibration, TurnsOnTheSpotWithAnAntennaElsewhereStayAccurate) {
  for (const Eigen::Vector2d& off :
       {Eigen::Vector2d(0.098, 0.0), Eigen::Vector2d(0.0, -0.2), Eigen::Vector2d(0.3, 0.0)}) {
    World w({}, Eigen::Vector2d::Zero());
    w.true_lever = off;
    w.odom_scale = 0.94;
    w.Aligned();
    std::mt19937 random(7);
    std::normal_distribution<double> noise(0.0, 0.005);
    const size_t before = w.results.size();
    double worst = 0.0;
    const auto run = [&](double seconds, double speed, double turn) {
      for (long i = 0; i < std::lround(seconds / 0.2); ++i) {
        w.fix_offset = Eigen::Vector2d(noise(random), noise(random));
        w.Run(0.2, speed, turn);
        worst = std::max(worst, w.est.PositionAccuracy(w.t));
      }
    };
    for (double turn : {0.3, -0.3}) {
      run(12.0, 0.25, 0.0);
      run(5.0, 0.0, 0.0);
      run(31.4, 0.0, turn);
      run(5.0, 0.0, 0.0);
    }
    EXPECT_LT(worst, 0.03) << off.transpose();
    EXPECT_LT(w.PositionError(), off.norm() + 0.05) << off.transpose();
    EXPECT_EQ(std::count(w.results.begin() + static_cast<long>(before), w.results.end(), FixResult::kFused),
              static_cast<long>(w.results.size() - before))
        << off.transpose();
  }
}

TEST(E4GnssLatency, LateFixesDoNotHoldTheEstimateBack) {
  World late;
  late.gnss_delay = 0.2;
  late.Aligned();
  late.Run(5.0, 0.3, 0.0);
  EXPECT_LT(late.AlongError(), -0.01);
  EstimatorConfig config;
  config.gnss_latency = 0.2;
  World known(config);
  known.gnss_delay = 0.2;
  known.Aligned();
  known.Run(5.0, 0.3, 0.0);
  EXPECT_LT(std::abs(known.AlongError()), 0.003);
  EXPECT_LT(std::abs(known.HeadingError()), 0.2 * kDeg);
}

// E4: a course that sets the heading turns the way of the latency with it, which went along the heading before.
TEST(E4GnssLatency, AHeadingSetByTheCourseTurnsTheWaySinceTheFix) {
  EstimatorConfig config;
  config.gnss_latency = 0.2;
  World w(config);
  w.gnss_delay = 0.2;
  w.heading = 90.0 * kDeg;
  w.Ready();
  ASSERT_FALSE(w.est.heading_valid());
  for (int i = 0; i < 20 && !w.est.heading_valid(); ++i) w.Run(0.2, 0.5, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  // Without the turn the 0.1 m of the latency lie along the heading of before, 0.14 m off.
  EXPECT_LT(w.PositionError(), 0.01);
}

// E4: fixes later than gnss_latency say do not hold a turn back, on the spot or on an arc, with the wheels reporting
// too little (the docking rate of 02.11.: about 2 degrees after the arcs and the turn in front of the station), once
// some lanes showed how late they are; before that less than a degree.
TEST(E4GnssLatency, LateFixesDoNotHoldTurnsBack) {
  for (const int lanes : {0, 4}) {
    for (const double turn : {0.25, -0.25}) {
      World w;
      w.gnss_delay = 0.1;
      w.odom_scale = 0.94;
      w.Aligned();
      Lanes(w, lanes);
      w.Run(2.0, 0.3, 0.0);
      ASSERT_LT(std::abs(w.HeadingError()), 0.3 * kDeg);
      const double most = (lanes ? 0.2 : 0.9) * kDeg;
      w.Run(12.6, 0.11, turn);
      EXPECT_LT(std::abs(w.HeadingError()), most) << lanes << " " << turn;
      w.Run(12.6, 0.0, turn);
      w.Run(0.4, 0.0, 0.0);
      EXPECT_LT(std::abs(w.HeadingError()), most) << lanes << " " << turn;
    }
  }
}

// The covariance fits the errors: noise as the filter assumes it, the normalized error squared averages about 3.
TEST(Consistency, CovarianceMatchesTheErrorsOfRandomRuns) {
  std::mt19937 rng(7);
  std::normal_distribution<double> normal(0.0, 1.0);
  const EstimatorConfig config;
  const Eigen::Vector2d lever(0.1, 0.0);
  double sum = 0.0;
  int samples = 0;
  for (int run = 0; run < 20; ++run) {
    Estimator est(config);
    est.SetAntennaOffset(lever(0), lever(1), 0.0);
    double t = 0.0;
    State truth(0.0, 0.0, normal(rng));
    for (int step = 0; step < 4000; ++step) {
      t += kStep;
      const bool driving = step > 400;
      const double speed = driving ? 0.3 : 0.0;
      const double turn = driving ? 0.2 * std::sin(0.05 * t + run) : 0.0;
      const double distance = speed * kStep;
      const double mid = truth(2) + 0.5 * turn * kStep;
      // The ground slips under the wheels and the gyro drifts, both as the random walks of the filter.
      const double slip = config.noise.odometry * std::sqrt(distance);
      truth(0) += distance * std::cos(mid) + slip * normal(rng);
      truth(1) += distance * std::sin(mid) + slip * normal(rng);
      truth(2) = WrapAngle(truth(2) + turn * kStep);
      est.AddWheels(t, speed, turn);
      const double gyro = turn + (driving ? config.noise.gyro / std::sqrt(kStep) * normal(rng) : 0.0);
      est.AddImu(t, gyro);
      if (step % 10 != 0) continue;
      const Eigen::Vector2d antenna = AntennaPosition(truth, lever);
      const Eigen::Vector2d velocity =
          AntennaPosition(State(0.0, 0.0, truth(2)), Eigen::Vector2d(speed - turn * lever(1), turn * lever(0)));
      GnssFix fix;
      fix.solution = kSolutionRtkFixed;
      fix.accuracy = 0.02;
      fix.x = antenna(0) + 0.02 * normal(rng);
      fix.y = antenna(1) + 0.02 * normal(rng);
      fix.motion_valid = true;
      fix.motion_x = velocity(0) + config.course.velocity_noise * normal(rng);
      fix.motion_y = velocity(1) + config.course.velocity_noise * normal(rng);
      est.AddFix(fix, t);
      if (!est.heading_valid() || step < 1000) continue;
      State error = State(est.pose().x, est.pose().y, est.pose().heading) - truth;
      error(2) = WrapAngle(error(2));
      sum += error.dot(est.covariance().inverse() * error);
      samples++;
    }
  }
  ASSERT_GT(samples, 1000);
  const double mean = sum / samples;
  RecordProperty("mean_nees", std::to_string(mean));
  EXPECT_GT(mean, 2.0);
  EXPECT_LT(mean, 4.0);
}

// E5: courses against the track of the fixes (LG290P 0.9.50: 155-164 deg whatever the way, at the right speed).
TEST(E5CourseTrack, AWrongCourseNeverAlignsAnUnknownHeading) {
  World w;
  w.Ready();
  w.course_error = 160.0 * kDeg;
  w.Run(6.0, 0.3, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_GE(w.est.TakeCourseRejections(), 25);
  EXPECT_EQ(w.est.TakeCourseRejections(), 0);
  // The right course aligns as before once it comes.
  w.course_error = 0.0;
  w.Run(1.0, 0.3, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
}

TEST(E5CourseTrack, AWrongCourseDoesNotResetAValidHeading) {
  World w;
  w.Aligned();
  w.est.TakeAligned();
  w.course_error = 160.0 * kDeg;
  w.Run(6.0, 0.3, 0.0);
  EXPECT_FALSE(w.est.TakeAligned());
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg);
  EXPECT_LT(w.PositionError(), 0.02);
  EXPECT_GE(w.est.TakeCourseRejections(), 25);
}

TEST(E5CourseTrack, ASmallErrorStillAlignsOnACurve) {
  // 20 deg off on a curve of 0.5 rad/s: within the agreement, the run sets the heading.
  World w;
  w.Ready();
  w.course_error = 20.0 * kDeg;
  w.Run(1.2, 0.3, 0.5);
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_EQ(w.est.TakeCourseRejections(), 0);
}

// E6: after a jump of the position or a lift the heading is uncertain, so that the next course corrects it.
TEST(E6DisturbedHeading, CarriedWithATiltedGyroTheNextCoursesCorrectIt) {
  World w;
  w.Aligned();
  w.Run(2.0, 0.0, 0.0);
  EXPECT_LT(w.est.HeadingAccuracy(), 3.0 * kDeg);
  // Carried 1.2 m without GNSS; the gyro, tilted, missed 10 degrees of the turn.
  w.gnss = false;
  w.Run(6.0, 0.0, 0.0);
  w.Place(w.x + 1.2, w.y, w.heading + 10.0 * kDeg);
  w.gnss = true;
  w.Run(3.4, 0.0, 0.0);
  ASSERT_TRUE(w.est.TakeJump());
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_NEAR(w.est.HeadingAccuracy(), 20.0 * kDeg, 0.5 * kDeg);
  // Two courses along the track, not the five of a run.
  w.Run(0.6, 0.3, 0.0);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
  EXPECT_LT(w.est.HeadingAccuracy(), 5.0 * kDeg);
}

TEST(E6DisturbedHeading, ALiftLoosensAValidHeadingOnly) {
  World w;
  w.Ready();
  w.est.LoosenHeading();
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_EQ(w.est.HeadingAccuracy(), kNoAccuracy);
  w.Run(1.2, 0.3, 0.0);
  ASSERT_TRUE(w.est.heading_valid());
  const double heading = w.est.pose().heading;
  w.est.LoosenHeading();
  EXPECT_NEAR(w.est.HeadingAccuracy(), 20.0 * kDeg, 0.5 * kDeg);
  EXPECT_DOUBLE_EQ(w.est.pose().heading, heading);
  EXPECT_TRUE(w.est.heading_valid());
  // A larger uncertainty stays as it is.
  w.est.LoosenHeading();
  EXPECT_NEAR(w.est.HeadingAccuracy(), 20.0 * kDeg, 0.5 * kDeg);
}

// E7: the antenna above the ground leans downhill on a slope; the tilt of the IMU turns the lever, the pose stays over
// the ground point under base_link.
EstimatorConfig HighAntenna() {
  EstimatorConfig config;
  config.antenna_height = 0.3;
  return config;
}

TEST(E7AntennaHeight, OnASideSlopeThePoseStaysOverTheGroundPoint) {
  World w(HighAntenna());
  // Right side 10 degrees down: the antenna 5.2 cm to the right of the level lever.
  w.true_lever = Eigen::Vector2d(0.1, -0.3 * std::sin(10.0 * kDeg));
  w.tilt = Tilt{10.0 * kDeg, 0.0};
  w.Aligned();
  w.Run(4.0, 0.3, 0.0);
  w.Run(1.0, 0.0, 0.0);
  EXPECT_LT(w.PositionError(), 0.005);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
}

TEST(E7AntennaHeight, WithoutTheTiltTheLeverStaysLevel) {
  World w(HighAntenna());
  w.true_lever = Eigen::Vector2d(0.1, -0.3 * std::sin(10.0 * kDeg));
  w.Aligned();
  w.Run(4.0, 0.3, 0.0);
  w.Run(1.0, 0.0, 0.0);
  EXPECT_NEAR(w.PositionError(), 0.052, 0.005);
}

TEST(E7AntennaHeight, FrontDownAlongTheWayAndTurning) {
  World w(HighAntenna());
  w.true_lever = Eigen::Vector2d(0.1 * std::cos(10.0 * kDeg) + 0.3 * std::sin(10.0 * kDeg), 0.0);
  w.tilt = Tilt{0.0, 10.0 * kDeg};
  w.Aligned();
  w.Run(3.0, 0.3, 0.3);
  w.Run(1.0, 0.0, 0.0);
  EXPECT_LT(w.PositionError(), 0.005);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
}

TEST(E7AntennaHeight, LevelItIsTheSameAsWithoutHeight) {
  World high(HighAntenna());
  high.tilt = Tilt{};
  World flat;
  for (World* w : {&high, &flat}) {
    w->Aligned();
    w->Run(3.0, 0.3, 0.2);
  }
  EXPECT_EQ(high.est.pose().x, flat.est.pose().x);
  EXPECT_EQ(high.est.pose().y, flat.est.pose().y);
  EXPECT_EQ(high.est.pose().heading, flat.est.pose().heading);
}

TEST(E7AntennaHeight, AnOldTiltCountsLevel) {
  World high(HighAntenna());
  World flat;
  // A tilt longer than max_imu_gap ago.
  high.est.AddTilt(high.t - 1.0, 10.0 * kDeg, 10.0 * kDeg);
  high.est.AddTilt(high.t, NAN, 0.0);
  for (World* w : {&high, &flat}) {
    w->Aligned();
    w->Run(1.0, 0.3, 0.0);
  }
  EXPECT_EQ(high.est.pose().x, flat.est.pose().x);
  EXPECT_EQ(high.est.pose().y, flat.est.pose().y);
}

TEST(E7AntennaHeight, LateFixesTakeTheTiltOfTheirMoment) {
  EstimatorConfig config = HighAntenna();
  config.gnss_latency = 0.2;
  World w(config);
  w.gnss_delay = 0.2;
  w.Aligned();
  // Rocking between level and 10 degrees: a fix 0.2 s late belongs to the tilt before the change.
  double worst = 0.0;
  for (int i = 0; i < 10; ++i) {
    const double roll = i % 2 ? 10.0 * kDeg : 0.0;
    w.tilt = Tilt{roll, 0.0};
    w.true_lever = Eigen::Vector2d(0.1, -0.3 * std::sin(roll));
    for (int j = 0; j < 6; ++j) {
      w.Run(0.1, 0.0, 0.0);
      worst = std::max(worst, w.PositionError());
    }
  }
  EXPECT_LT(worst, 0.005);
}

}  // namespace

// E8: wheels that turn the base less than they report slip, and a base that swings around the wheel that grips moves
// without the wheels reporting it.

// Without fixes the accuracy grows by half the track times what the gyro stays behind the wheels: the limit of
// 0.10 m comes while the real error is still below it.
TEST(E8Slip, WithoutFixesTheAccuracyGrowsWithWhatTheGyroStaysBehindTheWheels) {
  World w;
  w.est.SetWheelDistance(0.4);
  w.Aligned();
  w.gnss = false;
  const double start = w.est.PositionAccuracy(w.t);
  // The left wheel loses 0.8 of 0.6 rad/s: the base turns at 0.36 rad/s and moves at 0.048 m/s.
  double worst = -1.0;
  double stopped = 0;
  for (int i = 0; i < 25 && stopped == 0; i++) {
    w.Spin(0.2, 0.6, 0.8, 0.0);
    worst = std::max(worst, w.PositionError() - w.est.PositionAccuracy(w.t));
    if (w.est.PositionAccuracy(w.t) > 0.10) stopped = w.PositionError();
  }
  // The accuracy stays ahead of the error and passes the limit before the error does.
  EXPECT_LT(worst, 0.0);
  EXPECT_GT(stopped, 0.0);
  EXPECT_LT(stopped, 0.10);
  // 0.2 m * 0.24 rad/s = 0.048 m per s on top of the growth with time.
  World same;
  same.est.SetWheelDistance(0.4);
  same.Aligned();
  same.gnss = false;
  same.Spin(1.0, 0.6, 0.8, 0.0);
  EXPECT_NEAR(same.est.PositionAccuracy(same.t), start + 0.01 + 0.048, 1e-6);
}

// Wheels and gyro that agree show no slip, and without the track of the wheels nobody knows: as before.
TEST(E8Slip, NoneWhileWheelsAndGyroAgreeOrTheTrackIsUnknown) {
  World w;
  w.est.SetWheelDistance(0.4);
  w.Aligned();
  w.gnss = false;
  const double start = w.est.PositionAccuracy(w.t);
  w.Run(2.0, 0.0, 0.6);
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), start + 0.02, 1e-9);
  World unknown;
  unknown.Aligned();
  unknown.gnss = false;
  unknown.Spin(2.0, 0.6, 0.8, 0.0);
  EXPECT_NEAR(unknown.est.PositionAccuracy(unknown.t), start + 0.02, 1e-9);
  unknown.est.SetWheelDistance(std::nan(""));
  unknown.Spin(1.0, 0.6, 0.8, 0.0);
  EXPECT_NEAR(unknown.est.PositionAccuracy(unknown.t), start + 0.03, 1e-9);
}

// With fixes the estimate follows a base that slips away while it turns on the spot; without the track of the
// wheels, and with a turn taken for exact, the fixes end as contradictions and a jump.
TEST(E8Slip, WithFixesTheEstimateFollowsTheSlidingBase) {
  EstimatorConfig exact;
  exact.noise.turn = 0.0;
  World blind(exact);
  blind.Aligned();
  blind.Run(20.0, 0.0, 0.0);
  double blind_worst = 0;
  bool jumped = false;
  for (int i = 0; i < 40; i++) {
    blind.Spin(0.2, 0.6, 0.8, 0.0);
    blind_worst = std::max(blind_worst, blind.PositionError());
    jumped = jumped || blind.est.TakeJump().has_value();
  }
  EXPECT_GT(blind_worst, 0.10);
  EXPECT_TRUE(jumped);

  World w;
  w.est.SetWheelDistance(0.4);
  w.Aligned();
  w.Run(20.0, 0.0, 0.0);
  double worst = 0;
  for (int i = 0; i < 40; i++) {
    w.Spin(0.2, 0.6, 0.8, 0.0);
    worst = std::max(worst, w.PositionError());
    EXPECT_EQ(w.last(), FixResult::kFused);
    EXPECT_FALSE(w.est.TakeJump());
  }
  EXPECT_LT(worst, 0.03);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
}

TEST(L7Accuracy, TheAgeOfTheLastFixTheEstimateTook) {
  World w;
  EXPECT_EQ(w.est.FixAge(w.t), kNoAccuracy);
  w.Ready();
  EXPECT_NEAR(w.est.FixAge(w.t), 0.0, 1e-9);
  w.gnss = false;
  w.Run(1.2, 0.0, 0.0);
  EXPECT_NEAR(w.est.FixAge(w.t), 1.2, 1e-9);
  // A fix the estimate does not take leaves the age.
  w.gnss = true;
  w.accuracy = 0.3;
  w.Run(0.4, 0.0, 0.0);
  EXPECT_NEAR(w.est.FixAge(w.t), 1.6, 1e-9);
  w.accuracy = 0.02;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_NEAR(w.est.FixAge(w.t), 0.0, 1e-9);
}

// A gap of the gyro: heading and position count as disturbed until the next fix and course.
TEST(Estimator, AGapOfTheGyroDisturbsHeadingAndPosition) {
  World w;
  w.Aligned();
  ASSERT_LT(w.est.PositionAccuracy(w.t), 0.1);
  w.t += 1.0;
  w.est.AddImu(w.t, 0.0);
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  EXPECT_GE(w.est.covariance()(2, 2), 0.9 * std::pow(20.0 * kDeg, 2));
}

// Someone may turn a mower whose gyro is silent: after more than 3 s its heading is not known until courses set it.
TEST(Estimator, ALongGapOfTheGyroForgetsTheHeading) {
  World w;
  w.Aligned();
  w.t += 2.9;
  w.est.AddImu(w.t, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
  w.Run(1.0, 0.0, 0.0);
  w.t += 3.1;
  w.est.AddImu(w.t, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  EXPECT_EQ(w.est.HeadingAccuracy(), kNoAccuracy);
  // Turned by 90 degrees meanwhile.
  w.Place(w.x, w.y, w.heading + 90.0 * kDeg);
  w.Run(0.4, 0.0, 0.0);
  EXPECT_FALSE(w.est.heading_valid());
  w.Run(1.4, 0.3, 0.0);
  EXPECT_TRUE(w.est.heading_valid());
  EXPECT_LT(std::abs(w.HeadingError()), 2.0 * kDeg);
}

// A turn that ends between two samples 0.4 s apart: the error stands in the accuracy of the heading.
TEST(Estimator, AStepOverMissingSamplesMakesTheHeadingLessSure) {
  for (const double ends : {0.0, 0.1, 0.2, 0.3, 0.4}) {
    World w;
    w.Aligned();
    w.gnss = false;
    w.Run(1.0, 0.0, 0.8);
    const double before = w.est.HeadingAccuracy();
    EXPECT_LT(before, 3.0 * kDeg);
    // No sample for 0.4 s, in which the turn goes on for ends s.
    w.heading = WrapAngle(w.heading + 0.8 * ends);
    w.t += 0.4;
    w.est.AddWheels(w.t, 0.0, 0.0);
    EXPECT_TRUE(w.est.AddImu(w.t, 0.0));
    EXPECT_LE(std::abs(w.HeadingError()), 1.1 * w.est.HeadingAccuracy()) << ends;
  }
  // The samples of a regular 50 Hz change nothing.
  World w;
  w.Aligned();
  w.gnss = false;
  w.Run(1.0, 0.0, 0.8);
  const double before = w.est.HeadingAccuracy();
  w.Run(0.4, 0.0, 0.0);
  EXPECT_NEAR(w.est.HeadingAccuracy(), before, 0.1 * kDeg);
}

// Carried and put down elsewhere: where it stands only the next fix tells.
TEST(Estimator, AfterALiftThePositionIsUnknownUntilTheNextFix) {
  World w;
  w.Aligned();
  w.gnss = false;
  w.Run(0.4, 0.0, 0.0);
  ASSERT_LT(w.est.PositionAccuracy(w.t), 0.1);
  EXPECT_FALSE(w.est.disturbed());
  w.est.Lifted();
  EXPECT_TRUE(w.est.disturbed());
  w.est.TakeDisturbed();
  EXPECT_FALSE(w.est.disturbed());
  EXPECT_NEAR(w.est.HeadingAccuracy(), 20.0 * kDeg, 0.5 * kDeg);
  w.Run(1.0, 0.0, 0.0);
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  w.gnss = true;
  w.Run(0.2, 0.0, 0.0);
  EXPECT_LT(w.est.PositionAccuracy(w.t), 0.2);
  // A gap of the gyro leaves whatever it alone carries on as wrong.
  w.t += 1.0;
  w.est.AddImu(w.t, 0.0);
  EXPECT_TRUE(w.est.disturbed());
}

TEST(Estimator, WithoutWheelReportsWhatTheyCarryOnIsOff) {
  World w;
  w.Aligned();
  const double last = w.t;
  while (w.t < last + 0.45) w.est.AddImu(w.t += 0.01, 0.0);
  EXPECT_FALSE(w.est.disturbed());
  while (w.t < last + 0.6) w.est.AddImu(w.t += 0.01, 0.0);
  EXPECT_TRUE(w.est.disturbed());
}

// Wheels that stopped reporting: the mower may drive on, so the position gets less accurate as if it did.
TEST(Estimator, StaleWheelsMakeThePositionLessAccurate) {
  World w;
  w.Aligned();
  w.gnss = false;
  const double before = w.est.PositionAccuracy(w.t);
  for (int i = 0; i < 100; ++i) {
    w.t += kStep;
    w.est.AddImu(w.t, 0.0);
  }
  EXPECT_GE(w.est.PositionAccuracy(w.t), before + 0.6 * 1.5);
}

// The same lever again moves nothing; a new one after a drive without a fix only takes the lever.
TEST(Estimator, TheSameLeverAgainKeepsThePose) {
  World w;
  w.Aligned();
  w.gnss = false;
  w.Run(2.0, 0.3, 0.0);
  const Pose2 driven = w.est.pose();
  w.Geometry();
  EXPECT_NEAR(w.est.pose().x, driven.x, 1e-9);
  EXPECT_NEAR(w.est.pose().y, driven.y, 1e-9);
  w.est.SetAntennaOffset(0.2, 0.0, w.t);
  EXPECT_NEAR(w.est.pose().x, driven.x, 1e-9);
}

TEST(Estimator, APoseOrLimitsThatAreNoNumberChangeNothing) {
  World w;
  w.Aligned();
  const Pose2 before = w.est.pose();
  w.est.SetPose(Pose2{std::nan(""), 1.0, 0.0});
  EXPECT_DOUBLE_EQ(w.est.pose().x, before.x);
  EXPECT_TRUE(std::isfinite(w.est.pose().x));
  // A timeout that is no number would keep the position forever.
  w.est.SetGpsLimits(std::nan(""), std::numeric_limits<double>::infinity());
  w.gnss = false;
  w.Run(11.0, 0.0, 0.0);
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
}
