#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <random>

#include "mowbite_localization/dock_estimator.h"
#include "mowbite_localization/estimator.h"
#include "mowbite_localization/position_accuracy.h"

using namespace mowbite_localization;

namespace {

constexpr double kStep = 0.02;
constexpr double kDeg = M_PI / 180.0;

// The Tron: contacts behind, so the docked mower faces against the way in; the marker 0.175 m behind its base_link.
DockConfig TronConfig() {
  DockConfig config;
  config.marker_x = -0.175;
  config.marker_y = 0.0;
  config.marker_yaw = 0.0;
  return config;
}

// A mower in the station frame on a unicycle; motions at 50 Hz, an image of the marker every image_period s, taken
// delay s before it arrives.
class DockWorld {
 public:
  explicit DockWorld(const DockConfig& config = TronConfig()) : est(config), config_(config) {
    est.SetDockedHeading(M_PI);
  }

  // Where the marker is in the station frame.
  State Marker() const {
    return State(-config_.marker_x, -config_.marker_y, WrapAngle(M_PI + config_.marker_yaw));
  }

  // The image of now, as the camera sees it: the marker in base_link.
  MarkerImage Image(double sigma = 0.0, double yaw_sigma = 0.0) {
    const State m = Marker();
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double dx = m(0) - x;
    const double dy = m(1) - y;
    MarkerImage image;
    image.time = t;
    image.x = c * dx + s * dy + sigma * noise_(rng_);
    image.y = -s * dx + c * dy + sigma * noise_(rng_);
    image.yaw_valid = yaw_valid;
    image.yaw = yaw_valid ? WrapAngle(m(2) - heading + yaw_bias + yaw_sigma * noise_(rng_)) : 0.0;
    const double variance = std::max(sigma * sigma, 1e-6);
    const double yaw_spread = yaw_reported > 0.0 ? yaw_reported : yaw_sigma;
    image.covariance = {variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0,
                        yaw_valid ? std::max(yaw_spread * yaw_spread, 1e-6) : 0.0};
    return image;
  }

  // Moves for seconds at speed and turn; with images, one every image_period s, delivered delay s late.
  void Run(double seconds, double speed, double turn, bool images = false, double sigma = 0.0,
           double yaw_sigma = 0.0) {
    for (long i = 0; i < std::lround(seconds / kStep); ++i) {
      t += kStep;
      const double mid = heading + 0.5 * turn * kStep;
      x += speed * kStep * std::cos(mid);
      y += speed * kStep * std::sin(mid);
      heading = WrapAngle(heading + turn * kStep);
      const bool standing = speed == 0.0 && turn == 0.0;
      still_for_ = standing ? still_for_ + kStep : 0.0;
      const bool still = still_for_ >= 1.0;
      est.AddMotion(Motion{t, speed * wheel_slip * kStep, turn * kStep + gyro_error * std::abs(speed) * kStep,
                           still ? 0.0 : kStep, still});
      if (images && ++steps_ % std::lround(image_period / kStep) == 0) pending_.push_back(Image(sigma, yaw_sigma));
      while (!pending_.empty() && pending_.front().time <= t - delay + 1e-9) {
        results.push_back(est.AddMarker(pending_.front(), t));
        pending_.pop_front();
      }
    }
  }

  // Stands until the gyro offset holds.
  void Settle() { Run(1.2, 0.0, 0.0); }

  // Started from images at rest with their direction.
  void Started() {
    Settle();
    Run(1.2, 0.0, 0.0, true);
    ASSERT_TRUE(est.has_estimate());
  }

  double PositionError() const { return std::hypot(est.pose().x - x, est.pose().y - y); }
  double HeadingError() const { return WrapAngle(est.pose().heading - heading); }
  MarkerResult last() const { return results.empty() ? MarkerResult::kNoFrame : results.back(); }

  DockEstimator est;
  // The mower 0.8 m before the docked pose, facing as it stands there.
  double t = 50.0;
  double x = -0.8;
  double y = 0.0;
  double heading = M_PI;
  bool yaw_valid = true;
  // The error of the direction that stays at one place, and the spread an image reports (0: that of its noise).
  double yaw_bias = 0.0;
  double yaw_reported = 0.0;
  // rad per m driven the motions turn too far.
  double gyro_error = 0.0;
  // m the wheels count per m driven.
  double wheel_slip = 1.0;
  double image_period = 0.1;
  double delay = 0.0;
  std::vector<MarkerResult> results;

 private:
  DockConfig config_;
  std::mt19937 rng_{7};
  std::normal_distribution<double> noise_{0.0, 1.0};
  double still_for_ = 0.0;
  long steps_ = 0;
  std::deque<MarkerImage> pending_;
};

}  // namespace

TEST(DockEstimator, NothingWithoutTheHeadingOfTheDockedMower) {
  DockEstimator est(TronConfig());
  MarkerImage image;
  image.covariance[0] = image.covariance[4] = 1e-4;
  EXPECT_EQ(est.AddMarker(image, 0.0), MarkerResult::kNoFrame);
}

TEST(DockEstimator, StartsAtRestFromTenImagesWithTheirDirection) {
  DockWorld w;
  w.y = 0.03;
  w.heading = M_PI + 3.0 * kDeg;
  w.Settle();
  w.Run(0.9, 0.0, 0.0, true, 0.003, 1.0 * kDeg);
  EXPECT_FALSE(w.est.has_estimate());
  EXPECT_EQ(w.results.size(), 9u);
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  w.Run(0.1, 0.0, 0.0, true, 0.003, 1.0 * kDeg);
  ASSERT_EQ(w.last(), MarkerResult::kStarted);
  EXPECT_EQ(w.est.start_heading(), StartHeading::kMarker);
  EXPECT_LT(w.PositionError(), 0.02);
  EXPECT_LT(std::abs(w.HeadingError()), 1.0 * kDeg);
  EXPECT_TRUE(w.est.Good(w.t));
  EXPECT_LT(w.est.PositionAccuracy(w.t), 0.03);
  EXPECT_NEAR(w.est.HeadingAccuracy(), 1.0 * kDeg, 1e-9) << "the spread of one image, not of ten";
}

TEST(DockEstimator, ImagesOfOnePlaceAreOneHeading) {
  // 4 degrees off at this place, 0.1 degrees from image to image, 3.5 degrees reported (as measured 13./14.11.).
  DockWorld w;
  w.yaw_bias = 4.0 * kDeg;
  w.yaw_reported = 3.5 * kDeg;
  w.Settle();
  w.Run(1.0, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_NEAR(w.HeadingError(), -4.0 * kDeg, 0.2 * kDeg);
  EXPECT_NEAR(w.est.HeadingAccuracy(), 3.5 * kDeg, 1e-9);
  // Standing, more images of the same place neither correct the heading nor make it surer.
  w.Run(10.0, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
  EXPECT_EQ(w.est.yaw_fixes(), 0);
  EXPECT_GE(w.est.HeadingAccuracy(), 3.5 * kDeg * 0.999);
  EXPECT_LE(std::abs(w.HeadingError()), 3.0 * w.est.HeadingAccuracy());
  for (MarkerResult result : w.results) EXPECT_NE(result, MarkerResult::kOutlier);
}

TEST(DockEstimator, ADirectionCountsOnlyAfterTheMowerMoved) {
  DockConfig config = TronConfig();
  // A gyro this noisy makes the heading less sure than an image while driving.
  config.noise.gyro = 0.05;
  DockWorld w(config);
  w.yaw_reported = 2.0 * kDeg;
  w.Settle();
  w.Run(1.0, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
  ASSERT_TRUE(w.est.has_estimate());
  w.Run(0.4, -0.1, 0.0, true, 0.003, 0.1 * kDeg);
  EXPECT_EQ(w.est.yaw_fixes(), 0) << "0.04 m since the start";
  w.Run(0.2, -0.1, 0.0, true, 0.003, 0.1 * kDeg);
  EXPECT_EQ(w.est.yaw_fixes(), 1);
  w.Run(0.3, -0.1, 0.0, true, 0.003, 0.1 * kDeg);
  EXPECT_EQ(w.est.yaw_fixes(), 1) << "0.03 m since the last one";
  // Turning 2 degrees on the spot counts as well.
  w.Run(0.2, 0.0, 0.2, true, 0.003, 0.1 * kDeg);
  EXPECT_EQ(w.est.yaw_fixes(), 2);
}

TEST(DockEstimator, ALateDirectionCountsByWhereItWasTaken) {
  // Images 0.28 s late: on arrival the mower moved on by 0.048 m or 4.8 degrees since they were taken.
  for (const bool turning : {false, true}) {
    DockConfig config = TronConfig();
    config.noise.gyro = 0.05;
    DockWorld w(config);
    w.delay = 0.28;
    w.yaw_reported = 1.0 * kDeg;
    w.Settle();
    w.Run(1.4, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
    ASSERT_TRUE(w.est.has_estimate());
    const double speed = turning ? 0.0 : -0.17;
    const double turn = turning ? 0.3 : 0.0;
    // Taken 0.017 m or 1.7 degrees and 0.034 m or 3.4 degrees after the start.
    w.Run(turning ? 0.4 : 0.5, speed, turn, true, 0.003, 0.1 * kDeg);
    EXPECT_EQ(w.est.yaw_fixes(), 0) << turning;
    w.Run(0.1, speed, turn, true, 0.003, 0.1 * kDeg);
    EXPECT_EQ(w.est.yaw_fixes(), 1) << turning;
  }
}

TEST(DockEstimator, ALateImageEndsWhereAnImageOnTimeWould) {
  DockWorld on_time;
  DockWorld late;
  late.delay = 0.28;
  for (DockWorld* w : {&on_time, &late}) {
    w->yaw_reported = 3.0 * kDeg;
    w->Settle();
    w->Run(1.6, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
    ASSERT_TRUE(w->est.has_estimate());
    for (int i = 0; i < 30; ++i) {
      w->yaw_bias = 3.5 * kDeg * std::cos(10.0 * (w->x + 0.8));
      w->Run(0.1, -0.17, 0.1 * std::sin(0.3 * i), true, 0.003, 0.1 * kDeg);
    }
    w->Run(0.4, -0.17, 0.0);
  }
  EXPECT_EQ(on_time.results, late.results);
  EXPECT_EQ(on_time.est.yaw_fixes(), late.est.yaw_fixes());
  EXPECT_GE(late.est.yaw_fixes(), 2);
  EXPECT_NEAR(on_time.est.pose().x, late.est.pose().x, 1e-12);
  EXPECT_NEAR(on_time.est.pose().y, late.est.pose().y, 1e-12);
  EXPECT_NEAR(on_time.est.pose().heading, late.est.pose().heading, 1e-12);
  EXPECT_LT((on_time.est.covariance() - late.est.covariance()).cwiseAbs().maxCoeff(), 1e-15);
}

TEST(DockEstimator, ABiasThatChangesWithThePlaceStaysWithinTheReportedSpread) {
  for (const double amplitude : {3.5, 6.0}) {
    DockWorld w;
    w.yaw_reported = 3.0 * kDeg;
    w.yaw_bias = amplitude * kDeg;
    w.Settle();
    w.Run(1.0, 0.0, 0.0, true, 0.003, 0.1 * kDeg);
    ASSERT_TRUE(w.est.has_estimate());
    double worst = 0.0;
    for (int i = 0; i < 70; ++i) {
      // Changes slowly along the way in: a different error every few cm, 0.1 degrees from image to image.
      w.yaw_bias = amplitude * kDeg * std::cos(10.0 * (w.x + 0.8));
      w.Run(0.1, -0.1, 0.0, true, 0.003, 0.1 * kDeg);
      worst = std::max(worst, std::abs(w.HeadingError()) / w.est.HeadingAccuracy());
      ASSERT_TRUE(w.est.has_estimate()) << amplitude << " " << i;
    }
    for (MarkerResult result : w.results) EXPECT_NE(result, MarkerResult::kDropped) << amplitude;
    EXPECT_LE(worst, 3.0) << amplitude;
    EXPECT_LE(w.PositionError(), 3.0 * w.est.PositionAccuracy(w.t)) << amplitude;
  }
}

TEST(DockEstimator, TheStartImagesAgreeInARow) {
  DockWorld w;
  w.Settle();
  w.Run(0.5, 0.0, 0.0, true);
  MarkerImage outlier = w.Image();
  outlier.x += 0.3;
  EXPECT_EQ(w.est.AddMarker(outlier, w.t), MarkerResult::kCollecting);
  // The window starts again with the outlier, and again with the first image after it.
  w.Run(0.9, 0.0, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate());
  w.Run(0.1, 0.0, 0.0, true);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_LT(w.PositionError(), 0.002);
}

TEST(DockEstimator, NoStartWhileMoving) {
  DockWorld w;
  w.Settle();
  w.Run(2.0, -0.05, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate());
  for (MarkerResult result : w.results) EXPECT_EQ(result, MarkerResult::kCollecting);
  // Standing again, the images count from the second the gyro offset holds.
  w.Run(1.0, 0.0, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate());
  w.Run(1.0, 0.0, 0.0, true);
  EXPECT_TRUE(w.est.has_estimate());
}

TEST(DockEstimator, WithoutDirectionTheStartNeedsAFreshHint) {
  DockWorld w;
  w.yaw_valid = false;
  w.Settle();
  w.Run(2.0, 0.0, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate());
  // A hint 2 degrees off; the mower turns and stands again, the tenth image comes 3.2 s after the hint.
  w.est.SetHint(WrapAngle(w.heading + 2.0 * kDeg), w.t);
  w.Run(1.0, 0.0, 0.3);
  w.Run(1.2, 0.0, 0.0);
  w.Run(1.0, 0.0, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate()) << "the hint is older than hint_hold";
  w.est.SetHint(WrapAngle(w.heading + 2.0 * kDeg), w.t);
  w.Run(0.1, 0.0, 0.0, true);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_EQ(w.est.start_heading(), StartHeading::kHint);
  EXPECT_NEAR(w.HeadingError(), 2.0 * kDeg, 1e-6);
  // The heading spread of the hint shows in the position: 0.97 m of lever times 5 degrees.
  EXPECT_NEAR(w.est.PositionAccuracy(w.t), 0.97 * 5.0 * kDeg, 0.01);
}

// At the approach point the marker 1.00 m off and 13 degrees beside the axis, without a direction of its
// own, the heading of the map 13 degrees off. The bearing from the position by the map gives the heading.
TEST(DockEstimator, WithoutDirectionTheBearingFromThePositionHintGivesTheHeading) {
  DockWorld w;
  w.yaw_valid = false;
  w.heading = M_PI + 13.0 * kDeg;
  w.Settle();
  w.est.SetHint(M_PI, w.t);
  w.est.SetPositionHint(w.x + 0.02, w.y - 0.02, std::hypot(0.03, 0.03), w.t);
  w.Run(1.2, 0.0, 0.0, true, 0.002);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_EQ(w.est.start_heading(), StartHeading::kBearing);
  EXPECT_LT(std::abs(w.HeadingError()), 2.0 * kDeg);
  EXPECT_LT(w.PositionError(), 0.03);
  // The spread of the hint over the 0.975 m to the marker, about 2.5 degrees, below the 5 of the heading hint.
  EXPECT_NEAR(std::sqrt(w.est.covariance()(2, 2)), std::hypot(0.03, 0.03) / 0.975, 0.2 * kDeg);
}

// Where the map puts the mower at a distance from the marker that the image does not confirm, where the hint is older
// than the way since, or where it spreads more than the heading hint, the heading hint starts it.
TEST(DockEstimator, TheBearingCountsOnlyWhereItFits) {
  const auto start = [](double off_x, double accuracy, double moved) {
    DockWorld w;
    w.yaw_valid = false;
    w.Settle();
    w.est.SetPositionHint(w.x + off_x, w.y, accuracy, w.t);
    if (moved > 0.0) {
      w.Run(0.2, moved / 0.2, 0.0);
      w.Run(1.2, 0.0, 0.0);
    }
    w.est.SetHint(w.heading, w.t);
    w.Run(1.2, 0.0, 0.0, true, 0.002);
    EXPECT_TRUE(w.est.has_estimate());
    return w.est.start_heading();
  };
  EXPECT_EQ(start(0.0, 0.04, 0.0), StartHeading::kBearing);
  EXPECT_EQ(start(-0.2, 0.04, 0.0), StartHeading::kHint) << "the image says 0.2 m closer";
  EXPECT_EQ(start(0.0, 0.04, 0.1), StartHeading::kHint) << "moved after the hint";
  EXPECT_EQ(start(0.0, 0.15, 0.0), StartHeading::kHint) << "8.8 degrees of spread against 5";
  // Without the heading hint the bearing starts it alone; without either nothing does.
  DockWorld w;
  w.yaw_valid = false;
  w.Settle();
  w.est.SetPositionHint(w.x, w.y, 0.15, w.t);
  w.Run(1.2, 0.0, 0.0, true, 0.002);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_EQ(w.est.start_heading(), StartHeading::kBearing);
  DockWorld none;
  none.yaw_valid = false;
  none.Settle();
  none.Run(1.2, 0.0, 0.0, true, 0.002);
  EXPECT_FALSE(none.est.has_estimate());
}

TEST(DockEstimator, TheHintIsCarriedByTheGyro) {
  DockWorld w;
  w.yaw_valid = false;
  w.Settle();
  w.est.SetHint(w.heading, w.t);
  w.Run(0.5, 0.0, 0.6);
  w.Run(1.2, 0.0, 0.0);
  w.Run(1.0, 0.0, 0.0, true);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_NEAR(w.HeadingError(), 0.0, 1e-9);
}

TEST(DockEstimator, FollowsTheWayInWithLateImages) {
  DockWorld w;
  w.delay = 0.15;
  w.Started();
  double worst = 0.0;
  for (int i = 0; i < 70; ++i) {
    w.Run(0.1, -0.1, 0.02 * std::sin(0.2 * i), true, 0.003, 2.0 * kDeg);
    worst = std::max(worst, w.PositionError());
    EXPECT_TRUE(w.est.Good(w.t)) << i;
  }
  EXPECT_LT(worst, 0.01);
  EXPECT_LT(std::abs(w.HeadingError()), 1.5 * kDeg);
}

TEST(DockEstimator, LateImagesCountAtTheirTime) {
  // Fused as if taken on arrival they would lag 0.15 s at 0.1 m/s, 15 mm.
  DockWorld w;
  w.delay = 0.15;
  w.Started();
  w.Run(5.0, -0.1, 0.0, true);
  EXPECT_LT(w.PositionError(), 0.003);
}

TEST(DockEstimator, ALateImageLeavesTheNoiseOfTheWayDrivenSinceItWasTaken) {
  // Taken 0.28 s before it arrives at 0.17 m/s: no image knows the last 0.048 m, their odometry noise stays.
  DockWorld w;
  w.delay = 0.28;
  w.Settle();
  w.Run(1.5, 0.0, 0.0, true);
  ASSERT_TRUE(w.est.has_estimate());
  const double since = std::pow(TronConfig().noise.odometry, 2) * 0.17 * 0.28;
  w.Run(0.3, -0.17, 0.0, true, 0.003, 2.0 * kDeg);
  for (int i = 0; i < 30; ++i) {
    w.Run(0.1, -0.17, 0.0, true, 0.003, 2.0 * kDeg);
    EXPECT_GE(w.est.covariance()(0, 0), 0.999 * since) << i;
    EXPECT_GE(w.est.covariance()(1, 1), 0.999 * since) << i;
  }
  EXPECT_LT(w.PositionError(), 3.0 * w.est.PositionAccuracy(w.t));
}

TEST(DockEstimator, DropsImagesOlderThanMaxAgeOrFromTheFutureOrOutOfOrder) {
  DockWorld w;
  w.Started();
  w.Run(0.5, 0.0, 0.0);
  MarkerImage image = w.Image();
  image.time = w.t - 0.31;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kTooOld);
  image.time = w.t + 0.1;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kTooOld);
  image.time = w.t - 0.29;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kFused);
  image.time = w.t - 0.295;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kTooOld) << "taken before the image of the last fix";
  image.covariance[4] = 0.0;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kInvalid);
  image.covariance[4] = 1e-4;
  image.x = std::nan("");
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kInvalid);
}

TEST(DockEstimator, SingleOutliersDoNotMoveTheEstimate) {
  DockWorld w;
  w.Started();
  for (int i = 0; i < 10; ++i) {
    const Pose2 before = w.est.pose();
    MarkerImage outlier = w.Image();
    outlier.x += 0.1;
    EXPECT_EQ(w.est.AddMarker(outlier, w.t), MarkerResult::kOutlier);
    EXPECT_EQ(w.est.pose().x, before.x);
    EXPECT_EQ(w.est.pose().y, before.y);
    w.Run(0.1, 0.0, 0.0, true);
    EXPECT_EQ(w.last(), MarkerResult::kFused);
  }
  // A direction 10 degrees off is one as well.
  MarkerImage turned = w.Image();
  turned.yaw = WrapAngle(turned.yaw + 10.0 * kDeg);
  EXPECT_EQ(w.est.AddMarker(turned, w.t), MarkerResult::kOutlier);
  EXPECT_TRUE(w.est.Good(w.t));
  EXPECT_LT(w.PositionError(), 0.002);
}

TEST(DockEstimator, OutliersInARowDropTheEstimate) {
  DockWorld w;
  w.Started();
  MarkerImage outlier = w.Image();
  outlier.y += 0.1;
  EXPECT_EQ(w.est.AddMarker(outlier, w.t), MarkerResult::kOutlier);
  EXPECT_EQ(w.est.AddMarker(outlier, w.t), MarkerResult::kOutlier);
  EXPECT_EQ(w.est.AddMarker(outlier, w.t), MarkerResult::kDropped);
  EXPECT_FALSE(w.est.has_estimate());
  EXPECT_FALSE(w.est.Good(w.t));
  EXPECT_EQ(w.est.HeadingAccuracy(), kNoAccuracy);
  // A new start, at rest, from new images.
  w.Run(1.0, 0.0, 0.0, true);
  EXPECT_TRUE(w.est.has_estimate());
  EXPECT_LT(w.PositionError(), 0.002);
}

TEST(DockEstimator, GoodOnlyNearTheLastFix) {
  DockWorld w;
  w.Started();
  w.Run(0.48, -0.1, 0.0);
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(0.04, -0.1, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "more than 0.05 m since the image of the last fix";
  EXPECT_EQ(w.est.PositionAccuracy(w.t), kNoAccuracy);
  EXPECT_TRUE(w.est.has_estimate());
  w.Run(0.2, 0.0, 0.0, true);
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(1.02, 0.0, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "more than 1 s since the image of the last fix";
}

TEST(DockEstimator, TheFinalStretchIsGoodWithoutImages) {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  // Images end 0.08 m before the docked pose; from there blind to the contacts and 0.05 m past them.
  w.Run(0.2, -0.05, 0.0);
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(2.0, -0.05, 0.0);
  EXPECT_TRUE(w.est.Good(w.t)) << w.est.pose().x;
  w.Run(8.0, 0.0, 0.0);
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(2.0, 0.0, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "more than final_time since the last fix";
}

TEST(DockEstimator, TheFinalStretchNeedsAFixNearIt) {
  DockWorld w;
  w.x = -0.3;
  w.Started();
  // Without images from 0.3 m on: not good after 0.05 m, and not again in the blind distance.
  w.Run(5.0, -0.05, 0.0);
  EXPECT_GT(w.est.pose().x, -0.07);
  EXPECT_FALSE(w.est.Good(w.t));
}

TEST(DockEstimator, TheFinalStretchEndsAfterItsWay) {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.Run(2.6, -0.05, 0.0);
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(0.4, -0.05, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "more than final_way since the last fix";
}

// Mowing takes it through the garden for minutes: back at the station it starts anew from the marker.
TEST(DockEstimator, DrivenAwayFromTheMarkerItEndsAndStartsAnew) {
  DockWorld w;
  w.Started();
  w.Run(4.9, 0.1, 0.0);
  EXPECT_TRUE(w.est.has_estimate());
  w.Run(0.2, 0.1, 0.0);
  EXPECT_FALSE(w.est.has_estimate());
  w.Run(1.0, -0.1, 0.0, true);
  EXPECT_FALSE(w.est.has_estimate()) << "no start on the move";
  w.Run(2.4, 0.0, 0.0, true);
  EXPECT_TRUE(w.est.has_estimate());
  EXPECT_LT(w.PositionError(), 0.005);
}

TEST(DockEstimator, TheDriftOfTheWayDrivenInBetweenNeverAddsUp) {
  DockWorld w;
  w.yaw_reported = 5.0 * kDeg;
  for (int trip = 0; trip < 6; trip++) {
    w.Run(1.2, 0.0, 0.0);
    w.Run(1.2, 0.0, 0.0, true, 0.002);
    ASSERT_TRUE(w.est.Good(w.t)) << trip;
    EXPECT_LT(std::abs(w.HeadingError()), 0.5 * kDeg) << trip;
    w.gyro_error = 0.2 * kDeg;
    w.Run(40.0, 0.25, 0.1 * M_PI);
    w.gyro_error = 0.0;
  }
}

// Docked for longer than final_time with the contacts touching, then out: good through the blind distance and
// good_way past it, until the marker is in the image again.
TEST(DockEstimator, TheContactsKeepItGoodToLeave) {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.Run(1.8, -0.05, 0.0);
  ASSERT_TRUE(w.est.Good(w.t));
  for (int i = 0; i < 15; i++) {
    w.est.AtContacts(w.t);
    w.Run(1.0, 0.0, 0.0);
  }
  EXPECT_TRUE(w.est.Good(w.t));
  w.Run(0.7, 0.15, 0.0);
  EXPECT_TRUE(w.est.Good(w.t)) << "0.105 m off the contacts";
  EXPECT_NE(w.est.PositionAccuracy(w.t), kNoAccuracy);
  w.Run(0.2, 0.15, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "0.135 m off the contacts without an image";
}

TEST(DockEstimator, LeavingTheContactsTheMarkerTakesOver) {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.Run(1.8, -0.05, 0.0);
  w.est.AtContacts(w.t);
  w.Run(3.0, 0.0, 0.0);
  w.est.AtContacts(w.t);
  // Images again from 0.08 m off the docked pose on.
  w.Run(0.5, 0.15, 0.0);
  w.Run(2.0, 0.15, 0.0, true);
  EXPECT_TRUE(w.est.Good(w.t));
  EXPECT_LT(w.PositionError(), 0.01);
}

// Onto the contacts, which touch 1.7 cm before the docked pose, with wheels that slip: 5.7 cm too far by them (both
// as measured on a Tron).
DockWorld Slipped() {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.wheel_slip = 1.9;
  w.Run(1.26, -0.05, 0.0);
  w.wheel_slip = 1.0;
  EXPECT_NEAR(w.x, -0.017, 0.001);
  EXPECT_NEAR(w.est.pose().x, 0.04, 0.01);
  w.Run(1.2, 0.0, 0.0);
  w.est.AtContacts(w.t);
  return w;
}

TEST(DockEstimator, TheContactsSetThePlaceTheWheelsSlippedFrom) {
  DockWorld w = Slipped();
  EXPECT_NEAR(w.est.pose().x, 0.0, 1e-9);
  // As accurate as it says, and enough to drive on the station.
  EXPECT_LE(w.PositionError(), w.est.PositionAccuracy(w.t));
  EXPECT_LT(w.est.PositionAccuracy(w.t), 0.03);
  // The marker agrees on the way out.
  w.Run(3.0, 0.0, 0.0);
  w.est.AtContacts(w.t);
  w.Run(0.5, 0.15, 0.0);
  w.results.clear();
  w.Run(2.0, 0.15, 0.0, true);
  EXPECT_EQ(std::count(w.results.begin(), w.results.end(), MarkerResult::kOutlier), 0);
  EXPECT_TRUE(w.est.Good(w.t));
  EXPECT_LT(w.PositionError(), 0.01);
}

// An image taken before the contacts were confirmed that comes after it does not bring the place of the wheels back.
TEST(DockEstimator, ALateImageKeepsThePlaceOfTheContacts) {
  DockWorld w = Slipped();
  MarkerImage image = w.Image();
  image.time = w.t - 0.1;
  EXPECT_EQ(w.est.AddMarker(image, w.t), MarkerResult::kFused);
  w.Run(0.5, 0.0, 0.0);
  EXPECT_LT(w.PositionError(), 0.005);
}

// The driver tells the end of the contact late: standing on the way out is not at the contacts again.
TEST(DockEstimator, TheContactsSetThePlaceOncePerDocking) {
  DockWorld w = Slipped();
  w.Run(0.6, 0.15, 0.0);
  w.Run(1.2, 0.0, 0.0);
  w.est.AtContacts(w.t);
  EXPECT_NEAR(w.est.pose().x, -0.09, 0.005);
  // Back from where a way in begins they set it again.
  w.Run(3.0, 0.15, 0.0, true);
  w.Run(4.6, -0.1, 0.0, true);
  w.wheel_slip = 1.65;
  w.Run(1.6, -0.05, 0.0);
  w.wheel_slip = 1.0;
  w.Run(1.2, 0.0, 0.0);
  ASSERT_NEAR(w.x, -0.017, 0.001);
  ASSERT_GT(w.est.pose().x, 0.02);
  w.est.AtContacts(w.t);
  EXPECT_NEAR(w.est.pose().x, 0.0, 1e-9);
}

TEST(DockEstimator, BackByTheWheelsTheContactsSetThePlace) {
  DockConfig config;
  config.wheel_noise = 0.0125;
  DockWorld w(config);
  w.x = 0.0;
  w.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(w.est.StartAtContacts(w.t));
  // The start is at the contacts already, their late end changes nothing on the way out.
  w.Run(0.6, 0.15, 0.0);
  w.Run(1.2, 0.0, 0.0);
  w.est.AtContacts(w.t);
  EXPECT_NEAR(w.est.pose().x, -0.09, 0.005);
  w.Run(5.0, 0.1, 0.0);
  w.Run(5.4, -0.1, 0.0);
  w.wheel_slip = 1.65;
  w.Run(1.0, -0.05, 0.0);
  w.wheel_slip = 1.0;
  w.Run(1.2, 0.0, 0.0);
  ASSERT_NEAR(w.x, 0.0, 0.001);
  ASSERT_GT(w.PositionError(), 0.02);
  w.est.AtContacts(w.t);
  EXPECT_LT(w.PositionError(), 0.005);
}

TEST(DockEstimator, MovingTheContactsSetNoPlace) {
  DockWorld w;
  w.x = -0.05;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.est.AtContacts(w.t);
  EXPECT_NEAR(w.est.pose().x, -0.03, 0.002);
}

TEST(DockEstimator, TheContactsDoNotReviveAnEstimate) {
  DockWorld w;
  w.x = -0.1;
  w.Started();
  w.Run(0.2, -0.1, 0.0, true);
  w.Run(1.8, -0.05, 0.0);
  // Standing past final_time without the contacts: no longer good, and touching them later changes nothing.
  w.Run(13.0, 0.0, 0.0);
  ASSERT_FALSE(w.est.Good(w.t));
  w.est.AtContacts(w.t);
  EXPECT_FALSE(w.est.Good(w.t));
}

TEST(DockEstimator, ContactsFarFromTheStationCountForNothing) {
  DockWorld w;
  w.x = -0.5;
  w.Started();
  ASSERT_TRUE(w.est.Good(w.t));
  w.est.AtContacts(w.t);
  w.Run(0.6, 0.15, 0.0);
  EXPECT_FALSE(w.est.Good(w.t)) << "0.09 m without an image away from the station";
}

TEST(DockEstimator, ANewDockedHeadingDropsTheEstimate) {
  DockWorld w;
  w.Started();
  w.est.SetDockedHeading(M_PI);
  EXPECT_TRUE(w.est.has_estimate());
  w.est.SetDockedHeading(0.0);
  EXPECT_FALSE(w.est.has_estimate());
}

TEST(DockEstimator, MovesWithTheMotionsOfTheMapEstimate) {
  // Gyro offset and wheel scale are those of the Estimator: turned and driven the same.
  EstimatorConfig map_config;
  map_config.gyro.calibration_time = 1.0;
  Estimator map(map_config);
  map.SetWheelScale(1000.0, 950.0);
  DockWorld w;
  w.Settle();
  w.Run(1.0, 0.0, 0.0, true);
  ASSERT_TRUE(w.est.has_estimate());
  const Pose2 dock_before = w.est.pose();
  double t = w.t;
  const auto step = [&](double speed, double rate) {
    t += kStep;
    map.AddWheels(t, speed, 0.0);
    if (map.AddImu(t, rate + 0.01)) w.est.AddMotion(map.motion());
  };
  for (int i = 0; i < 100; ++i) step(0.0, 0.0);
  ASSERT_TRUE(map.calibrated());
  const Pose2 map_before = map.pose();
  for (int i = 0; i < 100; ++i) step(0.1, 0.2);
  EXPECT_NEAR(WrapAngle(w.est.pose().heading - dock_before.heading),
              WrapAngle(map.pose().heading - map_before.heading), 1e-12);
  EXPECT_NEAR(std::hypot(w.est.pose().x - dock_before.x, w.est.pose().y - dock_before.y),
              std::hypot(map.pose().x - map_before.x, map.pose().y - map_before.y), 1e-12);
}

TEST(DockEstimator, NoRestWhileTheGyroTurnsOnStandingWheels) {
  // The wheels report standing while the body turns at 0.1 rad/s, pushed or slipping: no start from images of
  // changing headings, only once the gyro offset holds again.
  EstimatorConfig map_config;
  map_config.gyro.calibration_time = 1.0;
  Estimator map(map_config);
  DockWorld w;
  double turn = 0.0;
  const auto run = [&](double seconds) {
    for (long i = 0; i < std::lround(seconds / kStep); ++i) {
      w.t += kStep;
      w.heading = WrapAngle(w.heading + turn * kStep);
      map.AddWheels(w.t, 0.0, 0.0);
      if (map.AddImu(w.t, turn + 0.01)) w.est.AddMotion(map.motion());
      if (i % 5 == 4) w.results.push_back(w.est.AddMarker(w.Image(), w.t));
    }
  };
  run(1.1);
  ASSERT_TRUE(map.calibrated());
  turn = 0.1;
  run(3.0);
  for (MarkerResult result : w.results) EXPECT_EQ(result, MarkerResult::kCollecting);
  turn = 0.0;
  run(2.5);
  ASSERT_TRUE(w.est.has_estimate());
  EXPECT_LT(std::abs(w.HeadingError()), 0.1 * kDeg);
  EXPECT_LT(w.PositionError(), 0.002);
}

// Off a station without RTK fixed: out, waiting there and back, on the wheels and the gyro alone, with the most
// wheel noise the localization takes (undock_wheel_noise).
TEST(DockEstimator, TheContactsStartIsGoodOutAndBackAgain) {
  for (const double noise : {0.0125, 0.015}) {
    SCOPED_TRACE(noise);
    DockConfig config;
    config.wheel_noise = noise;
    DockWorld world(config);
    world.x = 0.0;
    world.Run(2.0, 0.0, 0.0);
    ASSERT_TRUE(world.est.StartAtContacts(world.t));
    EXPECT_EQ(world.est.start_heading(), StartHeading::kContacts);
    // The limit of mowbite_safety and the follower on the Tron: 0.03 m on the station, 0.09 more per m away from it.
    const auto within = [&] {
      const Pose2 at = world.est.pose();
      return world.est.PositionAccuracy(world.t) <= 0.03 + 0.09 * std::hypot(at.x, at.y);
    };
    for (int i = 0; i < 10; i++) {
      world.Run(1.0, 0.1, 0.0);
      ASSERT_TRUE(within()) << i;
    }
    EXPECT_NEAR(world.est.pose().x, -1.0, 0.01);
    EXPECT_NEAR(world.est.pose().y, 0.0, 0.01);
    world.Run(150.0, 0.0, 0.0);
    ASSERT_TRUE(within());
    // Back as slow as onto the contacts, and past the station as the way back may lead.
    for (int i = 0; i < 26; i++) {
      world.Run(1.0, -0.04, 0.0);
      ASSERT_TRUE(within()) << i;
    }
    EXPECT_NEAR(world.est.pose().x, 0.04, 0.01);
  }
}

TEST(DockEstimator, TheContactsStartEndsAfterItsWayAndItsTime) {
  DockConfig config;
  config.wheel_noise = 0.0125;
  DockWorld far(config);
  far.x = 0.0;
  far.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(far.est.StartAtContacts(far.t));
  far.Run(22.0, 0.1, 0.0);
  EXPECT_TRUE(far.est.Good(far.t));
  far.Run(2.0, 0.1, 0.0);
  EXPECT_FALSE(far.est.has_estimate());
  DockWorld late(config);
  late.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(late.est.StartAtContacts(late.t));
  late.Run(299.0, 0.0, 0.0);
  EXPECT_TRUE(late.est.Good(late.t));
  late.Run(2.0, 0.0, 0.0);
  EXPECT_FALSE(late.est.Good(late.t));
}

TEST(DockEstimator, NoContactsStartUnmeasuredMovingOrWithoutTheDockedHeading) {
  DockWorld unmeasured;
  unmeasured.Run(2.0, 0.0, 0.0);
  EXPECT_FALSE(unmeasured.est.StartAtContacts(unmeasured.t));
  DockConfig config;
  config.wheel_noise = 0.0125;
  DockWorld moving(config);
  moving.Run(2.0, 0.1, 0.0);
  EXPECT_FALSE(moving.est.StartAtContacts(moving.t));
  DockEstimator unknown(config);
  unknown.AddMotion(Motion{1.0, 0.0, 0.0, 0.0, true});
  EXPECT_FALSE(unknown.StartAtContacts(1.0));
  EXPECT_FALSE(unknown.has_estimate());
}

// A docking by the marker right after a way out by the wheels: the marker starts anew, and its loss ends the estimate
// as always.
TEST(DockEstimator, TheMarkerStartsAnEstimateOfItsOwn) {
  DockConfig config = TronConfig();
  config.wheel_noise = 0.0125;
  DockWorld world(config);
  world.x = 0.0;
  world.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(world.est.StartAtContacts(world.t));
  world.Run(10.0, 0.1, 0.0);
  ASSERT_TRUE(world.est.Good(world.t));
  world.Run(0.2, 0.0, 0.0, true);
  EXPECT_FALSE(world.est.has_estimate());
  world.Run(3.0, 0.0, 0.0, true);
  ASSERT_TRUE(world.est.has_estimate());
  EXPECT_EQ(world.est.start_heading(), StartHeading::kMarker);
  world.Run(4.0, -0.1, 0.0, true);
  EXPECT_TRUE(world.est.Good(world.t));
  world.Run(2.0, -0.1, 0.0);
  EXPECT_FALSE(world.est.Good(world.t));
}

// Lifted, or the gyro silent for a while: neither wheels nor marker carry the estimate on, the next one starts at rest.
TEST(DockEstimator, DisturbedItStartsAnew) {
  DockConfig config = TronConfig();
  config.wheel_noise = 0.0125;
  DockWorld world(config);
  world.x = 0.0;
  world.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(world.est.StartAtContacts(world.t));
  ASSERT_TRUE(world.est.Good(world.t));
  world.est.Disturbed();
  EXPECT_FALSE(world.est.has_estimate());
  EXPECT_FALSE(world.est.Good(world.t));
  world.Run(3.0, 0.0, 0.0, true);
  ASSERT_TRUE(world.est.has_estimate());
  world.est.Disturbed();
  EXPECT_FALSE(world.est.has_estimate());
}

// The camera measures and sees nothing it can use yet: the wheels do not stand in for the marker meanwhile.
TEST(DockEstimator, TheMarkerMeasuresAndTheWheelsEnd) {
  DockConfig config = TronConfig();
  config.wheel_noise = 0.0125;
  DockWorld world(config);
  world.x = 0.0;
  world.Run(2.0, 0.0, 0.0);
  ASSERT_TRUE(world.est.StartAtContacts(world.t));
  EXPECT_TRUE(world.est.by_wheels());
  world.est.MarkerMeasures();
  EXPECT_FALSE(world.est.has_estimate());
  world.Run(3.0, 0.0, 0.0, true);
  ASSERT_TRUE(world.est.has_estimate());
  world.est.MarkerMeasures();
  EXPECT_TRUE(world.est.has_estimate());
}
