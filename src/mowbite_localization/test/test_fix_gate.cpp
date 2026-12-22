#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mowbite_localization/fix_gate.h"

using namespace mowbite_localization;

namespace {

GnssFix Fixed(double x, double y, double accuracy = 0.02) {
  GnssFix fix;
  fix.solution = kSolutionRtkFixed;
  fix.accuracy = accuracy;
  fix.x = x;
  fix.y = y;
  return fix;
}

// Classifies fixes at 5 Hz from t, all at (x, y), with the estimate expecting the antenna there too.
FixResult Feed(FixGate& gate, double& t, int count, double x, double y) {
  FixResult result = FixResult::kNotReady;
  for (int i = 0; i < count; ++i) {
    t += 0.2;
    result = gate.Classify(t, Eigen::Vector2d(x, y), Eigen::Vector2d(x, y));
  }
  return result;
}

// L3: only RTK fixed with a good accuracy counts.
TEST(L3FixesThatCount, OnlyRtkFixedWithinTheAccuracy) {
  FixGate gate({});
  EXPECT_FALSE(gate.Reject(Fixed(1, 1), 0.0));
  GnssFix fl = Fixed(1, 1);
  fl.solution = kSolutionRtkFloat;
  EXPECT_EQ(gate.Reject(fl, 0.0), FixResult::kNotFixed);
  EXPECT_EQ(gate.Reject(Fixed(1, 1, 0.11), 0.0), FixResult::kInaccurate);
  EXPECT_EQ(gate.Reject(Fixed(1, 1, std::numeric_limits<double>::quiet_NaN()), 0.0), FixResult::kInaccurate);
  EXPECT_EQ(gate.Reject(Fixed(std::numeric_limits<double>::quiet_NaN(), 1), 0.0), FixResult::kInaccurate);
  gate.SetMaxAccuracy(0.01);
  EXPECT_EQ(gate.Reject(Fixed(1, 1, 0.02), 0.0), FixResult::kInaccurate);
}

TEST(FixGate, AnAccuracyOfZeroOrBelowIsNone) {
  FixGate gate{GateConfig{}};
  for (const double accuracy : {0.0, -1.0, -std::numeric_limits<double>::infinity(),
                                std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_EQ(gate.Reject(Fixed(0, 0, accuracy), 1.0), FixResult::kInaccurate) << accuracy;
  }
  EXPECT_FALSE(gate.Reject(Fixed(0, 0, 0.001), 1.0));
}

// With float_counts RTK float counts within the same accuracy; single, DGPS and dead reckoning never.
TEST(L3FixesThatCount, RtkFloatWithinTheAccuracyWhereThePlatformLetsIt) {
  GateConfig config;
  config.float_counts = true;
  FixGate gate(config);
  GnssFix fl = Fixed(1, 1, 0.08);
  fl.solution = kSolutionRtkFloat;
  EXPECT_FALSE(gate.Reject(fl, 0.0));
  EXPECT_FALSE(gate.Reject(Fixed(1, 1), 0.0));
  fl.accuracy = 0.11;
  EXPECT_EQ(gate.Reject(fl, 0.0), FixResult::kInaccurate);
  // A higher limit lets fixed further, float stays at 0.10 m.
  gate.SetMaxAccuracy(0.3);
  EXPECT_FALSE(gate.Reject(Fixed(1, 1, 0.25), 0.0));
  EXPECT_EQ(gate.Reject(fl, 0.0), FixResult::kInaccurate);
  fl.accuracy = 0.1;
  EXPECT_FALSE(gate.Reject(fl, 0.0));
  fl.accuracy = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(gate.Reject(fl, 0.0), FixResult::kInaccurate);
  for (uint8_t other : {0, 1, 2, 5}) {
    GnssFix fix = Fixed(1, 1);
    fix.solution = other;
    EXPECT_EQ(gate.Reject(fix, 0.0), FixResult::kNotFixed) << int(other);
  }
}

// RTK float counts for kFloatMaxTime s from its first fix that counted, then only after an RTK fixed that counts.
TEST(L3FixesThatCount, RtkFloatForAMinuteInARowOnly) {
  GateConfig config;
  config.float_counts = true;
  FixGate gate(config);
  GnssFix fl = Fixed(1, 1, 0.08);
  fl.solution = kSolutionRtkFloat;
  EXPECT_FALSE(gate.Reject(fl, 100.0));
  // A float that is too inaccurate neither counts nor stops the time.
  GnssFix bad = fl;
  bad.accuracy = 0.2;
  EXPECT_EQ(gate.Reject(bad, 130.0), FixResult::kInaccurate);
  EXPECT_FALSE(gate.Reject(fl, 100.0 + kFloatMaxTime));
  EXPECT_EQ(gate.Reject(fl, 100.1 + kFloatMaxTime), FixResult::kNotFixed);
  // Nor does an RTK fixed that does not count give float its time back.
  EXPECT_EQ(gate.Reject(Fixed(1, 1, 0.5), 170.0), FixResult::kInaccurate);
  EXPECT_EQ(gate.Reject(fl, 171.0), FixResult::kNotFixed);
  EXPECT_EQ(gate.Reject(fl, 1000.0), FixResult::kNotFixed);
  // Nor one that could count but that the estimate did not take.
  EXPECT_FALSE(gate.Reject(Fixed(1, 1), 1001.0));
  EXPECT_EQ(gate.Reject(fl, 1001.5), FixResult::kNotFixed);
  gate.FixedCounted();
  EXPECT_FALSE(gate.Reject(fl, 1002.0));
  EXPECT_FALSE(gate.Reject(fl, 1002.0 + kFloatMaxTime));
  EXPECT_EQ(gate.Reject(fl, 1003.0 + kFloatMaxTime), FixResult::kNotFixed);
}

// A clock that went back ends the time of float; forgetting the estimate gives it none.
TEST(L3FixesThatCount, TheTimeOfFloatDoesNotStartAgainByItself) {
  GateConfig config;
  config.float_counts = true;
  FixGate gate(config);
  GnssFix fl = Fixed(1, 1, 0.08);
  fl.solution = kSolutionRtkFloat;
  EXPECT_FALSE(gate.Reject(fl, 100.0));
  EXPECT_EQ(gate.Reject(fl, 99.0), FixResult::kNotFixed);
  EXPECT_EQ(gate.Reject(fl, 101.0), FixResult::kNotFixed);
  gate.Forget();
  EXPECT_EQ(gate.Reject(fl, 102.0), FixResult::kNotFixed);
  gate.FixedCounted();
  EXPECT_FALSE(gate.Reject(fl, 201.0));
  gate.SpendFloat();
  EXPECT_EQ(gate.Reject(fl, 202.0), FixResult::kNotFixed);
}

// L4: the first fix starts a warmup, ten more that agree end it.
TEST(L4Warmup, TheFirstFixAndTenMoreSetTheEstimate) {
  FixGate gate({});
  double t = 100;
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kRestarted);
  EXPECT_TRUE(gate.warming_up());
  for (int i = 0; i < 10; ++i) EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kWarmup);
  EXPECT_FALSE(gate.initialized());
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kInitialized);
  EXPECT_TRUE(gate.initialized());
  EXPECT_EQ(gate.reason(), WarmupReason::kFirst);
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kFused);
}

TEST(L4Warmup, AFixFarFromTheLastStartsItAgain) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 6, 3, 4);
  EXPECT_EQ(Feed(gate, t, 1, 9, 4), FixResult::kRestarted);
  for (int i = 0; i < 10; ++i) EXPECT_EQ(Feed(gate, t, 1, 9, 4), FixResult::kWarmup);
  EXPECT_EQ(Feed(gate, t, 1, 9, 4), FixResult::kInitialized);
}

TEST(L4Warmup, FiveSecondsWithoutAFixStartItAgain) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 3, 4);
  ASSERT_TRUE(gate.initialized());
  t += 4.9;
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kRestarted);
  EXPECT_FALSE(gate.initialized());
  EXPECT_EQ(gate.reason(), WarmupReason::kGap);
  EXPECT_EQ(Feed(gate, t, 10, 3, 4), FixResult::kWarmup);
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kInitialized);
  EXPECT_EQ(gate.reason(), WarmupReason::kGap);
}

TEST(L4Warmup, AShorterGapKeepsTheFusion) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 3, 4);
  t += 4.5;
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kFused);
}

TEST(L4Warmup, ForgetMakesTheNextOneAFirstOne) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 3, 4);
  gate.Forget();
  EXPECT_FALSE(gate.initialized());
  EXPECT_FALSE(gate.last_accepted());
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kRestarted);
  Feed(gate, t, 11, 3, 4);
  EXPECT_EQ(gate.reason(), WarmupReason::kFirst);
}

// L5: outliers are dropped, the eleventh in a row starts a warmup on GNSS.
TEST(L5Outliers, TheEleventhInARowStartsAWarmup) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 10, 20);
  const double accepted = *gate.last_accepted();
  for (int i = 0; i < 10; ++i) {
    t += 0.2;
    EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(16, 20), Eigen::Vector2d(10, 20)), FixResult::kOutlier);
  }
  EXPECT_TRUE(gate.initialized());
  EXPECT_DOUBLE_EQ(*gate.last_accepted(), accepted);
  t += 0.2;
  EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(16, 20), Eigen::Vector2d(10, 20)), FixResult::kOutlierReset);
  EXPECT_FALSE(gate.initialized());
  EXPECT_EQ(gate.reason(), WarmupReason::kOutliers);
  EXPECT_EQ(Feed(gate, t, 10, 16.01, 20), FixResult::kWarmup);
  EXPECT_EQ(Feed(gate, t, 1, 16.01, 20), FixResult::kInitialized);
  EXPECT_EQ(gate.reason(), WarmupReason::kOutliers);
}

TEST(L5Outliers, AnInlierBreaksTheRun) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 10, 20);
  for (int i = 0; i < 10; ++i) {
    t += 0.2;
    gate.Classify(t, Eigen::Vector2d(16, 20), Eigen::Vector2d(10, 20));
  }
  EXPECT_EQ(Feed(gate, t, 1, 10, 20), FixResult::kFused);
  t += 0.2;
  EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(16, 20), Eigen::Vector2d(10, 20)), FixResult::kOutlier);
}

TEST(L5Outliers, JustUnderFiveMetresIsNoOutlier) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 12, 10, 20);
  t += 0.2;
  EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(14.99, 20), Eigen::Vector2d(10, 20)), FixResult::kFused);
}

}  // namespace
