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

// The fixes at 5 Hz of a first warmup, 3.2 s of them.
constexpr int kFirstWarmup = 17;

// Classifies fixes at 10 Hz for seconds, off by off m from where the estimate has the antenna; how many set it.
int Believed(FixGate& gate, double& t, double seconds, double off) {
  int count = 0;
  for (int i = 0; i < std::lround(10 * seconds); ++i) {
    t += 0.1;
    if (gate.Classify(t, Eigen::Vector2d(3 + off, 4), Eigen::Vector2d(3, 4)) == FixResult::kInitialized) count++;
  }
  return count;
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

// L4: the first fix starts a warmup, ten more that agree end it, but not before 3 s.
TEST(L4Warmup, TheFirstFixAndTenMoreSetTheEstimate) {
  GateConfig config;
  config.warmup_time = 0.0;
  FixGate gate(config);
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

// A receiver tells a wrong RTK fixed for a second or two: none is believed sooner than after 3 s, near or far.
TEST(L4Warmup, WrongFixesForTwoAndAHalfSecondsAreNotBelieved) {
  for (const double off : {0.6, 2.0, 6.0, 50.0}) {
    FixGate gate({});
    double t = 100;
    Feed(gate, t, kFirstWarmup, 3, 4);
    ASSERT_TRUE(gate.initialized());
    // After a gap.
    t += 6;
    EXPECT_EQ(Believed(gate, t, 2.5, off), 0) << off;
    EXPECT_EQ(Believed(gate, t, 3.3, 0), 1) << off;
    if (off < GateConfig().outlier_distance) continue;
    // In the middle of good ones.
    EXPECT_EQ(Believed(gate, t, 2.5, off), 0) << off;
    EXPECT_EQ(Believed(gate, t, 3.3, 0), 1) << off;
    // They stay: the receiver is right.
    EXPECT_EQ(Believed(gate, t, 4.3, off), 1) << off;
  }
}

// After a gap fixes where the estimate has the mower need their number alone, so that it stands no longer than it must.
TEST(L4Warmup, AfterAGapFixesNearTheEstimateCountSooner) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, kFirstWarmup, 3, 4);
  for (const double off : {0.0, 0.45}) {
    t += 6;
    EXPECT_EQ(Believed(gate, t, 1.1, off), 0) << off;
    EXPECT_EQ(Believed(gate, t, 0.1, off), 1) << off;
  }
}

// Fixes that jump about name no place; those of a driving mower do.
TEST(L4Warmup, FixesAgreeWithinTheWayBetweenThem) {
  FixGate gate({});
  double t = 100;
  for (int i = 0; i < 50; ++i) {
    t += 0.1;
    gate.Classify(t, Eigen::Vector2d(3 + (i % 2) * 0.5, 4), Eigen::Vector2d(3, 4));
    EXPECT_FALSE(gate.initialized());
  }
  // 0.5 m in each step, the heading of the estimate still wrong.
  gate.Forget();
  FixResult result = FixResult::kNotReady;
  for (int i = 0; i < kFirstWarmup; ++i) {
    t += 0.2;
    result = gate.Classify(t, Eigen::Vector2d(3 + i * 0.5, 4), Eigen::Vector2d(3, 4 - i * 0.5));
  }
  EXPECT_TRUE(gate.initialized());
  EXPECT_NE(result, FixResult::kRestarted);
}

TEST(L4Warmup, AFixFarFromTheLastStartsItAgain) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, 6, 3, 4);
  // Not with the estimate: it moved along with neither.
  const Eigen::Vector2d still(3, 4);
  t += 0.2;
  EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(9, 4), still), FixResult::kRestarted);
  for (int i = 0; i < 10; ++i) EXPECT_EQ(gate.Classify(t += 0.2, Eigen::Vector2d(9, 4), still), FixResult::kWarmup);
  EXPECT_FALSE(gate.initialized());
}

TEST(L4Warmup, FiveSecondsWithoutAFixStartItAgain) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, kFirstWarmup, 3, 4);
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
  Feed(gate, t, kFirstWarmup, 3, 4);
  t += 4.5;
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kFused);
}

TEST(L4Warmup, ForgetMakesTheNextOneAFirstOne) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, kFirstWarmup, 3, 4);
  gate.Forget();
  EXPECT_FALSE(gate.initialized());
  EXPECT_FALSE(gate.last_accepted());
  EXPECT_EQ(Feed(gate, t, 1, 3, 4), FixResult::kRestarted);
  Feed(gate, t, kFirstWarmup - 1, 3, 4);
  EXPECT_TRUE(gate.initialized());
  EXPECT_EQ(gate.reason(), WarmupReason::kFirst);
}

// L5: outliers are dropped, the eleventh in a row starts a warmup on GNSS.
TEST(L5Outliers, TheEleventhInARowStartsAWarmup) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, kFirstWarmup, 10, 20);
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
  // The estimate stays where it was until the warmup ends.
  const auto there = [&] { return gate.Classify(t += 0.2, Eigen::Vector2d(16.01, 20), Eigen::Vector2d(10, 20)); };
  for (int i = 0; i < 14; ++i) EXPECT_EQ(there(), FixResult::kWarmup);
  while (!gate.initialized() && t < 200) there();
  EXPECT_LT(t, 109);
  EXPECT_EQ(gate.reason(), WarmupReason::kOutliers);
}

TEST(L5Outliers, AnInlierBreaksTheRun) {
  FixGate gate({});
  double t = 100;
  Feed(gate, t, kFirstWarmup, 10, 20);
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
  Feed(gate, t, kFirstWarmup, 10, 20);
  t += 0.2;
  EXPECT_EQ(gate.Classify(t, Eigen::Vector2d(14.99, 20), Eigen::Vector2d(10, 20)), FixResult::kFused);
}

}  // namespace
