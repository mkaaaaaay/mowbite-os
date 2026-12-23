// The blade that labours in dense grass (BladeLoad).
#include <gtest/gtest.h>

#include <limits>

#include "mowbite_logic/blade_load.h"

using namespace mowbite_logic;

namespace {

struct Blade {
  BladeLoad load;
  double t = 0;

  void Run(double rpm, double seconds) {
    for (const double end = t + seconds; t < end - 0.01;) load.OnSpeed(rpm, t += 0.1);
  }
};

}  // namespace

TEST(BladeLoad, ASpeedWellBelowTheUsualOneLaboursUntilItRunsFreely) {
  for (const double usual : {3000.0, -3000.0, 2400.0}) {
    Blade blade;
    blade.Run(usual, 20);
    EXPECT_FALSE(blade.load.Labours());
    // One clump is no dense grass.
    blade.Run(0.7 * usual, 0.5);
    blade.Run(usual, 5);
    EXPECT_FALSE(blade.load.Labours());
    blade.Run(0.8 * usual, kBladeLaboursFor + 0.3);
    EXPECT_TRUE(blade.load.Labours()) << usual;
    // Between the two limits it stays as it is.
    blade.Run(0.9 * usual, 5);
    EXPECT_TRUE(blade.load.Labours());
    blade.Run(usual, kBladeFreeFor - 0.5);
    EXPECT_TRUE(blade.load.Labours());
    blade.Run(usual, 1);
    EXPECT_FALSE(blade.load.Labours());
  }
}

TEST(BladeLoad, GettingUpToSpeedIsNoLoad) {
  Blade blade;
  for (double rpm = 0; rpm < 3000; rpm += 100) blade.Run(rpm, 0.1);
  blade.Run(3000, 10);
  EXPECT_FALSE(blade.load.Labours());
  EXPECT_NEAR(blade.load.Usual(), 3000, 30);
}

TEST(BladeLoad, ASinkingBatteryIsNoLoad) {
  Blade blade;
  blade.Run(3000, 20);
  // 20 % less over an hour.
  for (int i = 0; i < 3600; ++i) {
    blade.Run(3000 - 600.0 * i / 3600, 1);
    ASSERT_FALSE(blade.load.Labours()) << i;
  }
}

TEST(BladeLoad, ABladeThatStaysSlowerDoesNotSlowTheMowerForGood) {
  Blade blade;
  blade.Run(3000, 20);
  blade.Run(2400, 60);
  EXPECT_TRUE(blade.load.Labours());
  blade.Run(2400, 6 * 60);
  EXPECT_FALSE(blade.load.Labours());
}

TEST(BladeLoad, OffForgetsTheUsualSpeed) {
  Blade blade;
  blade.Run(3000, 20);
  blade.Run(2000, 3);
  ASSERT_TRUE(blade.load.Labours());
  blade.load.Off();
  EXPECT_FALSE(blade.load.Labours());
  // Another height or speed of the blade is learned anew.
  blade.Run(2000, 60);
  EXPECT_FALSE(blade.load.Labours());
  blade.load.OnSpeed(std::numeric_limits<double>::quiet_NaN(), blade.t);
  EXPECT_EQ(blade.load.Usual(), 0);
}

// A blade that tells no speed (0 all the time) slows nothing.
TEST(BladeLoad, NoSpeedIsNoLoad) {
  Blade blade;
  blade.Run(0, 60);
  EXPECT_FALSE(blade.load.Labours());
}
