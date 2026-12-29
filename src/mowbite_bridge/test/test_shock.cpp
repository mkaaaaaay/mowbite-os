#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mowbite_bridge/shock.h"

namespace mowbite_bridge {
namespace {

constexpr double kG = 9.80665;

TEST(Shock, TellsTheHighestOfAllAxesSinceTheLastCall) {
  ShockMeter meter;
  EXPECT_FALSE(meter.Take());
  meter.Add(0, 0, kG);
  meter.Add(3 * kG, 0, 4 * kG);
  meter.Add(0, 0, kG);
  EXPECT_NEAR(*meter.Take(), 5.0, 1e-9);
  EXPECT_FALSE(meter.Take());
  meter.Add(0, 0, -kG);
  EXPECT_NEAR(*meter.Take(), 1.0, 1e-9);
}

TEST(Shock, DropsWhatIsNotFinite) {
  ShockMeter meter;
  meter.Add(std::nan(""), 0, 0);
  meter.Add(0, std::numeric_limits<double>::infinity(), 0);
  EXPECT_FALSE(meter.Take());
}

class ShockPeak : public ::testing::Test {
 protected:
  // One second with a shock of g and robot_state at its end.
  void Second(double g, const std::string& job_id, bool driving) {
    meter_.Add(0, 0, g * kG);
    now_ += std::chrono::seconds(1);
    meter_.OnState(job_id, driving, now_);
  }
  double Peak() const {
    return meter_.peak().value_or(-1);
  }

  ShockMeter meter_;
  SteadyTime now_ = SteadyTime() + std::chrono::seconds(100);
};

TEST_F(ShockPeak, IsTheHighestOfTheJobAndStaysAfterIt) {
  Second(1, "a", true);
  EXPECT_FALSE(meter_.peak());
  Second(2.5, "a", true);
  Second(1.2, "a", true);
  EXPECT_NEAR(Peak(), 2.5, 1e-9);
  Second(6, "", false);
  Second(1, "", false);
  EXPECT_NEAR(Peak(), 2.5, 1e-9);
}

TEST_F(ShockPeak, GoesOnWithTheSameJobAfterChargingAndStartsAnewWithTheNext) {
  Second(1, "a", true);
  Second(3, "a", true);
  Second(1, "", false);
  Second(1, "a", true);
  Second(2, "a", true);
  EXPECT_NEAR(Peak(), 3.0, 1e-9);
  Second(4, "b", true);
  EXPECT_FALSE(meter_.peak());
  Second(1.5, "b", true);
  EXPECT_NEAR(Peak(), 1.5, 1e-9);
}

// Paused, in an emergency or in the hands of someone: nothing counts, also not what came just before it was told.
TEST_F(ShockPeak, CountsOnlyWhileTheMowerDrivesByItself) {
  Second(1, "a", true);
  Second(1.5, "a", true);
  Second(7, "a", false);
  Second(8, "a", false);
  Second(9, "a", true);
  EXPECT_NEAR(Peak(), 1.5, 1e-9);
  Second(2, "a", true);
  EXPECT_NEAR(Peak(), 2.0, 1e-9);
}

TEST_F(ShockPeak, DrivingWithoutAJobIsNone) {
  Second(1, "", true);
  Second(5, "", true);
  EXPECT_FALSE(meter_.peak());
}

TEST_F(ShockPeak, NothingCountsOverAGapOfTheStates) {
  Second(1, "a", true);
  Second(1.5, "a", true);
  meter_.Add(0, 0, 9 * kG);
  now_ += std::chrono::seconds(10);
  meter_.OnState("a", true, now_);
  EXPECT_NEAR(Peak(), 1.5, 1e-9);
}

}  // namespace
}  // namespace mowbite_bridge
