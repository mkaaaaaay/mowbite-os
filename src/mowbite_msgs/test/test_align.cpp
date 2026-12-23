#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <utility>

#include "mowbite_msgs/align.hpp"

namespace {

using mowbite_msgs::AlignBeyond;

TEST(AlignBeyond, NothingForAnAntennaAheadOfTheAxle) {
  EXPECT_NEAR(AlignBeyond(0.0, 0.0), 0.0, 1e-12);
  EXPECT_NEAR(AlignBeyond(0.07, 0.0), 0.0, 1e-12);
}

TEST(AlignBeyond, TwiceTheWayAnAntennaLiesBehindIt) {
  EXPECT_NEAR(AlignBeyond(-0.078, 0.0), 0.156, 1e-12);
  EXPECT_TRUE(std::isnan(AlignBeyond(std::nan(""), 0.0)));
}

// base_link of a pose without a heading lies anywhere on the circle of the lever around the antenna; the drive goes
// into any direction.
TEST(AlignBeyond, CoversEveryHeadingOfThePoseAndOfTheDrive) {
  const double way = mowbite_msgs::msg::DriveCommand::ALIGN_DISTANCE;
  for (const auto& [x, y] : {std::pair{0.07, 0.0}, {-0.078, 0.0}, {0.0, 0.2}, {0.3, -0.15}, {-0.2, 0.1}}) {
    double farthest = 0;
    for (double a = 0; a < 2 * M_PI; a += 0.01) {
      // The antenna at the origin: the true base_link faces along x, the pose assumed the direction a.
      const double from_x = -(x * std::cos(a) - y * std::sin(a));
      const double from_y = -(x * std::sin(a) + y * std::cos(a));
      farthest = std::max(farthest, std::hypot(way - x - from_x, -y - from_y));
    }
    EXPECT_LE(farthest, way + AlignBeyond(x, y) + 1e-9) << x << " " << y;
    EXPECT_GE(farthest, way + AlignBeyond(x, y) - 1e-3) << x << " " << y;
  }
}

}  // namespace
