#include "mowbite_logic/inactive_area.h"

#include <gtest/gtest.h>

#include <cmath>

namespace mowbite_logic {
namespace {

Ring Box(double x0, double y0, double x1, double y1) {
  return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
}

const Ring kLawn = Box(0, 0, 12, 8);
const Ring kSeed = Box(4, 2, 8, 6);

}  // namespace

TEST(InactiveArea, DeepInsideNeedsMoreThanTheDepth) {
  EXPECT_TRUE(DeepInside({kSeed}, 6, 4, 0.1));
  EXPECT_FALSE(DeepInside({kSeed}, 4.05, 4, 0.1));
  EXPECT_FALSE(DeepInside({kSeed}, 3, 4, 0.1));
  EXPECT_FALSE(DeepInside({}, 6, 4, 0.1));
}

TEST(InactiveArea, CoversAWholeAreaOnly) {
  EXPECT_TRUE(Covers(kLawn, kSeed));
  EXPECT_TRUE(Covers(kLawn, kLawn));
  EXPECT_FALSE(Covers(kSeed, kLawn));
  EXPECT_FALSE(Covers(Box(0, 0, 6, 8), kSeed));
  // Every corner lies in it, an edge does not.
  const Ring u = {{0, 0}, {9, 0}, {9, 9}, {6, 9}, {6, 3}, {3, 3}, {3, 9}, {0, 9}};
  EXPECT_FALSE(Covers(u, Box(1, 1, 8, 8)));
  EXPECT_FALSE(Covers({}, kSeed));
  EXPECT_FALSE(Covers(kLawn, {}));
}

TEST(InactiveArea, TheNearestExitComesFirst) {
  const auto exits = ExitPoints(7.5, 4, {kSeed}, {kLawn}, {}, 0.6);
  ASSERT_FALSE(exits.empty());
  EXPECT_NEAR(exits[0].x, 8.6, 1e-6);
  EXPECT_NEAR(exits[0].y, 4, 0.11);
  EXPECT_LE(exits.size(), 6u);
  for (size_t i = 0; i < exits.size(); ++i) {
    EXPECT_FALSE(InsideRing(kSeed, exits[i].x, exits[i].y));
    EXPECT_GE(DistanceToRing(kSeed, exits[i].x, exits[i].y), 0.25 - 1e-6);
    for (size_t k = 0; k < i; ++k) EXPECT_GE(std::hypot(exits[i].x - exits[k].x, exits[i].y - exits[k].y), 1.0);
  }
}

TEST(InactiveArea, NoExitInAnObstacleOrOutsideTheAreas) {
  // Right of it an obstacle, below it the lawn ends.
  const auto exits = ExitPoints(7.5, 2.5, {kSeed}, {Box(0, 2, 12, 8)}, {Box(8, 0, 9, 8)}, 0.6);
  ASSERT_FALSE(exits.empty());
  for (const auto& p : exits) {
    EXPECT_GT(p.y, 2.0);
    EXPECT_TRUE(p.x < 8.0 || p.x > 9.0);
  }
  EXPECT_TRUE(ExitPoints(6, 4, {kSeed}, {kSeed}, {}, 0.6).empty());
  EXPECT_TRUE(ExitPoints(1, 1, {kSeed}, {kLawn}, {}, 0.6).empty());
}

TEST(InactiveArea, ANarrowStripBesideItIsAnExitToo) {
  // 0.6 m of lawn to the right, the rest of it is an obstacle: no room for the full clearance.
  const auto exits = ExitPoints(7.5, 4, {kSeed}, {kLawn}, {Box(8.6, 0, 12, 8)}, 0.6);
  ASSERT_FALSE(exits.empty());
  EXPECT_NEAR(exits[0].x, 8.25, 1e-6);
}

TEST(InactiveArea, NoExitIntoAnInactiveAreaBeside) {
  const auto exits = ExitPoints(7.5, 4, {kSeed, Box(8, 0, 12, 8)}, {kLawn}, {}, 0.6);
  ASSERT_FALSE(exits.empty());
  for (const auto& p : exits) EXPECT_LT(p.x, 8.0);
}

}  // namespace mowbite_logic
