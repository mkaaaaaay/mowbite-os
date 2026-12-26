#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "mowbite_logic/station_keep_out.h"
#include "mowbite_logic/undocking.h"

namespace mowbite_logic {
namespace {

// The Tron from above (platform_tron/geometry.yaml), contacts 0.10 m behind base_link.
const Ring kTron{{0.605, 0.15},   {0.54, 0.235},   {-0.12, 0.235},
                 {-0.12, -0.235}, {0.54, -0.235}, {0.605, -0.15}};
constexpr double kContactX = -0.10;

double Deg(double degrees) {
  return degrees * M_PI / 180.0;
}

struct Bounds {
  double x0, x1, y0, y1;
};

Bounds BoundsOf(const Ring& ring) {
  Bounds b{ring[0].x, ring[0].x, ring[0].y, ring[0].y};
  for (const Point2& p : ring) {
    b.x0 = std::min(b.x0, p.x);
    b.x1 = std::max(b.x1, p.x);
    b.y0 = std::min(b.y0, p.y);
    b.y1 = std::max(b.y1, p.y);
  }
  return b;
}

// A station at the origin that is driven into going west: the docked mower faces east, the station lies west of it.
const DockPose kWest{0.0, 0.0, M_PI};

Ring WestBox() {
  return StationKeepOut(kWest, true, {}, kContactX);
}

// Straight from (x0, y0) to (x1, y1) with poses 0.08 m apart that face along it.
void Straight(std::vector<DockPose>* way, double x0, double y0, double x1, double y1) {
  const double heading = std::atan2(y1 - y0, x1 - x0);
  const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(x1 - x0, y1 - y0) / 0.08)));
  for (int i = 0; i <= steps; i++) {
    way->push_back({x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, heading});
  }
}

// Without a footprint: the box from the contacts 0.6 m on and 0.35 m to each side, 0.10 m around it.
TEST(StationKeepOut, WithoutAFootprintABoxBehindTheContacts) {
  const Ring ring = WestBox();
  ASSERT_EQ(ring.size(), 4u);
  const Bounds b = BoundsOf(ring);
  EXPECT_NEAR(b.x1, 0.0, 1e-9);
  EXPECT_NEAR(b.x0, -0.80, 1e-9);
  EXPECT_NEAR(b.y0, -0.45, 1e-9);
  EXPECT_NEAR(b.y1, 0.45, 1e-9);
}

TEST(StationKeepOut, WithoutClearanceTheFootprintItself) {
  const Bounds b = BoundsOf(StationKeepOut(kWest, true, {}, kContactX, 0.0));
  EXPECT_NEAR(b.x1, -0.10, 1e-9);
  EXPECT_NEAR(b.x0, -0.70, 1e-9);
  EXPECT_NEAR(b.y1, 0.35, 1e-9);
}

// Contacts in front: the mower drives in forwards and the station lies ahead of it.
TEST(StationKeepOut, ContactsInFrontPutTheBoxAhead) {
  const Ring ring = StationKeepOut(DockPose{2.0, 1.0, M_PI / 2}, false, {}, 0.35);
  const Bounds b = BoundsOf(ring);
  EXPECT_NEAR(b.y0, 1.25, 1e-9);
  EXPECT_NEAR(b.y1, 2.05, 1e-9);
  EXPECT_NEAR(b.x0, 1.55, 1e-9);
  EXPECT_NEAR(b.x1, 2.45, 1e-9);
}

TEST(StationKeepOut, NoneWithoutContactsAndWithoutAFootprint) {
  EXPECT_TRUE(StationKeepOut(kWest, true, {}, 0.0).empty());
  EXPECT_FALSE(StationKeepOut(kWest, true, {{-0.1, -0.2}, {-0.1, 0.2}, {-0.4, 0.0}}, 0.0).empty());
}

// The footprint of the platform counts instead of the box: its hull, the notch filled, grown by 0.10 m.
TEST(StationKeepOut, TheFootprintOfThePlatformIsItsHullGrown) {
  const Ring tower{{-0.09, -0.20}, {-0.09, 0.20}, {-0.30, 0.0}, {-0.45, 0.20}, {-0.45, -0.20}};
  const Ring ring = StationKeepOut(kWest, true, tower, kContactX);
  ASSERT_EQ(ring.size(), 4u);
  const Bounds b = BoundsOf(ring);
  EXPECT_NEAR(b.x1, 0.01, 1e-9);
  EXPECT_NEAR(b.x0, -0.55, 1e-9);
  EXPECT_NEAR(b.y0, -0.30, 1e-9);
  EXPECT_NEAR(b.y1, 0.30, 1e-9);
}

// A sharp corner is cut square: every point within 0.10 m of the footprint lies inside.
TEST(StationKeepOut, ASharpCornerKeepsItsClearance) {
  const Ring wedge{{0.0, 0.0}, {-1.0, 0.1}, {-1.0, -0.1}};
  const Ring ring = StationKeepOut(DockPose{0.0, 0.0, 0.0}, false, wedge, kContactX);
  for (double angle = -90; angle <= 90; angle += 10) {
    EXPECT_TRUE(InsideRing(ring, 0.099 * std::cos(Deg(angle)), 0.099 * std::sin(Deg(angle)))) << angle;
  }
  EXPECT_FALSE(InsideRing(ring, 0.25, 0.0));
}

// 02.12.2026 18:51 on the first Tron: 0.137 m beside the point in front of the station the planned way turned the
// mower round to the station and drove 0.34 m forwards towards it, up to the bumper.
TEST(StationOnWay, TheWayThatTurnsRoundTowardsTheStation) {
  const Ring keep_out = WestBox();
  const double x0 = 0.816;
  const double y0 = -0.136;
  std::vector<DockPose> way;
  Straight(&way, x0, y0, x0 - 0.33, y0);
  Straight(&way, way.back().x, way.back().y, 0.8, 0.0);
  way.push_back({0.8, 0.0, 0.0});
  const std::string problem = StationOnWay(keep_out, kTron, Deg(1.2), way);
  EXPECT_NE(problem.find("into the docking station"), std::string::npos) << problem;
  // The mower was stopped by its bumper at the fifth pose.
  EXPECT_NE(problem.find("at pose "), std::string::npos);
  EXPECT_LE(std::stoi(problem.substr(8)), 4) << problem;
}

// The usual approach: over the lawn to the point 0.8 m in front of the station, there round on the spot until the
// rear faces it.
TEST(StationOnWay, TheApproachAndItsTurnInFrontOfTheStationAreFree) {
  std::vector<DockPose> way;
  Straight(&way, 4.0, 1.5, 0.8, 0.0);
  way.push_back({0.8, 0.0, 0.0});
  EXPECT_EQ(StationOnWay(WestBox(), kTron, Deg(180), way), "");
}

// Leaving from where undocking ends: round on the spot 0.8 m in front of the station, then away.
TEST(StationOnWay, TheWayFromWhereUndockingEndsIsFree) {
  std::vector<DockPose> way;
  Straight(&way, 0.8, 0.0, 0.8, 3.0);
  EXPECT_EQ(StationOnWay(WestBox(), kTron, 0.0, way), "");
}

// A way across the station.
TEST(StationOnWay, AWayAcrossTheStationIsNot) {
  std::vector<DockPose> way;
  Straight(&way, -0.4, -2.0, -0.4, 2.0);
  EXPECT_NE(StationOnWay(WestBox(), kTron, Deg(90), way), "");
}

// Passing beside it with the body clear of the keep-out is free; 5 cm into it is not, 2 cm is within the tolerance.
TEST(StationOnWay, PassingBesideCountsTheBodyNotBaseLink) {
  const auto passing = [](double side) {
    std::vector<DockPose> way;
    Straight(&way, -2.5, side, 1.5, side);
    return StationOnWay(WestBox(), kTron, 0.0, way);
  };
  EXPECT_EQ(passing(0.45 + 0.235 + 0.01), "");
  EXPECT_EQ(passing(0.45 + 0.235 - 0.02), "");
  EXPECT_NE(passing(0.45 + 0.235 - 0.05), "");
}

// A turn on the spot beside the station: the front swings through the keep-out only on one of the two ways round,
// and the turn goes the shorter way.
TEST(StationOnWay, ATurnOnTheSpotIsCheckedAlongItsWayRound) {
  // base_link 0.5 m south of the keep-out, the front reaches 0.605 m.
  const DockPose at{-0.4, -0.95, 0.0};
  const auto turned = [&at](double from, double to) {
    const std::vector<DockPose> way{{at.x, at.y, Deg(to)}, {at.x + 0.08 * std::cos(Deg(to)), at.y + 0.08 * std::sin(Deg(to)), Deg(to)}};
    return StationOnWay(WestBox(), kTron, Deg(from), way);
  };
  EXPECT_NE(turned(20, 160), "");
  EXPECT_EQ(turned(-20, -160), "");
  EXPECT_EQ(turned(20, -20), "");
  // Half a turn may go either way round.
  EXPECT_NE(turned(0, -180), "");
  EXPECT_NE(turned(-10, 175), "");
}

// A turn at a pose in the middle of the way, by the heading before it.
TEST(StationOnWay, ATurnInTheMiddleOfTheWay) {
  std::vector<DockPose> way;
  Straight(&way, -2.0, -0.95, -0.4, -0.95);
  Straight(&way, -0.4, -0.95, -0.4 + 2.0 * std::cos(Deg(170)), -0.95 + 2.0 * std::sin(Deg(170)));
  const std::string problem = StationOnWay(WestBox(), kTron, 0.0, way);
  EXPECT_NE(problem, "");
}

// From 0.1 m in front of the docked pose the rear stands 0.02 m in the clearance: straight out is free, a turn on the
// spot there is not. With the front in the station itself no way is.
TEST(StationOnWay, FromInsideOnlyOut) {
  std::vector<DockPose> out;
  Straight(&out, 0.1, 0.0, 1.5, 0.0);
  EXPECT_EQ(StationOnWay(WestBox(), kTron, 0.0, out), "");
  EXPECT_NE(StationOnWay(WestBox(), kTron, Deg(90), out), "");
  std::vector<DockPose> back;
  Straight(&back, 0.476, 0.0, 1.5, 0.0);
  const std::string problem = StationOnWay(WestBox(), kTron, Deg(180), back);
  EXPECT_NE(problem.find("stands 0.03 m in the docking station"), std::string::npos) << problem;
}

TEST(StationOnWay, OnceOutTheWayPassesLikeAnyOther) {
  // Out to 1.5 m, round to the side and back past the station with the body side m off its middle.
  const auto passing = [](double side) {
    std::vector<DockPose> way;
    Straight(&way, 0.03, 0.0, 1.5, 0.0);
    Straight(&way, 1.5, 0.0, 1.5, side);
    Straight(&way, 1.5, side, -2.5, side);
    return StationOnWay(WestBox(), kTron, 0.0, way);
  };
  EXPECT_EQ(passing(0.45 + 0.235 + 0.01), "");
  EXPECT_NE(passing(0.45 + 0.235 - 0.05), "");
}

TEST(StationOnWay, NothingToCheckWithoutAKeepOutOrABody) {
  std::vector<DockPose> way;
  Straight(&way, -0.4, -2.0, -0.4, 2.0);
  EXPECT_EQ(StationOnWay({}, kTron, 0.0, way), "");
  EXPECT_EQ(StationOnWay(WestBox(), {}, 0.0, way), "");
  EXPECT_EQ(StationOnWay(WestBox(), kTron, 0.0, {}), "");
}

}  // namespace
}  // namespace mowbite_logic
