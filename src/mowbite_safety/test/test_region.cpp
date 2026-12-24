#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_safety/region.h"

using mowbite_safety::DistanceToRing;
using mowbite_safety::InsideRing;
using mowbite_safety::ParseRegion;
using mowbite_safety::Ring;
using mowbite_safety::Station;
using mowbite_safety::StationZone;

namespace {

const char* kMap = R"({
  "areas": [
    {"id": "a", "outline": [{"x": 0, "y": 0}, {"x": 10, "y": 0}, {"x": 10, "y": 6}, {"x": 0, "y": 6}],
     "properties": {"type": "mow", "name": "Lawn"}},
    {"id": "b", "outline": [{"x": 10, "y": 2}, {"x": 14, "y": 2}, {"x": 14, "y": 3}, {"x": 10, "y": 3}],
     "properties": {"type": "nav", "mowable": false}},
    {"id": "c", "outline": [{"x": 4, "y": 2}, {"x": 5, "y": 2}, {"x": 5, "y": 3}, {"x": 4, "y": 3}],
     "properties": {"type": "obstacle"}},
    {"id": "d", "outline": [{"x": 20, "y": 0}, {"x": 30, "y": 0}, {"x": 30, "y": 6}],
     "properties": {"type": "mow", "active": false}},
    {"id": "e", "outline": [{"x": 40, "y": 0}, {"x": 41, "y": 0}, {"x": 41, "y": 1}],
     "properties": {"type": "decor"}}
  ],
  "docking_stations": [
    {"position": {"x": 50, "y": 50}, "heading": 0, "properties": {"active": false}},
    {"position": {"x": -1, "y": 3}, "heading": 3.141592653589793}
  ]
})";

TEST(Region, KeepsInactiveAreasApartAndLeavesOutAMalformedOne) {
  std::string error;
  const auto region = ParseRegion(R"({"areas": [
    {"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}], "properties": {"type": "nav", "active": false}},
    {"outline": [{"x": 0, "y": 0}], "properties": {"type": "mow", "active": false}},
    {"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}],
     "properties": {"type": "obstacle", "active": false}}]})",
                                  &error);
  ASSERT_TRUE(region) << error;
  EXPECT_EQ(region->inactive.size(), 1u);
  EXPECT_TRUE(region->allowed.empty());
  EXPECT_TRUE(region->obstacles.empty());
}

}  // namespace

TEST(Region, InsideOutsideAndDistance) {
  const Ring lawn = {{0, 0}, {10, 0}, {10, 6}, {0, 6}};
  EXPECT_TRUE(InsideRing(lawn, 5, 3));
  EXPECT_FALSE(InsideRing(lawn, -0.1, 3));
  Ring closed = lawn;
  closed.push_back(closed.front());
  EXPECT_TRUE(InsideRing(closed, 9.9, 5.9));
  EXPECT_NEAR(DistanceToRing(lawn, -0.3, 3), 0.3, 1e-9);
  EXPECT_NEAR(DistanceToRing(closed, 5, 3), 3.0, 1e-9);
}

TEST(Region, ActiveMowNavObstacleAndTheFirstActiveStation) {
  std::string error = "old";
  const auto region = ParseRegion(kMap, &error);
  ASSERT_TRUE(region.has_value()) << error;
  EXPECT_EQ(error, "");
  // Inactive and decor areas count neither way.
  ASSERT_EQ(region->allowed.size(), 2u);
  EXPECT_TRUE(InsideRing(region->allowed[1], 12, 2.5));
  ASSERT_EQ(region->obstacles.size(), 1u);
  ASSERT_TRUE(region->station.has_value());
  EXPECT_DOUBLE_EQ(region->station->x, -1);
  EXPECT_DOUBLE_EQ(region->station->y, 3);
}

TEST(Region, AMapWithoutStationOrAreas) {
  std::string error;
  auto region = ParseRegion(R"({"areas": []})", &error);
  ASSERT_TRUE(region.has_value()) << error;
  EXPECT_TRUE(region->allowed.empty());
  EXPECT_FALSE(region->station.has_value());
}

TEST(Region, MalformedEntriesGiveNoRegion) {
  // A skipped entry could be an obstacle, so any malformed one refuses the whole map.
  const char* bad[] = {
      "not json",
      R"({"no_areas": []})",
      R"({"areas": [{"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}],
                     "properties": {"type": "obstacle", "active": "yes"}}]})",
      R"({"areas": [{"outline": [{"x": 0, "y": 0}, {"x": 1}, {"x": 1, "y": 1}], "properties": {"type": "obstacle"}}]})",
      R"({"areas": [{"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}], "properties": {"type": "mow"}}]})",
      R"({"areas": [{"properties": {"type": "nav"}}]})",
      R"({"areas": [{"outline": [], "properties": 5}]})",
      R"({"areas": [{"outline": [], "properties": {"type": 3}}]})",
      R"({"areas": [], "docking_stations": [{"position": {"x": 0, "y": 0}}]})",
      R"({"areas": [], "docking_stations": {"position": {"x": 0, "y": 0}, "heading": 0}})",
      R"({"areas": [5]})",
      R"({"areas": [{"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 0, "y": 0}],
                     "properties": {"type": "mow"}}]})",
      R"({"areas": [], "docking_stations": {}})",
      R"({"areas": [], "docking_stations": [{"heading": 0}]})",
      R"({"areas": [], "docking_stations": [{"position": {"x": 0, "y": 0}, "heading": 0, "properties": 5}]})",
  };
  for (const char* text : bad) {
    std::string error;
    EXPECT_FALSE(ParseRegion(text, &error).has_value()) << text;
    EXPECT_NE(error, "") << text;
  }
}

// A copy of a journal without its place holds the bare map: no text of the map, the same region or the same error.
TEST(Region, TheBareMapHasNoTextAndGivesTheSame) {
  const std::string point = R"({"x": 0, "y": 0, "note": "secret"})";
  const std::string ring = R"("outline": [)" + point + R"(, {"x": 4, "y": 0}, {"x": 4, "y": 3}])";
  const std::string named = R"("id": "secret", "note": "secret", )" + ring;
  const std::string station = R"("name": "secret", "position": )" + point + R"(, "heading": 0.5)";
  for (const std::string& map : {
           std::string(kMap),
           R"({"title": "secret", "areas": [{)" + named +
               R"(, "properties": {"type": "mow", "name": "secret", "address": {"street": "secret"}}}],
              "docking_stations": [{)" + station + R"(, "properties": {"name": "secret", "active": true}}]})",
           R"({"areas": [{)" + named + R"(, "properties": {"type": "secret"}}]})",
           R"({"areas": [{)" + named + R"(, "properties": {"type": ["secret"]}}]})",
           R"({"areas": [{)" + named + R"(, "properties": {"type": "nav", "active": "secret"}}]})",
           R"({"areas": [{)" + named + R"(, "properties": "secret"}]})",
           std::string(R"({"areas": [{"outline": "secret", "properties": {"type": "mow"}}]})"),
           std::string(R"({"areas": [{"outline": ["secret"], "properties": {"type": "mow"}}]})"),
           std::string(R"({"areas": [{"outline": [{"x": "secret", "y": {"z": "secret"}}],
                           "properties": {"type": "mow"}}]})"),
           std::string(R"({"areas": ["secret"]})"),
           std::string(R"({"areas": "secret"})"),
           std::string(R"({"areas": [], "docking_stations": "secret"})"),
           std::string(R"({"areas": [], "docking_stations": ["secret"]})"),
           std::string(R"({"areas": [], "docking_stations": [{"position": "secret", "heading": 1}]})"),
           std::string(R"({"areas": [], "docking_stations": [{"position": {"x": 1, "y": 2}, "heading": "secret"}]})"),
           std::string(R"({"note": "secret"})"),
           std::string(R"(["secret"])"),
           std::string("secret"),
           std::string(),
       }) {
    const std::string bare = mowbite_safety::BareMap(map);
    EXPECT_EQ(bare.find("secret"), std::string::npos) << bare;
    std::string error, bare_error;
    const auto region = ParseRegion(map, &error);
    const auto same = ParseRegion(bare, &bare_error);
    EXPECT_EQ(bare_error, error) << map;
    ASSERT_EQ(same.has_value(), region.has_value()) << map;
    if (!region) continue;
    const auto rings = [](const std::vector<Ring>& list) {
      std::vector<std::pair<double, double>> points;
      for (const Ring& one : list) {
        for (const auto& p : one) points.emplace_back(p.x, p.y);
        points.emplace_back(-1e9, -1e9);
      }
      return points;
    };
    EXPECT_EQ(rings(same->allowed), rings(region->allowed)) << map;
    EXPECT_EQ(rings(same->obstacles), rings(region->obstacles)) << map;
    EXPECT_EQ(rings(same->inactive), rings(region->inactive)) << map;
    ASSERT_EQ(same->station.has_value(), region->station.has_value()) << map;
    if (region->station) {
      EXPECT_EQ(same->station->x, region->station->x);
      EXPECT_EQ(same->station->y, region->station->y);
      EXPECT_EQ(same->station->heading, region->station->heading);
    }
  }
}

TEST(Region, StationZoneRunsAgainstTheHeading) {
  // Backing in going west (heading pi): the zone reaches 0.15 m past the station to the west and 2.1 m to the east.
  const Ring zone = StationZone(Station{-1, 3, M_PI}, 0.15, 2.1, 0.1);
  EXPECT_TRUE(InsideRing(zone, -1.1, 3));
  EXPECT_FALSE(InsideRing(zone, -1.2, 3));
  EXPECT_TRUE(InsideRing(zone, 1.0, 3.05));
  EXPECT_FALSE(InsideRing(zone, 1.2, 3));
  EXPECT_FALSE(InsideRing(zone, 0, 3.15));
  EXPECT_NEAR(DistanceToRing(zone, 0, 3.6), 0.5, 1e-9);
}

TEST(Region, TheErrorNamesTheEntry) {
  std::string error;
  ParseRegion(R"({"areas": [{"outline": [], "properties": {"type": "mow", "active": "yes"}}]})", &error);
  EXPECT_EQ(error, "map/json: area 0: active is not true or false");
  ParseRegion(R"({"areas": [{"outline": [], "properties": {"type": 3}}]})", &error);
  EXPECT_EQ(error, "map/json: area 0: type is not a text");
}

TEST(Region, TrianglesAndNotConvexAreas) {
  std::string error;
  const auto region = ParseRegion(R"({"areas": [{"outline": [{"x": 0, "y": 0}, {"x": 4, "y": 0}, {"x": 0, "y": 4}],
                                                  "properties": {"type": "mow"}}]})",
                                  &error);
  ASSERT_TRUE(region.has_value()) << error;
  ASSERT_EQ(region->allowed.size(), 1u);
  EXPECT_TRUE(InsideRing(region->allowed[0], 1, 1));
  EXPECT_FALSE(InsideRing(region->allowed[0], 3, 3));
  // An L: the notch is outside.
  const Ring l = {{0, 0}, {4, 0}, {4, 2}, {2, 2}, {2, 4}, {0, 4}};
  EXPECT_TRUE(InsideRing(l, 1, 3));
  EXPECT_FALSE(InsideRing(l, 3, 3));
}

TEST(Region, AnyOrderOfPoints) {
  // The first and the last point share y.
  const Ring lawn = {{0, 0}, {0, 6}, {10, 6}, {10, 0}};
  EXPECT_TRUE(InsideRing(lawn, 8, 1));
  EXPECT_NEAR(DistanceToRing(lawn, 8, -0.5), 0.5, 1e-9);
}

TEST(Region, PointsOnTheEdgeCountHalfOpen) {
  // On the west edge inside, on the east edge outside; S2 measures 0 to both.
  const Ring lawn = {{0, 0}, {10, 0}, {10, 6}, {0, 6}};
  EXPECT_TRUE(InsideRing(lawn, 0, 3));
  EXPECT_FALSE(InsideRing(lawn, 10, 3));
}

TEST(Region, ARingOfOnePointMeasuresToIt) {
  EXPECT_NEAR(DistanceToRing({{2, 2}, {2, 2}, {2, 2}, {2, 2}}, 2, 3), 1.0, 1e-9);
}

TEST(Region, BodyRadiusFromTheRectangleOrTheOutline) {
  using mowbite_safety::BodyRadius;
  EXPECT_NEAR(BodyRadius(0.60, 0.12, 0.45, {}), std::hypot(0.60, 0.225), 1e-12);
  // A body reaching further behind than ahead.
  EXPECT_NEAR(BodyRadius(0.2, 0.5, 0.4, {}), std::hypot(0.5, 0.2), 1e-12);
  EXPECT_NEAR(BodyRadius(0.60, 0.12, 0.45, {{0.7, 0.1}, {0.7, -0.1}, {-0.1, -0.3}, {-0.1, 0.3}}), std::hypot(0.7, 0.1),
              1e-12);
}

TEST(Region, ACircleFitsOnlyInsideOneAreaAndClearOfObstacles) {
  using mowbite_safety::CircleProblem;
  std::string error;
  const auto region = ParseRegion(kMap, &error);
  ASSERT_TRUE(region) << error;
  // Lawn 0..10 x 0..6, obstacle 4..5 x 2..3.
  EXPECT_EQ(CircleProblem(*region, 8.0, 3.0, 1.9), "");
  EXPECT_NE(CircleProblem(*region, 8.0, 3.0, 2.1).find("to the edge"), std::string::npos);
  EXPECT_NE(CircleProblem(*region, 1.5, 3.0, 1.6).find("to the edge"), std::string::npos);
  EXPECT_NE(CircleProblem(*region, 6.5, 3.0, 1.6).find("an obstacle"), std::string::npos);
  EXPECT_NE(CircleProblem(*region, 4.5, 2.5, 0.1).find("an obstacle"), std::string::npos);
  // Across two areas counts as not inside one: the navigation strip 10..14 x 2..3 is too narrow by itself.
  EXPECT_NE(CircleProblem(*region, 10.2, 2.5, 0.4).find("to the edge"), std::string::npos);
  // Outside of every area.
  EXPECT_NE(CircleProblem(*region, 16.0, 3.0, 0.1).find("0.00 m to the edge"), std::string::npos);
}
