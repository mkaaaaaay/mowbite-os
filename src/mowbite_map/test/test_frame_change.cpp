#include <gtest/gtest.h>

#include <cmath>

#include "mowbite_map/frame_change.h"

using namespace mowbite_map;

namespace {

// At the edge of its zone: grid north lies 2.26 degrees off true north.
const Datum kAachen{50.775, 6.084, 230.0};

// A ring as the recorder leaves it: 40 points, 0.2 m apart but for the closing edge.
std::vector<Point> DrivenRing(double x, double y) {
  std::vector<Point> ring;
  const double radius = 40 * 0.2 / (2.0 * M_PI);
  for (int i = 0; i < 40; ++i) {
    ring.push_back({x + radius * std::cos(i * 2.0 * M_PI / 40), y + radius * std::sin(i * 2.0 * M_PI / 40)});
  }
  ring.push_back(ring.front());
  return ring;
}

Area MakeArea(const std::string& id, std::vector<Point> outline, const std::string& type = "mow") {
  Area area;
  area.id = id;
  area.type = type;
  area.outline = std::move(outline);
  return area;
}

std::vector<Point> Square(double x, double y) {
  return {{x, y}, {x + 5, y}, {x + 5, y + 5}, {x, y + 5}, {x, y}};
}

}  // namespace

TEST(FrameChange, KeepsThePlaceOnTheGround) {
  // From PROJ 9: topocentric to utm, less the datum on the grid.
  const struct {
    Datum datum;
    Point tangent, grid;
  } cases[] = {
      {{50.775, 6.084, 230.0}, {200.0, 0.0}, {199.86097, -7.88651}},
      {{50.775, 6.084, 230.0}, {-35.5, 120.25}, {-30.73353, 121.56633}},
      {{52.0, 9.0, 50.0}, {200.0, 0.0}, {199.91844, 0.00000}},
      {{52.0, 9.0, 50.0}, {-35.5, 120.25}, {-35.48552, 120.20096}},
      {{52.0, 14.99, 50.0}, {200.0, 0.0}, {199.91843, -0.02750}},
      {{52.0, 14.99, 50.0}, {-35.5, 120.25}, {-35.46899, 120.20584}},
      {{60.4, 5.3, 40.0}, {200.0, 0.0}, {199.70501, -11.22897}},
      {{60.4, 5.3, 40.0}, {-35.5, 120.25}, {-28.69620, 122.06586}},
      {{-37.8, 144.9, 30.0}, {200.0, 0.0}, {199.95268, 4.49381}},
      {{-37.8, 144.9, 30.0}, {-35.5, 120.25}, {-38.19349, 119.42397}},
  };
  for (const auto& c : cases) {
    const Point p = FrameChange(c.datum).ToGrid(c.tangent);
    EXPECT_NEAR(p.x, c.grid.x, 1e-4) << c.datum.lat << " " << c.datum.lon;
    EXPECT_NEAR(p.y, c.grid.y, 1e-4) << c.datum.lat << " " << c.datum.lon;
  }
}

TEST(FrameChange, TurnsADirectionWithThePlaces) {
  for (const Datum& datum : {kAachen, Datum{52.0, 14.99, 50.0}, Datum{-37.8, 144.9, 30.0}}) {
    const FrameChange change(datum);
    const Point far = change.ToGrid({10.0 * std::cos(0.7), 10.0 * std::sin(0.7)});
    EXPECT_NEAR(change.ToGridAngle(0.7), std::atan2(far.y, far.x), 1e-5);
  }
}

TEST(FrameChange, ADrivenAreaGoesToTheGridWithItsAngles) {
  const FrameChange change(kAachen);
  MapData map;
  map.areas.push_back(MakeArea("lawn", DrivenRing(50, 20)));
  map.areas[0].angle = 0.5;
  map.areas[0].other_properties = {{"recorded_body", {{"by", "a"}}}, {"angle_min", 0.25}, {"margin", 0.1},
                                   {"planner", {{"angle", 0.75}, {"angle_offset", 0.2}}}};
  const Point before = map.areas[0].outline[3];
  ChangeFrame(change, false, false, &map);
  const Area& lawn = map.areas[0];
  EXPECT_FALSE(lawn.frame_open);
  EXPECT_NEAR(lawn.outline[3].x, change.ToGrid(before).x, 5.1e-5);
  EXPECT_NEAR(lawn.outline[3].y, change.ToGrid(before).y, 5.1e-5);
  EXPECT_GT(std::hypot(lawn.outline[3].x - before.x, lawn.outline[3].y - before.y), 1.0);
  EXPECT_DOUBLE_EQ(*lawn.angle, change.ToGridAngle(0.5));
  EXPECT_DOUBLE_EQ(lawn.other_properties["angle_min"].get<double>(), change.ToGridAngle(0.25));
  EXPECT_EQ(lawn.other_properties["margin"], 0.1);
  EXPECT_DOUBLE_EQ(lawn.other_properties["planner"]["angle"].get<double>(), change.ToGridAngle(0.75));
  EXPECT_EQ(lawn.other_properties["planner"]["angle_offset"], 0.2);
}

TEST(FrameChange, AsksForWhatItCannotTell) {
  const FrameChange change(kAachen);
  MapData map;
  // Drawn, reshaped by hand after the drive, no trace of either.
  map.areas.push_back(MakeArea("drawn", DrivenRing(50, 20)));
  map.areas.back().other_properties = {{"recorded_body", {{"by", "a"}}}, {"drawn", true}};
  map.areas.push_back(MakeArea("reshaped", Square(30, 30), "obstacle"));
  map.areas.back().other_properties = {{"recorded_body", {{"by", "a"}}}};
  map.areas.push_back(MakeArea("plain", DrivenRing(50, 40), "nav"));
  map.areas.back().active = false;
  map.docking_stations.push_back({"dock", "", true, {40.0, 0.0}, 1.0, json::object(), std::nullopt});
  const MapData before = map;
  ChangeFrame(change, false, false, &map);
  const char* hints[] = {"drawn", "driven", ""};
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(map.areas[i].frame_open) << i;
    EXPECT_EQ(map.areas[i].frame_open->hint, hints[i]);
    EXPECT_EQ(map.areas[i].outline[1].x, before.areas[i].outline[1].x) << "it moved before the answer";
    ASSERT_EQ(map.areas[i].frame_open->points.size(), before.areas[i].outline.size());
    EXPECT_NEAR(map.areas[i].frame_open->points[1].y, change.ToGrid(before.areas[i].outline[1]).y, 5.1e-5);
    EXPECT_GT(map.areas[i].frame_open->moved_m, 1.0);
  }
  const DockingStation& dock = map.docking_stations[0];
  ASSERT_TRUE(dock.frame_open);
  EXPECT_EQ(dock.position.x, 40.0);
  EXPECT_EQ(dock.heading, 1.0);
  EXPECT_DOUBLE_EQ(dock.frame_open->heading, change.ToGridAngle(1.0));
  EXPECT_NEAR(dock.frame_open->moved_m, 40.0 * 0.0394, 0.1);
}

TEST(FrameChange, ADecorOrDraftStaysAsDrawnWithoutAQuestion) {
  MapData map;
  map.areas.push_back(MakeArea("pond", Square(50, 50), "decor"));
  map.areas.push_back(MakeArea("idea", Square(60, 50), "draft"));
  ChangeFrame(FrameChange(kAachen), false, false, &map);
  for (const Area& area : map.areas) EXPECT_FALSE(area.frame_open);
  EXPECT_EQ(map.areas[0].outline[0].x, 50.0);
  EXPECT_EQ(map.areas[1].outline[0].x, 60.0);
}

// A draft that was driven round turns with the lawn, also after its shape was changed by hand.
TEST(FrameChange, ARecordedDraftTurnsWithoutAQuestion) {
  MapData map;
  map.areas.push_back(MakeArea("idea", Square(60, 50), "draft"));
  map.areas[0].other_properties["recorded_body"] = json{{"by", "x"}};
  const Point corner = map.areas[0].outline[0];
  ChangeFrame(FrameChange(kAachen), false, false, &map);
  EXPECT_FALSE(map.areas[0].frame_open);
  EXPECT_NEAR(map.areas[0].outline[0].x, FrameChange(kAachen).ToGrid(corner).x, 5.1e-5);
}

TEST(FrameChange, AnAreaOfAMapFromOpenMowerRatherStays) {
  for (const bool from_openmower : {true, false}) {
    MapData map;
    map.areas.push_back(MakeArea("lawn", Square(60, 50), "mow"));
    map.areas.push_back(MakeArea("new", Square(70, 50), "mow"));
    map.areas[1].other_properties["recorded_body"] = json{{"by", "x"}};
    ChangeFrame(FrameChange(kAachen), false, from_openmower, &map);
    EXPECT_EQ(map.areas[0].frame_open->hint, from_openmower ? "drawn" : "");
    EXPECT_EQ(map.areas[1].frame_open->hint, "driven");
  }
}

TEST(FrameChange, AsksNothingWhereTheFramesAreTheSame) {
  // On the central meridian, and beside the datum.
  for (const auto& [datum, at] : {std::pair<Datum, double>{{52.0, 9.0, 50.0}, 30.0}, {kAachen, -4.8}}) {
    MapData map;
    map.areas.push_back(MakeArea("lawn", at < 0 ? std::vector<Point>{{0, 0}, {0.5, 0}, {0.5, 0.5}, {0, 0}}
                                                : Square(at, at)));
    map.docking_stations.push_back({"dock", "", true, {0.1, 0.1}, 1.0, json::object(), std::nullopt});
    ChangeFrame(FrameChange(datum), false, false, &map);
    EXPECT_FALSE(map.areas[0].frame_open);
    // The heading of a station turns wherever it stands.
    EXPECT_EQ(map.docking_stations[0].frame_open.has_value(), at < 0);
  }
}

TEST(FrameChange, AMapFromOpenMowerStays) {
  MapData map;
  map.areas.push_back(MakeArea("lawn", Square(50, 50)));
  map.docking_stations.push_back({"dock", "", true, {40.0, 0.0}, 1.0, json::object(), std::nullopt});
  ChangeFrame(FrameChange(kAachen), true, false, &map);
  EXPECT_FALSE(map.areas[0].frame_open);
  EXPECT_FALSE(map.docking_stations[0].frame_open);
  EXPECT_EQ(map.areas[0].outline[0].x, 50.0);
}
