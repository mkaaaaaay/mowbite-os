#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "mowbite_logic/mowing_plan.h"

using namespace mowbite_logic;

namespace {

// A garden: a lawn with a tree on it, a path (nav) beside it, a second lawn that is not mowed, a bed that is not active.
const char* kMap = R"({
  "areas": [
    {"id": "lawn", "properties": {"name": "Front", "type": "mow", "angle": 0.5, "outline_count": 2},
     "outline": [{"x": 0, "y": 0}, {"x": 10, "y": 0}, {"x": 10, "y": 6}, {"x": 0, "y": 6}, {"x": 0, "y": 0}]},
    {"id": "tree", "properties": {"type": "obstacle"},
     "outline": [{"x": 4, "y": 2}, {"x": 5, "y": 2}, {"x": 5, "y": 3}, {"x": 4, "y": 2}]},
    {"id": "old tree", "properties": {"type": "obstacle", "active": false},
     "outline": [{"x": 7, "y": 2}, {"x": 8, "y": 2}, {"x": 8, "y": 3}, {"x": 7, "y": 2}]},
    {"id": "path", "properties": {"type": "nav"},
     "outline": [{"x": 10, "y": 2}, {"x": 14, "y": 2}, {"x": 14, "y": 3}, {"x": 10, "y": 2}]},
    {"id": "back", "properties": {"type": "mow", "mowable": false},
     "outline": [{"x": 14, "y": 0}, {"x": 20, "y": 0}, {"x": 20, "y": 6}, {"x": 14, "y": 0}]},
    {"id": "side", "properties": {"type": "mow", "angle": 1.0, "outline_overlap_count": 1, "outline_offset": 0.05},
     "outline": [{"x": 0, "y": 10}, {"x": 5, "y": 10}, {"x": 5, "y": 15}, {"x": 0, "y": 10}]},
    {"id": "bed", "properties": {"type": "mow", "active": false},
     "outline": [{"x": 30, "y": 0}, {"x": 31, "y": 0}, {"x": 31, "y": 1}, {"x": 30, "y": 0}]},
    {"id": "wish", "properties": {"type": "draft"},
     "outline": [{"x": 40, "y": 0}, {"x": 41, "y": 0}, {"x": 41, "y": 1}, {"x": 40, "y": 0}]}
  ],
  "docking_stations": []
})";

MowingPlanner PlannerWithMap() {
  MowingPlanner planner;
  planner.SetMap(kMap);
  planner.SetMapStatus(true, Reason());
  return planner;
}

json Params(const char* text) {
  return json::parse(text);
}

}  // namespace

TEST(MowingPlanParams, WantAnObject) {
  MowingPlanner planner = PlannerWithMap();
  for (const char* text : {"null", "[]", "\"lawn\"", "3"}) {
    const PlanQuestion q = planner.Prepare(json::parse(text));
    EXPECT_FALSE(q.ok) << text;
    EXPECT_EQ(q.code, -32602) << text;
    EXPECT_EQ(q.message, "parameters must be an object") << text;
  }
}

TEST(MowingPlanParams, RefuseWhatIsNotValidWithTheNameOfTheParameter) {
  MowingPlanner planner = PlannerWithMap();
  const std::vector<std::pair<const char*, const char*>> cases = {
      {R"({"area_id": 3})", "non-string parameter: area_id"},
      {R"({"area_id": "tree"})", "no mowing area with id: tree"},
      {R"({"area_id": "nobody"})", "no mowing area with id: nobody"},
      {R"({"area_id": "back"})", "no mowing area with id: back"},
      {R"({"area_id": "bed"})", "no mowing area with id: bed"},
      {R"({"area_id": "wish"})", "no mowing area with id: wish"},
      {R"({"area_id": "lawn", "outline": 3})", "parameter is not a list of points: outline"},
      {R"({"outline": [{"x": 0}]})", "point without numeric x and y in parameter: outline"},
      {R"({"outline": [{"x": 0, "y": "1"}]})", "point without numeric x and y in parameter: outline"},
      {R"({"outline": [{"x": 0, "y": 1e300}]})", "point out of range in parameter: outline"},
      {R"({"area_id": "lawn", "obstacles": {}})", "parameter is not a list of polygons: obstacles"},
      {R"({"area_id": "lawn", "obstacles": [[{"x": 0}]]})", "point without numeric x and y in parameter: obstacles"},
      {R"({"area_id": "lawn", "angle": "0.5"})", "non-numeric parameter: angle"},
      {R"({"area_id": "lawn", "outline_offset": null})", "non-numeric parameter: outline_offset"},
      {R"({"area_id": "lawn", "outline_count": 1.5})", "parameter is not a whole number from 0 to 255: outline_count"},
      {R"({"area_id": "lawn", "outline_count": -1})", "parameter is not a whole number from 0 to 255: outline_count"},
      {R"({"area_id": "lawn", "outline_overlap_count": 256})",
       "parameter is not a whole number from 0 to 255: outline_overlap_count"},
      {R"({})", "the area needs at least 3 outline points (area_id or outline)"},
      {R"({"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}]})", "the area needs at least 3 outline points (area_id or outline)"},
  };
  for (const auto& [text, message] : cases) {
    const PlanQuestion q = planner.Prepare(Params(text));
    EXPECT_FALSE(q.ok) << text;
    EXPECT_EQ(q.code, -32602) << text;
    EXPECT_EQ(q.message, message) << text;
  }
}

TEST(MowingPlanMap, TakesTheAreaItsObstaclesAndWhereTheMowerMayDrive) {
  MowingPlanner planner = PlannerWithMap();
  const PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  ASSERT_TRUE(q.ok) << q.message;
  EXPECT_EQ(q.area_id, "lawn");
  // The ring is given once, not closed.
  ASSERT_EQ(q.request.boundary.size(), 4u);
  EXPECT_DOUBLE_EQ(q.request.boundary[2].x, 10);
  EXPECT_DOUBLE_EQ(q.request.boundary[2].y, 6);
  // Only the active obstacle; the planner leaves out those outside of the area.
  ASSERT_EQ(q.request.obstacles.size(), 1u);
  EXPECT_DOUBLE_EQ(q.request.obstacles[0][0].x, 4);
  // The nav area and the other mowing areas that are active, even the one that is not mowed; not the area itself.
  ASSERT_EQ(q.request.drivable_areas.size(), 3u);
  EXPECT_DOUBLE_EQ(q.request.drivable_areas[0][0].x, 10);
  EXPECT_DOUBLE_EQ(q.request.drivable_areas[1][0].x, 14);
  EXPECT_DOUBLE_EQ(q.request.drivable_areas[2][0].y, 10);
}

TEST(MowingPlanMap, NeedsAMapThatFitsTheDatum) {
  MowingPlanner planner;
  planner.SetMap(kMap);
  // No status yet
  PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  EXPECT_FALSE(q.ok);
  EXPECT_EQ(q.code, -32000);
  EXPECT_EQ(q.message, "Cannot plan from the map: The map status is not known yet");

  planner.SetMapStatus(false, MapReason(MapDatum::kMismatch,
                                        "The map was recorded for the datum 52.0000000, 9.0000000, the datum in use is far away"));
  q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  EXPECT_EQ(q.code, -32000);
  EXPECT_EQ(q.message,
            "Cannot plan from the map: The map was recorded for the datum 52.0000000, 9.0000000, the datum in use is far away");

  planner.SetMapStatus(false, Reason());
  EXPECT_EQ(planner.Prepare(Params(R"({"area_id": "lawn"})")).message,
            "Cannot plan from the map: The map does not fit the datum in use");

  planner.SetMapStatus(true, Reason());
  EXPECT_TRUE(planner.Prepare(Params(R"({"area_id": "lawn"})")).ok);
}

TEST(MowingPlanMap, AnOutlineInTheRequestNeedsNoMap) {
  MowingPlanner planner;
  const PlanQuestion q = planner.Prepare(Params(R"({
    "outline": [{"x": 0, "y": 0}, {"x": 4, "y": 0}, {"x": 4, "y": 3}, {"x": 0, "y": 3}, {"x": 0, "y": 0}],
    "obstacles": [[{"x": 1, "y": 1}, {"x": 2, "y": 1}, {"x": 2, "y": 2}]]})"));
  ASSERT_TRUE(q.ok) << q.message;
  EXPECT_EQ(q.area_id, "");
  EXPECT_EQ(q.request.boundary.size(), 4u);
  ASSERT_EQ(q.request.obstacles.size(), 1u);
  EXPECT_EQ(q.request.obstacles[0].size(), 3u);
  EXPECT_TRUE(q.request.drivable_areas.empty());
}

TEST(MowingPlanMap, AnOutlineAndObstaclesInTheRequestReplaceThoseOfTheArea) {
  MowingPlanner planner = PlannerWithMap();
  const PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn",
    "outline": [{"x": 0, "y": 0}, {"x": 2, "y": 0}, {"x": 2, "y": 2}],
    "obstacles": []})"));
  ASSERT_TRUE(q.ok) << q.message;
  EXPECT_EQ(q.area_id, "lawn");
  EXPECT_EQ(q.request.boundary.size(), 3u);
  EXPECT_TRUE(q.request.obstacles.empty());
  EXPECT_EQ(q.request.drivable_areas.size(), 3u);
}

TEST(MowingPlanMap, ANewMapReplacesTheOldOne) {
  MowingPlanner planner = PlannerWithMap();
  planner.SetMap(R"({"areas": [], "docking_stations": []})");
  EXPECT_EQ(planner.Prepare(Params(R"({"area_id": "lawn"})")).message, "no mowing area with id: lawn");
  planner.SetMap("{not json");
  const PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  EXPECT_EQ(q.code, -32000);
  EXPECT_EQ(q.message, "Cannot plan from the map: The map is not readable");
}

// The shape of an area follows what its plan is made of: its outline, the other mow and nav areas, inactive ones too,
// and the active obstacles; not inactive obstacles or drafts.
TEST(MowingPlanMap, TheShapeOfAnAreaFollowsWhatItsPlanIsMadeOf) {
  const auto shapes = [](const std::string& map) {
    MowingPlanner planner;
    planner.SetMapStatus(true, Reason());
    planner.SetMap(map);
    std::map<std::string, uint64_t> by_id;
    for (const auto& area : planner.MowAreas()) by_id[area.id] = area.shape;
    return by_id;
  };
  const std::string map = kMap;
  const auto base = shapes(map);
  ASSERT_EQ(base.size(), 4u);
  EXPECT_NE(base.at("lawn"), base.at("side"));
  EXPECT_EQ(shapes(map), base);
  const auto replaced = [&map](const std::string& from, const std::string& to) {
    std::string changed = map;
    changed.replace(changed.find(from), from.size(), to);
    return changed;
  };
  // The lawn's own corner: the lawn and the areas that drive on it.
  auto other = shapes(replaced(R"({"x": 10, "y": 6})", R"({"x": 11, "y": 6})"));
  EXPECT_NE(other.at("lawn"), base.at("lawn"));
  EXPECT_NE(other.at("side"), base.at("side"));
  // An inactive area: every one, no way goes over it.
  other = shapes(replaced(R"({"x": 31, "y": 1})", R"({"x": 31, "y": 2})"));
  EXPECT_NE(other.at("bed"), base.at("bed"));
  EXPECT_NE(other.at("lawn"), base.at("lawn"));
  // An active obstacle moved: every area.
  other = shapes(replaced(R"({"x": 5, "y": 3})", R"({"x": 5, "y": 4})"));
  EXPECT_NE(other.at("lawn"), base.at("lawn"));
  EXPECT_NE(other.at("side"), base.at("side"));
  // The nav path and a neighbour the job passes over: every other area, the planner drives on them.
  other = shapes(replaced(R"({"x": 14, "y": 3})", R"({"x": 14, "y": 4})"));
  EXPECT_NE(other.at("lawn"), base.at("lawn"));
  EXPECT_NE(other.at("side"), base.at("side"));
  other = shapes(replaced(R"({"x": 20, "y": 6})", R"({"x": 20, "y": 7})"));
  EXPECT_NE(other.at("lawn"), base.at("lawn"));
  EXPECT_NE(other.at("side"), base.at("side"));
  // The lawn's neighbour switched off: no longer a way for the others.
  other = shapes(
      replaced(R"("type": "mow", "mowable": false})", R"("type": "mow", "mowable": false, "active": false})"));
  EXPECT_NE(other.at("side"), base.at("side"));
  // The inactive obstacle and the draft: none.
  EXPECT_EQ(shapes(replaced(R"({"x": 8, "y": 3})", R"({"x": 8, "y": 4})")), base);
  EXPECT_EQ(shapes(replaced(R"({"x": 41, "y": 1})", R"({"x": 41, "y": 2})")), base);
  // A cutting height of an area: no other plan.
  EXPECT_EQ(shapes(replaced(R"("outline_count": 2})", R"("outline_count": 2, "mow_height_mm": 45})")), base);
}

TEST(MowingPlanMap, TheCuttingHeightOfAnArea) {
  MowingPlanner planner;
  planner.SetMapStatus(true, Reason());
  std::string map = kMap;
  const std::string from = R"("outline_count": 2})";
  map.replace(map.find(from), from.size(), R"("outline_count": 2, "mow_height_mm": 45})");
  planner.SetMap(map);
  EXPECT_EQ(planner.MowHeight("lawn"), std::optional<double>(45));
  EXPECT_EQ(planner.MowHeight("side"), std::nullopt);
  EXPECT_EQ(planner.MowHeight("nowhere"), std::nullopt);
  EXPECT_EQ(planner.MowHeight(""), std::nullopt);
}

TEST(MowingPlanMap, AMapWithTheWrongTypeOfAPropertyIsNotPlannedFrom) {
  MowingPlanner planner;
  planner.SetMapStatus(true, Reason());
  planner.SetMap(R"({"areas": [{"id": "lawn", "properties": {"type": "mow", "active": "yes"},
                                "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]}]})");
  const PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  EXPECT_EQ(q.code, -32000);
  EXPECT_EQ(q.message, "Cannot plan from the map: The map is not readable");
  // An outline in the request still works.
  EXPECT_TRUE(planner.Prepare(Params(R"({"outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]})")).ok);
}

TEST(MowingPlanRequest, CarriesOnlyWhatTheRequestSets) {
  MowingPlanner planner = PlannerWithMap();
  // The areas have an angle, counts and an offset in the map: the planner reads those itself.
  for (const char* area : {"lawn", "side"}) {
    const PlanQuestion q = planner.Prepare(json{{"area_id", area}});
    ASSERT_TRUE(q.ok) << q.message;
    EXPECT_EQ(q.request.perimeter_passes, -1) << area;
    EXPECT_FALSE(q.request.lane_overlap_passes.has_value()) << area;
    EXPECT_FALSE(q.request.perimeter_offset.has_value()) << area;
    EXPECT_FALSE(q.request.use_angle) << area;
  }
  const PlanQuestion outline = planner.Prepare(Params(R"({"outline": [{"x": 0, "y": 0}, {"x": 2, "y": 0}, {"x": 2, "y": 2}]})"));
  ASSERT_TRUE(outline.ok);
  EXPECT_EQ(outline.request.perimeter_passes, -1);
  EXPECT_FALSE(outline.request.lane_overlap_passes.has_value());
  EXPECT_FALSE(outline.request.perimeter_offset.has_value());
  EXPECT_FALSE(outline.request.use_angle);
}

TEST(MowingPlanRequest, PassesOnCountsOffsetAndAngleOfTheRequest) {
  MowingPlanner planner = PlannerWithMap();
  PlanQuestion q = planner.Prepare(
      Params(R"({"area_id": "side", "outline_count": 0, "outline_overlap_count": 0, "outline_offset": 0.2, "angle": -1.25})"));
  ASSERT_TRUE(q.ok) << q.message;
  EXPECT_EQ(q.request.perimeter_passes, 0);
  ASSERT_TRUE(q.request.lane_overlap_passes.has_value());
  EXPECT_EQ(*q.request.lane_overlap_passes, 0);
  ASSERT_TRUE(q.request.perimeter_offset.has_value());
  EXPECT_DOUBLE_EQ(*q.request.perimeter_offset, 0.2);
  EXPECT_TRUE(q.request.use_angle);
  EXPECT_DOUBLE_EQ(q.request.angle, -1.25);

  // each one alone
  q = planner.Prepare(Params(R"({"area_id": "lawn", "outline_count": 5})"));
  EXPECT_EQ(q.request.perimeter_passes, 5);
  EXPECT_FALSE(q.request.lane_overlap_passes.has_value());
  EXPECT_FALSE(q.request.perimeter_offset.has_value());
  EXPECT_FALSE(q.request.use_angle);
  q = planner.Prepare(Params(R"({"area_id": "lawn", "outline_overlap_count": 2})"));
  EXPECT_EQ(q.request.perimeter_passes, -1);
  EXPECT_EQ(*q.request.lane_overlap_passes, 2);
}

namespace {

// A route over `n` poses on a line, as the planner would number it.
CoverageAnswer Route(size_t n) {
  CoverageAnswer answer;
  answer.success = true;
  for (size_t i = 0; i < n; ++i) answer.poses.push_back({0.05 * static_cast<double>(i), 0.0});
  return answer;
}

void AddSegment(CoverageAnswer& answer, uint8_t type, uint32_t first, uint32_t last) {
  answer.segment_type.push_back(type);
  answer.segment_start.push_back(first);
  answer.segment_end.push_back(last);
}

}  // namespace

TEST(MowingPlanPieces, SplitLoopsFromLanesAndLetATransitGoWithWhatFollowsIt) {
  CoverageAnswer answer = Route(100);
  answer.section_start = {0};
  AddSegment(answer, kSegmentPerimeter, 0, 20);
  AddSegment(answer, kSegmentPerimeter, 20, 30);
  AddSegment(answer, kSegmentTransit, 30, 40);
  AddSegment(answer, kSegmentLane, 40, 60);
  AddSegment(answer, kSegmentTurn, 60, 65);
  AddSegment(answer, kSegmentLane, 65, 90);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_TRUE(pieces[0].is_outline);
  EXPECT_EQ(pieces[0].first, 0u);
  EXPECT_EQ(pieces[0].last, 30u);
  // the transit leads to the lanes, so it is the start of their path
  EXPECT_FALSE(pieces[1].is_outline);
  EXPECT_EQ(pieces[1].first, 30u);
  EXPECT_EQ(pieces[1].last, 90u);
}

TEST(MowingPlanPieces, ATransitBeforeLoopsBelongsToThem) {
  CoverageAnswer answer = Route(80);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 20);
  AddSegment(answer, kSegmentTransit, 20, 30);
  AddSegment(answer, kSegmentPerimeter, 30, 70);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_FALSE(pieces[0].is_outline);
  EXPECT_EQ(pieces[0].last, 20u);
  EXPECT_TRUE(pieces[1].is_outline);
  EXPECT_EQ(pieces[1].first, 20u);
  EXPECT_EQ(pieces[1].last, 70u);
}

TEST(MowingPlanPieces, EverySectionStartsANewPath) {
  CoverageAnswer answer = Route(100);
  answer.section_start = {0, 50};
  AddSegment(answer, kSegmentLane, 0, 30);
  AddSegment(answer, kSegmentLane, 30, 49);
  AddSegment(answer, kSegmentLane, 50, 80);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_EQ(pieces[0].first, 0u);
  EXPECT_EQ(pieces[0].last, 49u);
  EXPECT_EQ(pieces[1].first, 50u);
  EXPECT_EQ(pieces[1].last, 80u);
}

TEST(MowingPlanPieces, LeaveOutRunsOfFewerThanThreePoses) {
  CoverageAnswer answer = Route(40);
  answer.section_start = {0, 10};
  AddSegment(answer, kSegmentLane, 0, 1);
  AddSegment(answer, kSegmentLane, 10, 30);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 1u);
  EXPECT_EQ(pieces[0].first, 10u);
}

TEST(MowingPlanPieces, CutLongRunsIntoEqualPartsThatShareThePoseWhereOneEndsAndTheNextStarts) {
  CoverageAnswer answer = Route(30);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 21);
  // at most 10 poses a path: 21 steps in parts of at most 9
  const auto pieces = CutIntoPieces(answer, 10);
  ASSERT_EQ(pieces.size(), 3u);
  EXPECT_EQ(pieces[0].first, 0u);
  EXPECT_EQ(pieces[0].last, pieces[1].first);
  EXPECT_EQ(pieces[1].last, pieces[2].first);
  EXPECT_EQ(pieces[2].last, 21u);
  for (const auto& piece : pieces) EXPECT_LE(piece.last - piece.first + 1, 10u);
}

// n poses step m apart along x that turn left by bend degrees at each pose of bends.
CoverageAnswer BentRoute(size_t n, const std::vector<size_t>& bends, double bend, double step = 0.05) {
  CoverageAnswer answer;
  answer.success = true;
  double x = 0;
  double y = 0;
  double heading = 0;
  for (size_t i = 0; i < n; ++i) {
    answer.poses.push_back({x, y});
    if (std::find(bends.begin(), bends.end(), i) != bends.end()) heading += bend * M_PI / 180.0;
    x += step * std::cos(heading);
    y += step * std::sin(heading);
  }
  return answer;
}

// The loops end and the lanes begin on a pose where the route bends by 4 degrees: cut there, the follower would end
// one path and start the next with a turn on the spot. Right after the bend the mower has not turned all of it yet,
// so the cut moves to the pose ahead of it.
TEST(MowingPlanPieces, ACutMovesOffABendOfTheRoute) {
  CoverageAnswer answer = BentRoute(100, {30}, 4.0);
  answer.section_start = {0};
  AddSegment(answer, kSegmentPerimeter, 0, 30);
  AddSegment(answer, kSegmentLane, 30, 90);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_TRUE(pieces[0].is_outline);
  EXPECT_EQ(pieces[0].first, 0u);
  EXPECT_EQ(pieces[0].last, 29u);
  EXPECT_FALSE(pieces[1].is_outline);
  EXPECT_EQ(pieces[1].first, 29u);
  EXPECT_EQ(pieces[1].last, 90u);
}

// Bends on the poses ahead of it: on to the first pose the route has come straight to for 0.2 m.
TEST(MowingPlanPieces, ACutMovesOnToWhereTheRouteHasComeStraight) {
  CoverageAnswer answer = BentRoute(100, {27, 28, 29, 30}, 4.0, 0.06);
  answer.section_start = {0};
  AddSegment(answer, kSegmentPerimeter, 0, 30);
  AddSegment(answer, kSegmentLane, 30, 90);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  // 31 to 33 lie within 0.18 m after the last bend
  EXPECT_EQ(pieces[0].last, 34u);
  EXPECT_EQ(pieces[1].first, 34u);
}

// The route as the planner gave it where the loop round a bed ended (sim garden of test_mowing_obstacle): step in m,
// course of the step and heading of the pose it leads to in degrees. On the pose the loop ends on the route bends by
// half a degree only, but the pose faces 3 degrees off the way it is reached, and the follower turns onto the heading
// of the last pose of a path. The cut moves two poses back onto the straight.
TEST(MowingPlanPieces, ACutMovesOffAPoseThatFacesOffTheWayItIsReached) {
  const std::vector<std::array<double, 3>> steps = {
      {0.099, 90.0, 90.0}, {0.099, 90.0, 90.0}, {0.099, 90.0, 90.0}, {0.099, 90.0, 90.0}, {0.099, 90.0, 90.0},
      {0.099, 90.0, 90.0}, {0.016, 92.0, 95.0}, {0.054, 91.5, 88.0}, {0.054, 84.5, 81.0}, {0.036, 81.0, 81.0},
      {0.005, 85.9, 90.7}, {0.005, 95.6, 100.4}, {0.005, 105.3, 110.1}, {0.005, 115.0, 119.8}, {0.005, 124.6, 129.5},
      {0.005, 134.3, 139.2}, {0.005, 144.0, 148.9}, {0.005, 153.7, 158.6}, {0.005, 163.4, 168.3},
      {0.005, 173.1, 177.9}, {0.095, 177.9, 177.9}, {0.095, 177.9, 177.9}, {0.095, 177.9, 177.9},
      {0.095, 177.9, 177.9}};
  CoverageAnswer answer;
  answer.success = true;
  answer.poses.push_back({3.541, 1.199});
  answer.headings.push_back(M_PI / 2);
  for (const auto& step : steps) {
    const Point2 from = answer.poses.back();
    const double course = step[1] * M_PI / 180.0;
    answer.poses.push_back({from.x + step[0] * std::cos(course), from.y + step[0] * std::sin(course)});
    answer.headings.push_back(step[2] * M_PI / 180.0);
  }
  answer.section_start = {0};
  AddSegment(answer, kSegmentPerimeter, 0, 7);
  AddSegment(answer, kSegmentTransit, 7, 21);
  AddSegment(answer, kSegmentLane, 21, 24);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_TRUE(pieces[0].is_outline);
  EXPECT_EQ(pieces[0].last, 5u);
  EXPECT_EQ(pieces[1].first, 5u);
  // The same route without headings: the last pose of a path then faces the way it is reached, but 1.6 cm after the
  // bend of 2 degrees on pose 6 the mower has not turned it yet.
  answer.headings.clear();
  EXPECT_EQ(CutIntoPieces(answer)[0].last, 5u);
}

// Bends on the poses after it too: back to the nearest straight one ahead of it.
TEST(MowingPlanPieces, ACutMovesBackWhereTheRouteBendsOn) {
  CoverageAnswer answer = BentRoute(100, {30, 31, 32, 33}, 4.0);
  answer.section_start = {0};
  AddSegment(answer, kSegmentPerimeter, 0, 30);
  AddSegment(answer, kSegmentLane, 30, 90);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 2u);
  EXPECT_EQ(pieces[0].last, 29u);
  EXPECT_EQ(pieces[1].first, 29u);
}

// Half a degree is no bend, and a route that bends everywhere within reach keeps its cut.
TEST(MowingPlanPieces, ACutStaysWhereItIsStraightEnoughOrNothingBetterIsNear) {
  CoverageAnswer slight = BentRoute(100, {30}, 0.5);
  slight.section_start = {0};
  AddSegment(slight, kSegmentPerimeter, 0, 30);
  AddSegment(slight, kSegmentLane, 30, 90);
  EXPECT_EQ(CutIntoPieces(slight)[0].last, 30u);
  std::vector<size_t> all;
  for (size_t i = 1; i < 99; ++i) all.push_back(i);
  CoverageAnswer round = BentRoute(100, all, 3.0);
  round.section_start = {0};
  AddSegment(round, kSegmentPerimeter, 0, 30);
  AddSegment(round, kSegmentLane, 30, 90);
  EXPECT_EQ(CutIntoPieces(round)[0].last, 30u);
}

// The cuts of a long run move too, and no path gets longer than allowed or shorter than 3 poses for it.
TEST(MowingPlanPieces, ACutOfALongRunMovesOffABendWithinTheLimits) {
  CoverageAnswer answer = BentRoute(30, {7, 14}, 4.0);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 21);
  const auto pieces = CutIntoPieces(answer, 10);
  ASSERT_EQ(pieces.size(), 3u);
  EXPECT_EQ(pieces[0].last, 6u);
  EXPECT_EQ(pieces[1].first, 6u);
  // 13 leaves the middle path 8 poses; 14 bends and 15 comes right after the bend.
  EXPECT_EQ(pieces[1].last, 13u);
  EXPECT_EQ(pieces[2].first, 13u);
  for (const auto& piece : pieces) {
    EXPECT_LE(piece.last - piece.first + 1, 10u);
    EXPECT_GE(piece.last - piece.first + 1, 3u);
  }
  // A limit that leaves no room: the cut stays.
  CoverageAnswer tight = BentRoute(30, {9}, 4.0);
  tight.section_start = {0};
  AddSegment(tight, kSegmentLane, 0, 18);
  const auto exact = CutIntoPieces(tight, 10);
  ASSERT_EQ(exact.size(), 2u);
  EXPECT_EQ(exact[0].last, 9u);
}

TEST(MowingPlanPieces, AnEmptyRouteHasNoPieces) {
  CoverageAnswer answer;
  EXPECT_TRUE(CutIntoPieces(answer).empty());
}

TEST(MowingPlanSimplify, KeepsTheEndsAndTheCornersOfALine) {
  std::vector<Point2> points;
  for (int i = 0; i <= 10; ++i) points.push_back({0.1 * i, 0.0});
  for (int i = 1; i <= 10; ++i) points.push_back({1.0, 0.1 * i});
  const std::vector<size_t> expected = {0, 10, 20};
  EXPECT_EQ(SimplifiedIndices(points, 0.01), expected);
}

TEST(MowingPlanSimplify, DropsADeviationBelowTheToleranceAndKeepsOneAbove) {
  const std::vector<Point2> small = {{0, 0}, {0.5, 0.005}, {1, 0}};
  EXPECT_EQ(SimplifiedIndices(small, 0.01), (std::vector<size_t>{0, 2}));
  const std::vector<Point2> large = {{0, 0}, {0.5, 0.05}, {1, 0}};
  EXPECT_EQ(SimplifiedIndices(large, 0.01), (std::vector<size_t>{0, 1, 2}));
}

TEST(MowingPlanSimplify, KeepsAllOfAShortList) {
  EXPECT_TRUE(SimplifiedIndices({}, 0.01).empty());
  EXPECT_EQ(SimplifiedIndices({{0, 0}}, 0.01), (std::vector<size_t>{0}));
  EXPECT_EQ(SimplifiedIndices({{0, 0}, {0, 0}}, 0.01), (std::vector<size_t>{0, 1}));
}

TEST(MowingPlanSimplify, ALoopBackToTheStartIsKept) {
  const std::vector<Point2> square = {{0, 0}, {1, 0}, {1, 1}, {0, 1}, {0, 0}};
  EXPECT_EQ(SimplifiedIndices(square, 0.01).size(), 5u);
}

TEST(MowingPlanResult, ListsThePathsLikeOpenMowerDoes) {
  MowingPlanner planner = PlannerWithMap();
  const PlanQuestion q = planner.Prepare(Params(R"({"area_id": "lawn"})"));
  CoverageAnswer answer;
  answer.success = true;
  answer.angle = 0.5;
  answer.fingerprint = "abc";
  answer.section_start = {0};
  // a loop of 4 corners with the poses between them, then 3 lanes
  for (int i = 0; i <= 10; ++i) answer.poses.push_back({0.1 * i, 0.0});
  for (int i = 1; i <= 10; ++i) answer.poses.push_back({1.0, 0.1 * i});
  for (int i = 0; i <= 4; ++i) answer.poses.push_back({1.0 - 0.25 * i, 1.0004});
  AddSegment(answer, kSegmentPerimeter, 0, 20);
  AddSegment(answer, kSegmentLane, 20, 25);

  const json result = planner.Result(q, answer);
  EXPECT_EQ(result["area_id"], "lawn");
  EXPECT_DOUBLE_EQ(result["angle"].get<double>(), 0.5);
  EXPECT_EQ(result["fingerprint"], "abc");
  ASSERT_EQ(result["paths"].size(), 2u);
  const json& loop = result["paths"][0];
  EXPECT_EQ(loop["is_outline"], true);
  EXPECT_EQ(loop["points"], json::parse("[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]"));
  EXPECT_EQ(loop["pose_index"], json::parse("[0, 10, 20]"));
  const json& lane = result["paths"][1];
  EXPECT_EQ(lane["is_outline"], false);
  // rounded to mm: 1.0004 becomes 1.0
  EXPECT_EQ(lane["points"], json::parse("[[1.0, 1.0], [0.0, 1.0]]"));
  EXPECT_EQ(lane["pose_index"], json::parse("[0, 5]"));
}

TEST(MowingPlanResult, AnOutlineGivenInTheRequestHasNoAreaId) {
  MowingPlanner planner;
  const PlanQuestion q = planner.Prepare(Params(R"({"outline": [{"x": 0, "y": 0}, {"x": 2, "y": 0}, {"x": 2, "y": 2}]})"));
  CoverageAnswer answer = Route(5);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 4);
  const json result = planner.Result(q, answer);
  EXPECT_EQ(result["area_id"], "");
  ASSERT_EQ(result["paths"].size(), 1u);
  EXPECT_EQ(result["paths"][0]["points"].size(), 2u);
}

TEST(MowingPlanResult, SegmentsBeyondThePosesAreLeftOut) {
  MowingPlanner planner;
  const PlanQuestion q = planner.Prepare(Params(R"({"outline": [{"x": 0, "y": 0}, {"x": 2, "y": 0}, {"x": 2, "y": 2}]})"));
  CoverageAnswer answer = Route(5);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 9);
  EXPECT_TRUE(planner.Result(q, answer)["paths"].empty());
}

TEST(MowingPlanTransit, DrivesOnTheActiveMowAndNavAreasAroundTheActiveObstacles) {
  MowingPlanner planner = PlannerWithMap();
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  ASSERT_TRUE(planner.TransitAreas(&drivable, &obstacles).empty());
  // lawn, path, back (not mowed, still drivable), side; not the draft
  ASSERT_EQ(drivable.size(), 4u);
  EXPECT_EQ(drivable[1].front().x, 10.0);
  EXPECT_EQ(drivable[2].front().x, 14.0);
  // The tree and the inactive bed; the inactive tree is gone.
  ASSERT_EQ(obstacles.size(), 2u);
  EXPECT_EQ(obstacles[0].front().x, 4.0);
  EXPECT_EQ(obstacles[1].front().x, 30.0);
  // Open rings like everywhere in the logic.
  EXPECT_EQ(drivable[0].size(), 4u);
}

TEST(MowingPlanTransit, OneMowAreaAloneWithTheObstacles) {
  MowingPlanner planner = PlannerWithMap();
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  ASSERT_TRUE(planner.TransitAreas(&drivable, &obstacles, "lawn").empty());
  ASSERT_EQ(drivable.size(), 1u);
  EXPECT_EQ(drivable[0].front().x, 0.0);
  EXPECT_EQ(obstacles.size(), 2u);
  EXPECT_EQ(planner.TransitAreas(&drivable, &obstacles, "no_such_area").code, "NO_MOWING_AREA");
}

namespace {

// A lawn of 9 x 5 m that a strip of 1 m parts, with the properties of the strip.
std::string Parted(const std::string& strip, const std::string& more = "") {
  return R"({"areas": [
    {"id": "lawn", "properties": {"type": "mow"},
     "outline": [{"x": 0, "y": 0}, {"x": 9, "y": 0}, {"x": 9, "y": 5}, {"x": 0, "y": 5}]},
    {"id": "strip", "properties": )" + strip + R"(,
     "outline": [{"x": 4, "y": -1}, {"x": 5, "y": -1}, {"x": 5, "y": 6}, {"x": 4, "y": 6}]})" + more + "]}";
}

std::vector<Ring> KeptOut(const std::string& map, const std::string& only_area, const TransitRules& rules) {
  MowingPlanner planner;
  planner.SetMapStatus(true, Reason());
  planner.SetMap(map);
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  EXPECT_TRUE(planner.TransitAreas(&drivable, &obstacles, only_area, &hard, rules).empty());
  EXPECT_EQ(hard.obstacles.size(), obstacles.size());
  return obstacles;
}

constexpr const char* kUnmowed = R"({"type": "mow", "mowable": false})";
constexpr const char* kAround = R"({"type": "mow", "mowable": false, "mow_around": true})";
constexpr const char* kInactiveMow = R"({"type": "mow", "active": false})";
constexpr const char* kInactiveNav = R"({"type": "nav", "active": false})";

}  // namespace

TEST(MowingPlanTransit, WithTheBladeOnNoWayGoesOverWhatIsNotMowed) {
  TransitRules blade;
  blade.blade = true;
  for (const char* strip : {kUnmowed, kAround, kInactiveMow, kInactiveNav}) {
    const auto kept = KeptOut(Parted(strip), "lawn", blade);
    ASSERT_EQ(kept.size(), 1u) << strip;
    EXPECT_EQ(kept[0].front().x, 4.0) << strip;
  }
  // With the blade off the mower drives over what is only not mowed.
  EXPECT_TRUE(KeptOut(Parted(kUnmowed), "", {}).empty());
  EXPECT_TRUE(KeptOut(Parted(kAround), "", {}).empty());
}

TEST(MowingPlanTransit, NoWayGoesOverAnInactiveArea) {
  for (const char* strip : {kInactiveMow, kInactiveNav}) {
    EXPECT_EQ(KeptOut(Parted(strip), "", {}).size(), 1u) << strip;
    EXPECT_EQ(KeptOut(Parted(strip), "lawn", {}).size(), 1u) << strip;
    TransitRules out;
    out.out_of = Point2{4.5, 2};
    EXPECT_TRUE(KeptOut(Parted(strip), "", out).empty()) << strip;
    out.out_of = Point2{1, 2};
    EXPECT_EQ(KeptOut(Parted(strip), "", out).size(), 1u) << strip;
  }
  EXPECT_TRUE(KeptOut(Parted(R"({"type": "obstacle", "active": false})"), "", {}).empty());
  EXPECT_TRUE(KeptOut(Parted(R"({"type": "draft", "active": false})"), "", {}).empty());
}

TEST(MowingPlanTransit, OutOfAnInactiveAreaTheWayLeadsOverIt) {
  const auto drivable = [](const std::string& strip, const TransitRules& rules) {
    MowingPlanner planner;
    planner.SetMapStatus(true, Reason());
    planner.SetMap(Parted(strip));
    std::vector<Ring> areas, obstacles;
    HardEdges hard;
    EXPECT_TRUE(planner.TransitAreas(&areas, &obstacles, "", &hard, rules).empty());
    EXPECT_EQ(hard.drivable.size(), areas.size());
    return std::pair(areas, hard.drivable);
  };
  TransitRules out;
  out.out_of = Point2{4.5, 5.5};
  for (const char* strip : {R"({"type": "mow", "active": false, "drawn": true})", kInactiveNav}) {
    EXPECT_EQ(drivable(strip, {}).first.size(), 1u) << strip;
    const auto [areas, hard] = drivable(strip, out);
    ASSERT_EQ(areas.size(), 2u) << strip;
    EXPECT_EQ(areas[1].front().x, 4.0) << strip;
    EXPECT_FALSE(hard[1]) << strip;
  }
  EXPECT_TRUE(drivable(R"({"type": "mow", "active": false, "drawn": true, "drawn_edge": "body"})", out).second[1]);
}

TEST(MowingPlan, TheAreasOfTheBladeGoByWhatIsMowed) {
  const auto areas = [](const std::string& map) {
    MowingPlanner planner;
    planner.SetMapStatus(true, Reason());
    planner.SetMap(map);
    return planner.AreasOfBlade();
  };
  const auto count = [&](const std::string& map) {
    const BladeAreas of = areas(map);
    return std::array{of.mow.size(), of.nav.size(), of.unmowed.size()};
  };
  EXPECT_EQ(count(Parted(R"({"type": "mow"})")), (std::array<size_t, 3>{2, 0, 0}));
  EXPECT_EQ(count(Parted(R"({"type": "nav"})")), (std::array<size_t, 3>{1, 1, 0}));
  EXPECT_EQ(count(Parted(kUnmowed)), (std::array<size_t, 3>{1, 0, 1}));
  EXPECT_EQ(count(Parted(kInactiveMow)), (std::array<size_t, 3>{1, 0, 0}));
  EXPECT_EQ(count(Parted(kInactiveNav)), (std::array<size_t, 3>{1, 0, 0}));
  EXPECT_EQ(count(Parted(R"({"type": "obstacle"})")), (std::array<size_t, 3>{1, 0, 0}));
  // On the lawn a navigation area is mowed, one not to mow is not.
  EXPECT_EQ(areas(Parted(R"({"type": "nav"})")).DepthOff(4.5, 2), 0);
  EXPECT_NEAR(areas(Parted(R"({"type": "nav"})")).DepthOff(4.5, 5.2), 0.2, 1e-9);
  EXPECT_NEAR(areas(Parted(kUnmowed)).DepthOff(4.7, 2), 0.3, 1e-9);
  EXPECT_EQ(areas(Parted(kUnmowed)).DepthOff(3.9, 2), 0);
  EXPECT_EQ(areas(Parted(kUnmowed)).DepthOff(2, 5.5), 0);
}

// As in the planner: an older drawing of the same lawn, set to inactive or not to be mowed, closes nothing.
TEST(MowingPlanTransit, AnAreaThatCoversTheWholeLawnDoesNotCount) {
  const std::string outline =
      R"("outline": [{"x": -1, "y": -1}, {"x": 9, "y": -1}, {"x": 9, "y": 5}, {"x": -1, "y": 5}]})";
  TransitRules blade;
  blade.blade = true;
  for (const char* old : {kUnmowed, kAround, kInactiveMow}) {
    const std::string more = std::string(R"(, {"id": "old", "properties": )") + old + ", " + outline;
    EXPECT_EQ(KeptOut(Parted(kUnmowed, more), "lawn", blade).size(), 1u) << old;
  }
}

TEST(MowingPlanTransit, TheShapeOfAnAreaFollowsTheKindOfTheOthers) {
  const auto shape = [](const std::string& map) {
    MowingPlanner planner;
    planner.SetMapStatus(true, Reason());
    planner.SetMap(map);
    return planner.MowAreas().front().shape;
  };
  const std::vector<std::string> kinds = {
      R"({"type": "mow"})", kUnmowed, kAround, kInactiveMow, R"({"type": "nav"})", R"({"type": "obstacle"})",
      R"({"type": "draft"})"};
  for (size_t i = 0; i < kinds.size(); ++i) {
    for (size_t k = 0; k < i; ++k) EXPECT_NE(shape(Parted(kinds[i])), shape(Parted(kinds[k]))) << kinds[i] << kinds[k];
  }
  // What no plan is made of: the name, an inactive obstacle.
  EXPECT_EQ(shape(Parted(R"({"type": "mow", "name": "x"})")), shape(Parted(kinds[0])));
  EXPECT_EQ(shape(Parted(R"({"type": "obstacle", "active": false})")), shape(Parted(kinds.back())));
}

// As the planner's mapfile.drawn with drawn_edge_default centre: hard only drawn by hand and not on the centre line.
TEST(MowingPlanTransit, HardEdgesOnlyWhereDrawnAndNotTheCentre) {
  const auto hard = [](const char* text) { return HardEdge(json::parse(text)); };
  EXPECT_FALSE(hard(R"({"type": "obstacle", "drawn_edge": "hard"})"));
  EXPECT_FALSE(hard(R"({"type": "obstacle", "drawn": "true", "drawn_edge": "hard"})"));
  EXPECT_TRUE(hard(R"({"type": "obstacle", "drawn": true, "drawn_edge": "hard"})"));
  EXPECT_TRUE(hard(R"({"type": "obstacle", "drawn": true, "drawn_edge": 1})"));
  EXPECT_FALSE(hard(R"({"type": "obstacle", "drawn": true, "drawn_edge": "centre"})"));
  EXPECT_FALSE(hard(R"({"type": "obstacle", "drawn": true})"));
  EXPECT_FALSE(hard(R"({"type": "obstacle", "drawn": true, "drawn_edge": null})"));
  EXPECT_TRUE(hard(R"({"type": "mow", "drawn": true, "drawn_edge": "hard"})"));
  EXPECT_FALSE(hard(R"({"type": "nav", "drawn": true, "drawn_edge": "centre", "active": false})"));
  EXPECT_FALSE(hard(R"({"type": "mow", "drawn": true})"));
  EXPECT_FALSE(hard(R"({"type": "mow", "drawn": true, "mowable": false})"));
  EXPECT_TRUE(hard(R"({"type": "nav", "drawn": true, "active": false})"));
  EXPECT_TRUE(hard(R"({"type": "mow", "drawn": true, "mowable": false, "mow_around": true})"));
  EXPECT_FALSE(hard(R"({"type": "mow", "mowable": false, "mow_around": true})"));
}

TEST(MowingPlanTransit, EachAreaWithItsEdge) {
  MowingPlanner planner;
  planner.SetMapStatus(true, Reason());
  planner.SetMap(R"({"areas": [
    {"id": "lawn", "properties": {"type": "mow", "drawn": true, "drawn_edge": "hard"},
     "outline": [{"x": 0, "y": 0}, {"x": 10, "y": 0}, {"x": 10, "y": 6}, {"x": 0, "y": 6}]},
    {"id": "path", "properties": {"type": "nav"},
     "outline": [{"x": 10, "y": 0}, {"x": 12, "y": 0}, {"x": 12, "y": 2}]},
    {"id": "bed", "properties": {"type": "obstacle", "drawn": true, "drawn_edge": "hard"},
     "outline": [{"x": 4, "y": 2}, {"x": 5, "y": 2}, {"x": 5, "y": 3}]},
    {"id": "tree", "properties": {"type": "obstacle", "drawn": true},
     "outline": [{"x": 7, "y": 2}, {"x": 8, "y": 2}, {"x": 8, "y": 3}]}]})");
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  HardEdges hard;
  ASSERT_TRUE(planner.TransitAreas(&drivable, &obstacles, "", &hard).empty());
  EXPECT_EQ(hard.drivable, (std::vector<bool>{true, false}));
  EXPECT_EQ(hard.obstacles, (std::vector<bool>{true, false}));
  ASSERT_TRUE(planner.TransitAreas(&drivable, &obstacles, "lawn", &hard).empty());
  EXPECT_EQ(hard.drivable, (std::vector<bool>{true}));
  EXPECT_EQ(planner.TransitAreas(&drivable, &obstacles, "path", &hard).code, "NO_MOWING_AREA");
  EXPECT_TRUE(hard.drivable.empty());
  EXPECT_TRUE(hard.obstacles.empty());
}

TEST(MowingPlanTransit, NeedsAMapThatFitsAndAnArea) {
  MowingPlanner planner;
  std::vector<Ring> drivable;
  std::vector<Ring> obstacles;
  Reason why = planner.TransitAreas(&drivable, &obstacles);
  EXPECT_EQ(why.code, "MAP_UNKNOWN");
  EXPECT_EQ(why.message, "Cannot drive on the map: The map status is not known yet");
  planner.SetMapStatus(true, Reason());
  EXPECT_EQ(planner.TransitAreas(&drivable, &obstacles).code, "MAP_UNREADABLE");
  planner.SetMap(R"({"areas": [{"id": "t", "properties": {"type": "obstacle"},
                    "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]}]})");
  EXPECT_EQ(planner.TransitAreas(&drivable, &obstacles).code, "NO_MOWING_AREA");
  planner.SetMap(kMap);
  planner.SetMapStatus(false, MapReason(MapDatum::kMismatch, "The map was recorded for another datum"));
  why = planner.TransitAreas(&drivable, &obstacles);
  EXPECT_EQ(why.code, "MAP_MISMATCH");
  EXPECT_EQ(why.message, "Cannot drive on the map: The map was recorded for another datum");
  EXPECT_TRUE(drivable.empty());
}

TEST(MowingPlanDock, TheFirstActiveStationOfTheMap) {
  MowingPlanner planner;
  EXPECT_FALSE(planner.Dock());
  planner.SetMap(kMap);
  EXPECT_FALSE(planner.Dock());
  planner.SetMap(R"({"areas": [], "docking_stations": [
    {"id": "old", "properties": {"active": false}, "position": {"x": 9, "y": 9}, "heading": 0.0},
    {"id": "dock", "properties": {"name": "Docking Station"}, "position": {"x": -1.5, "y": 3.0}, "heading": 3.14},
    {"id": "other", "position": {"x": 5, "y": 5}, "heading": 1.0}]})");
  const auto dock = planner.Dock();
  ASSERT_TRUE(dock);
  EXPECT_DOUBLE_EQ(dock->x, -1.5);
  EXPECT_DOUBLE_EQ(dock->y, 3.0);
  EXPECT_DOUBLE_EQ(dock->heading, 3.14);
  // A station without a usable heading makes the map unreadable, like a broken outline.
  planner.SetMap(R"({"areas": [], "docking_stations": [{"id": "dock", "position": {"x": 1, "y": 2}, "heading": "n"}]})");
  EXPECT_FALSE(planner.Dock());
  planner.SetMapStatus(true, Reason());
  EXPECT_EQ(planner.MapProblem().code, "MAP_UNREADABLE");
}

// An inactive station counts: it may be switched on again.
TEST(MowingPlanDock, WithoutStationOnlyWhereTheMapIsKnownToHaveNone) {
  MowingPlanner planner;
  EXPECT_FALSE(planner.WithoutStation());
  planner.SetMap(R"({"areas": []})");
  EXPECT_TRUE(planner.WithoutStation());
  planner.SetMap(R"({"areas": [], "docking_stations": []})");
  EXPECT_TRUE(planner.WithoutStation());
  planner.SetMap(R"({"areas": [], "docking_stations": [
    {"id": "old", "properties": {"active": false}, "position": {"x": 9, "y": 9}, "heading": 0.0}]})");
  EXPECT_FALSE(planner.Dock());
  EXPECT_FALSE(planner.WithoutStation());
  planner.SetMap(R"({"areas": []})");
  EXPECT_TRUE(planner.WithoutStation());
  planner.SetMap("nothing to read");
  EXPECT_FALSE(planner.WithoutStation());
}

TEST(MowingPlanPieces, AStretchBackwardsIsAPathOfItsOwnAndItsCutsStay) {
  // A lane in, the same lane backwards out as a transit, a transit and the next lane.
  CoverageAnswer answer = Route(100);
  answer.section_start = {0};
  AddSegment(answer, kSegmentLane, 0, 30);
  AddSegment(answer, kSegmentTransit, 30, 60);
  AddSegment(answer, kSegmentTransit, 60, 70);
  AddSegment(answer, kSegmentLane, 70, 99);
  answer.segment_reverse = {false, true, false, false};
  // The mower stands where it changes its way: neither pose fits a cut within a drive.
  for (size_t i = 30; i <= 60; ++i) answer.poses[i] = {0.05 * static_cast<double>(60 - i), 0.0};
  answer.headings.assign(answer.poses.size(), 0.0);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(pieces.size(), 3u);
  EXPECT_FALSE(pieces[0].reverse);
  EXPECT_EQ(pieces[0].first, 0u);
  EXPECT_EQ(pieces[0].last, 30u);
  EXPECT_TRUE(pieces[1].reverse);
  EXPECT_EQ(pieces[1].first, 30u);
  EXPECT_EQ(pieces[1].last, 60u);
  EXPECT_FALSE(pieces[2].reverse);
  EXPECT_EQ(pieces[2].first, 60u);
  EXPECT_EQ(pieces[2].last, 99u);
  // mowing.plan names the path backwards, and only that one.
  MowingPlanner planner;
  PlanQuestion question;
  const json result = planner.Result(question, answer);
  ASSERT_EQ(result.at("paths").size(), 3u);
  EXPECT_FALSE(result["paths"][0].contains("reverse"));
  EXPECT_EQ(result["paths"][1].value("reverse", false), true);
  EXPECT_FALSE(result["paths"][2].contains("reverse"));
  // Without the flags nothing changes.
  answer.segment_reverse.clear();
  for (const auto& piece : CutIntoPieces(answer)) EXPECT_FALSE(piece.reverse);
}

TEST(MowingPlanMap, TheOutlineOfAStrip) {
  MowingPlanner planner;
  planner.SetMapStatus(true, Reason());
  std::string map = kMap;
  const std::string from = R"("outline_count": 2})";
  ASSERT_NE(map.find(from), std::string::npos);
  planner.SetMap(map);
  EXPECT_EQ(planner.StripOutline("lawn"), std::nullopt);
  map.replace(map.find(from), from.size(), R"("outline_count": 2, "planner": {"drive": "strip"}})");
  planner.SetMap(map);
  ASSERT_TRUE(planner.StripOutline("lawn").has_value());
  EXPECT_GE(planner.StripOutline("lawn")->size(), 3u);
  EXPECT_EQ(planner.StripOutline("side"), std::nullopt);
  EXPECT_EQ(planner.StripOutline("nowhere"), std::nullopt);
  // Any other drive is none.
  std::string other = kMap;
  other.replace(other.find(from), from.size(), R"("outline_count": 2, "planner": {"drive": "reverse"}})");
  planner.SetMap(other);
  EXPECT_EQ(planner.StripOutline("lawn"), std::nullopt);
}
