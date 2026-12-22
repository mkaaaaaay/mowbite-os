#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "mowbite_logic/mowing_job.h"

using namespace mowbite_logic;

namespace {

constexpr double kPi = 3.14159265358979323846;

// Poses along the x axis, 0.1 m apart, in one section.
CoverageAnswer Line(size_t n) {
  CoverageAnswer answer;
  for (size_t i = 0; i < n; ++i) answer.poses.push_back({0.1 * static_cast<double>(i), 0});
  answer.section_start = {0};
  return answer;
}

void Segment(CoverageAnswer& answer, uint8_t type, uint32_t first, uint32_t last) {
  answer.segment_start.push_back(first);
  answer.segment_end.push_back(last);
  answer.segment_type.push_back(type);
}

std::vector<JobArea> Garden() {
  return {{"front", "Front", true}, {"bed", "Bed", false}, {"back", "Back", true}};
}

// Two paths of 5 poses each.
std::vector<JobPath> TwoPaths() {
  std::vector<JobPath> paths(2);
  for (auto& path : paths) path.poses.resize(5);
  return paths;
}

}  // namespace

TEST(MowingJobPaths, CutLikeMowingPlanWithTheKindOfTheStretchAfterEachPose) {
  CoverageAnswer answer = Line(20);
  Segment(answer, kSegmentPerimeter, 0, 6);
  Segment(answer, kSegmentTransit, 6, 9);
  Segment(answer, kSegmentLane, 9, 15);
  Segment(answer, kSegmentTurn, 15, 17);
  Segment(answer, kSegmentLane, 17, 19);
  const auto paths = JobPaths(answer);
  const auto pieces = CutIntoPieces(answer);
  ASSERT_EQ(paths.size(), pieces.size());
  ASSERT_EQ(paths.size(), 2u);
  EXPECT_TRUE(paths[0].is_outline);
  EXPECT_FALSE(paths[1].is_outline);
  // The outline: 0..6; the rest starts with the transit that leads to the lanes.
  ASSERT_EQ(paths[0].poses.size(), 7u);
  ASSERT_EQ(paths[1].poses.size(), 14u);
  EXPECT_EQ(paths[0].poses[0].kind, kSegmentPerimeter);
  EXPECT_EQ(paths[0].poses[6].kind, kSegmentPerimeter);
  EXPECT_EQ(paths[1].poses[0].kind, kSegmentTransit);
  EXPECT_EQ(paths[1].poses[2].kind, kSegmentTransit);
  EXPECT_EQ(paths[1].poses[3].kind, kSegmentLane);
  EXPECT_EQ(paths[1].poses[9].kind, kSegmentTurn);
  EXPECT_EQ(paths[1].poses[11].kind, kSegmentLane);
  EXPECT_EQ(paths[1].poses[13].kind, kSegmentLane);
  EXPECT_DOUBLE_EQ(paths[1].poses[13].x, 1.9);
}

TEST(MowingJobPaths, HeadingsFromTheAnswerOrFacingTheNextPose) {
  CoverageAnswer answer;
  answer.poses = {{0, 0}, {0, 1}, {0, 2}, {1, 2}};
  answer.section_start = {0};
  Segment(answer, kSegmentLane, 0, 3);
  auto paths = JobPaths(answer);
  ASSERT_EQ(paths.size(), 1u);
  EXPECT_NEAR(paths[0].poses[0].heading, kPi / 2, 1e-9);
  EXPECT_NEAR(paths[0].poses[2].heading, 0, 1e-9);
  EXPECT_NEAR(paths[0].poses[3].heading, 0, 1e-9);
  answer.headings = {0.1, 0.2, 0.3, 0.4};
  paths = JobPaths(answer);
  EXPECT_DOUBLE_EQ(paths[0].poses[3].heading, 0.4);
}

TEST(MowingJobPaths, OnlyPerimeterLanesAndTurnsAreMowed) {
  EXPECT_TRUE(IsMowKind(kSegmentPerimeter));
  EXPECT_TRUE(IsMowKind(kSegmentLane));
  EXPECT_TRUE(IsMowKind(kSegmentTurn));
  EXPECT_FALSE(IsMowKind(kSegmentTransit));
  EXPECT_FALSE(IsMowKind(7));
}

TEST(MowingJobCheckpoint, RoundTrip) {
  JobProgress p;
  p.job_id = "abc";
  p.area = 2;
  p.area_id = "back";
  p.path = 3;
  p.index = 41;
  p.fingerprint = "f00";
  const auto back = ParseCheckpoint(CheckpointText(p));
  ASSERT_TRUE(back);
  EXPECT_EQ(back->job_id, "abc");
  EXPECT_EQ(back->area, 2);
  EXPECT_EQ(back->area_id, "back");
  EXPECT_EQ(back->path, 3);
  EXPECT_EQ(back->index, 41);
  EXPECT_EQ(back->fingerprint, "f00");
}

TEST(MowingJobCheckpoint, AnOldOneWithAnAngleIncrementIsReadAndTheFieldDropped) {
  const auto back = ParseCheckpoint(
      R"({"version":1,"job_id":"abc","area":1,"area_id":"back","path":2,"index":5,"fingerprint":"f00","angle_increment_sum":30})");
  ASSERT_TRUE(back);
  EXPECT_EQ(back->job_id, "abc");
  EXPECT_EQ(back->index, 5);
  EXPECT_EQ(CheckpointText(*back).find("angle_increment_sum"), std::string::npos);
}

TEST(MowingJobCheckpoint, RefusesWhatIsNotOne) {
  for (const char* text : {"", "{", "[]", "{\"version\": 2}", R"({"version": 1, "area": 0})",
                           R"({"version":1,"job_id":"","area":-1,"area_id":"","path":0,"index":0,"fingerprint":""})",
                           R"({"version":1,"job_id":"","area":0,"area_id":"","path":-1,"index":0,"fingerprint":""})",
                           R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":-1,"fingerprint":""})",
                           R"({"version":1,"job_id":3,"area":0,"area_id":"","path":0,"index":0,"fingerprint":""})",
                           // A version that is no number, or none, is not one either.
                           R"({"version":"1","job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":""})",
                           R"({"version":null,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":""})",
                           R"({"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":""})"}) {
    EXPECT_FALSE(ParseCheckpoint(text)) << text;
  }
}

TEST(MowingJob, PassesOverAreasThatAreNotMowedAndEndsAfterTheLast) {
  MowingJob job;
  job.SetAreas(Garden());
  EXPECT_TRUE(job.HasMowableArea());
  EXPECT_FALSE(job.Unfinished());
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.CurrentArea()->id, "front");
  job.SkipArea();
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.progress().area, 2);
  EXPECT_EQ(job.progress().area_id, "back");
  EXPECT_TRUE(job.Unfinished());
  job.SkipArea();
  EXPECT_FALSE(job.SeekArea(nullptr));
  job.SetAreas({{"bed", "", false}});
  EXPECT_FALSE(job.HasMowableArea());
}

TEST(MowingJob, WalksThroughThePathsOfAPlan) {
  MowingJob job;
  job.SetAreas(Garden());
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_FALSE(job.CurrentPath());
  job.SetPlan(TwoPaths(), "fp");
  ASSERT_TRUE(job.CurrentPath());
  job.OnIndex(3);
  EXPECT_EQ(job.progress().index, 3);
  // Never past the last pose.
  job.OnIndex(99);
  EXPECT_EQ(job.progress().index, 4);
  job.PathDone();
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 0);
  job.PathDone();
  // The area is done: on to the next mowable one.
  EXPECT_FALSE(job.HasPlan());
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.CurrentArea()->id, "back");
}

TEST(MowingJob, AnEmptyPlanFinishesTheArea) {
  MowingJob job;
  job.SetAreas(Garden());
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan({}, "fp");
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.CurrentArea()->id, "back");
}

TEST(MowingJob, GoesOnFromTheCheckpointOnlyWithTheSamePlan) {
  JobProgress saved;
  saved.job_id = "j";
  saved.area = 2;
  saved.area_id = "back";
  saved.path = 1;
  saved.index = 3;
  saved.fingerprint = "fp";
  MowingJob job;
  job.SetAreas(Garden());
  job.Restore(saved);
  EXPECT_TRUE(job.Unfinished());
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 3);
  // Another plan: the area starts over.
  job.Restore(saved);
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "other");
  EXPECT_EQ(job.progress().path, 0);
  EXPECT_EQ(job.progress().index, 0);
  EXPECT_EQ(job.progress().fingerprint, "other");
  // A path the plan does not have.
  saved.path = 5;
  job.Restore(saved);
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  EXPECT_EQ(job.progress().path, 0);
}

TEST(MowingJob, StartsOverWhenTheAreaOfTheCheckpointMoved) {
  JobProgress saved;
  saved.area = 1;
  saved.area_id = "front";
  saved.path = 1;
  MowingJob job;
  job.SetAreas(Garden());
  job.Restore(saved);
  std::string notice;
  ASSERT_TRUE(job.SeekArea(&notice));
  EXPECT_EQ(job.CurrentArea()->id, "front");
  EXPECT_EQ(job.progress().path, 0);
  EXPECT_NE(notice.find("starting over"), std::string::npos);
}

TEST(MowingJob, APathOfThePlanByItsNumber) {
  MowingJob job;
  job.SetAreas(Garden());
  EXPECT_EQ(job.Path(0), nullptr);
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  job.SkipPath();
  EXPECT_EQ(job.Path(1), job.CurrentPath());
  ASSERT_NE(job.Path(0), nullptr);
  EXPECT_NE(job.Path(0), job.CurrentPath());
  EXPECT_EQ(job.Path(-1), nullptr);
  EXPECT_EQ(job.Path(2), nullptr);
}

TEST(MowingJob, SkipPathAndCompleteAndReset) {
  MowingJob job;
  job.SetAreas(Garden());
  job.SetJobId("j");
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  job.OnIndex(2);
  job.SkipPath();
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 0);
  job.Complete();
  EXPECT_EQ(job.progress().job_id, "");
  EXPECT_FALSE(job.Unfinished());
  job.SetJobId("k");
  ASSERT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  job.Reset();
  EXPECT_FALSE(job.Unfinished());
  EXPECT_EQ(job.progress().job_id, "");
}

TEST(MowingJob, MowAreasOfTheMapInMapOrder) {
  MowingPlanner planner;
  EXPECT_TRUE(planner.MowAreas().empty());
  planner.SetMap(R"({"areas": [
    {"id": "a", "properties": {"type": "mow", "name": "A"}, "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]},
    {"id": "n", "properties": {"type": "nav"}, "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]},
    {"id": "b", "properties": {"type": "mow", "active": false}, "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]},
    {"id": "c", "properties": {"type": "mow", "mowable": false}, "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]},
    {"id": "d", "properties": {"type": "mow"}, "outline": [{"x": 0, "y": 0}, {"x": 1, "y": 0}, {"x": 1, "y": 1}]}
  ]})");
  const auto areas = planner.MowAreas();
  ASSERT_EQ(areas.size(), 4u);
  EXPECT_EQ(areas[0].id, "a");
  EXPECT_EQ(areas[0].name, "A");
  EXPECT_TRUE(areas[0].mowable);
  EXPECT_FALSE(areas[1].mowable);
  EXPECT_FALSE(areas[2].mowable);
  EXPECT_EQ(areas[3].id, "d");
  EXPECT_TRUE(areas[3].mowable);
  EXPECT_FALSE(planner.MapProblem().empty());
  planner.SetMapStatus(true, Reason());
  EXPECT_TRUE(planner.MapProblem().empty());
}

TEST(MowingJobCheckpoint, AJobOverAllAreasKeepsTheTextOfBefore) {
  JobProgress p;
  p.job_id = "abc";
  p.area = 2;
  p.area_id = "back";
  p.path = 3;
  p.index = 41;
  p.fingerprint = "f00";
  EXPECT_EQ(CheckpointText(p),
            R"({"version":1,"job_id":"abc","area":2,"area_id":"back","path":3,"index":41,"fingerprint":"f00"})");
  EXPECT_TRUE(ParseCheckpoint(CheckpointText(p))->tasks.empty());
}

TEST(MowingJobCheckpoint, CarriesTheAngleOfTheJob) {
  JobProgress p;
  p.job_id = "abc";
  EXPECT_FALSE(ParseCheckpoint(CheckpointText(p))->angle_offset_deg);
  p.angle_offset_deg = -12.5;
  EXPECT_DOUBLE_EQ(*ParseCheckpoint(CheckpointText(p))->angle_offset_deg, -12.5);
  EXPECT_FALSE(ParseCheckpoint(
      R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","angle_offset_deg":"x"})"));
}

TEST(MowingJobCheckpoint, CarriesTheTasksAndThePlaceInThem) {
  JobProgress p;
  p.job_id = "abc";
  p.tasks = {"back", "front"};
  p.task = 1;
  const auto back = ParseCheckpoint(CheckpointText(p));
  ASSERT_TRUE(back);
  EXPECT_EQ(back->tasks, (std::vector<std::string>{"back", "front"}));
  EXPECT_EQ(back->task, 1);
  // The place may stand after the last task, never before the first or farther.
  for (const char* text :
       {R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":["a"],"task":-1})",
        R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":["a"],"task":2})",
        R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":["a"]})",
        R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":[1],"task":0})",
        R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":[],"task":0})"}) {
    EXPECT_FALSE(ParseCheckpoint(text)) << text;
  }
  EXPECT_TRUE(ParseCheckpoint(
      R"({"version":1,"job_id":"","area":0,"area_id":"","path":0,"index":0,"fingerprint":"","tasks":["a"],"task":1})"));
}

TEST(MowingJob, MowsTheTasksInTheirOrderAndPassesOverTheRest) {
  MowingJob job;
  job.SetAreas({{"front", "Front", true}, {"bed", "Bed", false}, {"back", "Back", true}, {"side", "Side", true}});
  job.SetTasks({"back", "gone", "bed", "front"});
  EXPECT_FALSE(job.Unfinished());
  EXPECT_EQ(job.TaskCount(), 4);
  std::string notice;
  ASSERT_TRUE(job.SeekArea(&notice));
  EXPECT_EQ(notice, "");
  EXPECT_EQ(job.CurrentArea()->id, "back");
  // The index in the map, the place in the list.
  EXPECT_EQ(job.progress().area, 2);
  EXPECT_EQ(job.TaskIndex(), 0);
  job.SetPlan(TwoPaths(), "fp");
  job.PathDone();
  job.PathDone();
  EXPECT_TRUE(job.Unfinished());
  // An area no longer on the map and an inactive one are passed over and told.
  ASSERT_TRUE(job.SeekArea(&notice));
  EXPECT_EQ(notice, "The area gone of the job is no longer on the map, passed over; "
                    "The area bed of the job is not active, passed over");
  EXPECT_EQ(job.CurrentArea()->id, "front");
  EXPECT_EQ(job.progress().area, 0);
  EXPECT_EQ(job.TaskIndex(), 3);
  job.SkipArea();
  EXPECT_EQ(job.TaskIndex(), -1);
  // side is not in the list.
  EXPECT_FALSE(job.SeekArea(&notice));
}

TEST(MowingJob, TheAreasOfAJobWithAndWithoutTasks) {
  MowingJob job;
  job.SetAreas({{"front", "Front", true}, {"bed", "Bed", false}, {"back", "Back", true}});
  EXPECT_EQ(job.TaskIds({}), (std::vector<std::string>{"front", "back"}));
  EXPECT_EQ(job.TaskIds({"back"}), (std::vector<std::string>{"back"}));
  EXPECT_TRUE(job.HasMowableArea({"bed", "back"}));
  EXPECT_FALSE(job.HasMowableArea({"bed"}));
  EXPECT_FALSE(job.HasMowableArea({"gone"}));
  EXPECT_TRUE(job.HasArea("bed"));
  EXPECT_FALSE(job.HasArea("gone"));
  // Without tasks the place among the active areas.
  EXPECT_EQ(job.TaskCount(), 2);
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.TaskIndex(), 0);
  job.SkipArea();
  ASSERT_TRUE(job.SeekArea(nullptr));
  EXPECT_EQ(job.progress().area, 2);
  EXPECT_EQ(job.TaskIndex(), 1);
}

TEST(MowingJob, AJobWithTasksFindsItsAreaByIdWhenTheMapChanged) {
  MowingJob job;
  job.SetAreas({{"front", "Front", true}, {"back", "Back", true}});
  JobProgress saved;
  saved.job_id = "J";
  saved.area = 1;
  saved.area_id = "back";
  saved.path = 1;
  saved.index = 3;
  saved.fingerprint = "fp";
  saved.tasks = {"back"};
  job.Restore(saved);
  job.SetAreas({{"new", "New", true}, {"front", "Front", true}, {"back", "Back", true}});
  std::string notice;
  ASSERT_TRUE(job.SeekArea(&notice));
  EXPECT_EQ(notice, "");
  EXPECT_EQ(job.progress().area, 2);
  // The same plan keeps the place.
  job.SetPlan(TwoPaths(), "fp");
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 3);
  job.Complete();
  EXPECT_TRUE(job.progress().tasks.empty());
}

namespace {

LeftOutPiece LeftAt(int path, int first, int last) {
  LeftOutPiece piece;
  piece.path = path;
  piece.first = first;
  piece.last = last;
  piece.m = 0.1 * (last - first);
  return piece;
}

MowingJob Planned() {
  MowingJob job;
  job.SetAreas(Garden());
  EXPECT_TRUE(job.SeekArea(nullptr));
  job.SetPlan(TwoPaths(), "fp");
  return job;
}

}  // namespace

TEST(MowingJob, APieceLeftOutMovesTheJobToItsEndAndNeverBack) {
  MowingJob job = Planned();
  job.OnIndex(1);
  job.LeaveOut(LeftAt(0, 1, 3));
  EXPECT_EQ(job.progress().index, 3);
  job.OnIndex(2);
  EXPECT_EQ(job.progress().index, 3);
  // Up to the end of the path: the next path.
  job.LeaveOut(LeftAt(0, 3, 4));
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 0);
  EXPECT_EQ(job.OpenPieces(), 2);
  EXPECT_FALSE(job.Retry());
}

TEST(MowingJob, ThePiecesAreMowedAgainOnceThePlanIsDoneWithThePlanStayingAtItsEnd) {
  MowingJob job = Planned();
  job.OnIndex(1);
  job.LeaveOut(LeftAt(0, 1, 3));
  job.PathDone();
  job.OnIndex(2);
  job.LeaveOut(LeftAt(1, 2, 4));
  ASSERT_TRUE(job.HasPlan());
  // NOLINTNEXTLINE(bugprone-unchecked-optional-access)
  ASSERT_TRUE(job.Retry());
  EXPECT_EQ(job.Retry()->path, 0);
  EXPECT_EQ(job.progress().path, 1);
  EXPECT_EQ(job.progress().index, 4);
  EXPECT_EQ(job.progress().retry_index, 1);
  job.OnRetryIndex(2);
  job.OnRetryIndex(1);
  job.OnRetryIndex(9);
  EXPECT_EQ(job.progress().retry_index, 3);
  // The plan does not move while the pieces are mowed.
  job.OnIndex(0);
  job.PathDone();
  EXPECT_EQ(job.progress().path, 1);
  job.Retried(true);
  ASSERT_TRUE(job.Retry());
  EXPECT_EQ(job.Retry()->path, 1);
  EXPECT_EQ(job.progress().retry_index, 2);
  EXPECT_EQ(job.UnmowedPieces(), 1);
  job.Retried(false);
  // Both done: the next area, without the pieces; the one unmowed stays with the job.
  EXPECT_FALSE(job.HasPlan());
  EXPECT_TRUE(job.progress().left_out.empty());
  EXPECT_EQ(job.progress().left_out_pieces, 1);
  EXPECT_NEAR(job.progress().left_out_m, 0.2, 1e-9);
  EXPECT_EQ(job.UnmowedPieces(), 1);
}

TEST(MowingJob, AnotherPlanMowsTheAreaFromItsStartWithoutThePieces) {
  MowingJob job = Planned();
  job.OnIndex(1);
  job.LeaveOut(LeftAt(0, 1, 3));
  job.SetPlan(TwoPaths(), "fp");
  EXPECT_EQ(job.OpenPieces(), 1);
  job.SetPlan(TwoPaths(), "other");
  EXPECT_EQ(job.OpenPieces(), 0);
  EXPECT_EQ(job.progress().index, 0);
  EXPECT_EQ(job.UnmowedPieces(), 0);
}

TEST(MowingJob, TheCheckpointKeepsThePiecesAndTheOneMowedAgain) {
  MowingJob job = Planned();
  job.OnIndex(1);
  LeftOutPiece piece = LeftAt(0, 1, 3);
  piece.x = 1.5;
  piece.y = -2.25;
  job.LeaveOut(piece);
  job.PathDone();
  job.PathDone();
  job.OnRetryIndex(2);
  JobProgress unmowed = job.progress();
  unmowed.left_out_pieces = 2;
  unmowed.left_out_m = 1.5;
  const auto read = ParseCheckpoint(CheckpointText(unmowed));
  ASSERT_TRUE(read);
  ASSERT_EQ(read->left_out.size(), 1u);
  EXPECT_EQ(read->left_out[0].first, 1);
  EXPECT_EQ(read->left_out[0].last, 3);
  EXPECT_TRUE(read->left_out[0].retry);
  EXPECT_DOUBLE_EQ(read->left_out[0].x, 1.5);
  EXPECT_DOUBLE_EQ(read->left_out[0].y, -2.25);
  EXPECT_EQ(read->retry_index, 2);
  EXPECT_EQ(read->left_out_pieces, 2);
  EXPECT_DOUBLE_EQ(read->left_out_m, 1.5);
  // After a restart with the same plan the piece is mowed on from where it was.
  MowingJob again;
  again.SetAreas(Garden());
  again.Restore(*read);
  ASSERT_TRUE(again.SeekArea(nullptr));
  again.SetPlan(TwoPaths(), "fp");
  ASSERT_TRUE(again.Retry());
  EXPECT_EQ(again.progress().retry_index, 2);
  // A checkpoint of before the pieces reads without them; a broken piece is no checkpoint.
  EXPECT_FALSE(CheckpointText(Planned().progress()).find("left_out") != std::string::npos);
  std::string broken = CheckpointText(unmowed);
  broken.replace(broken.find("\"last\":3"), 8, "\"last\":0");
  EXPECT_FALSE(ParseCheckpoint(broken));
}

TEST(MowingJobPaths, APathBackwardsKeepsItsFlag) {
  CoverageAnswer answer = Line(30);
  Segment(answer, kSegmentLane, 0, 10);
  Segment(answer, kSegmentTransit, 10, 20);
  Segment(answer, kSegmentLane, 20, 29);
  answer.segment_reverse = {false, true, false};
  const auto paths = JobPaths(answer);
  ASSERT_EQ(paths.size(), 3u);
  EXPECT_FALSE(paths[0].reverse);
  EXPECT_TRUE(paths[1].reverse);
  EXPECT_FALSE(paths[2].reverse);
  EXPECT_EQ(paths[1].poses.size(), 11u);
}

TEST(MowingJobPaths, BackwardsOnlyOnAStripAndWithinIt) {
  const Ring strip = {{0, -0.3}, {5, -0.3}, {5, 0.3}, {0, 0.3}};
  std::vector<JobPath> paths(2);
  for (double x : {1.0, 2.0, 3.0}) paths[0].poses.push_back({x, 0, 0, kSegmentLane});
  for (double x : {3.0, 2.0, 1.0}) paths[1].poses.push_back({x, 0, 0, kSegmentTransit});
  // Forwards only: any area.
  EXPECT_TRUE(BackwardsProblem(paths, std::nullopt).empty());
  paths[1].reverse = true;
  const Reason no_strip = BackwardsProblem(paths, std::nullopt);
  EXPECT_EQ(no_strip.code, "BACKWARDS_REFUSED");
  EXPECT_EQ(no_strip.fields.at("path"), 1);
  EXPECT_TRUE(BackwardsProblem(paths, strip).empty());
  // On the line of the area and kStripEdge beside it, not farther out.
  paths[1].poses[1].y = 0.3;
  EXPECT_TRUE(BackwardsProblem(paths, strip).empty());
  paths[1].poses[1].y = 0.3 + kStripEdge - 0.001;
  EXPECT_TRUE(BackwardsProblem(paths, strip).empty());
  paths[1].poses[1].y = 0.3 + kStripEdge + 0.01;
  EXPECT_EQ(BackwardsProblem(paths, strip).code, "BACKWARDS_REFUSED");
  paths[1].poses[1].y = 0;
  paths[1].poses[2].x = -0.2;
  EXPECT_EQ(BackwardsProblem(paths, strip).code, "BACKWARDS_REFUSED");
}

TEST(MowingJobPaths, ThePathsOfAnAnswerOrWhyNot) {
  CoverageAnswer answer = Line(30);
  Segment(answer, kSegmentLane, 0, 10);
  Segment(answer, kSegmentTransit, 10, 20);
  Segment(answer, kSegmentLane, 20, 29);
  answer.success = true;
  std::vector<JobPath> paths(1);
  EXPECT_TRUE(PlanPaths(answer, std::nullopt, &paths).empty());
  EXPECT_EQ(paths.size(), 1u);
  // A path backwards on an area that is no strip: nothing to drive.
  answer.segment_reverse = {false, true, false};
  EXPECT_EQ(PlanPaths(answer, std::nullopt, &paths).code, "BACKWARDS_REFUSED");
  EXPECT_TRUE(paths.empty());
  // A failed answer: its code where the job skips the area, else PLANNING_FAILED.
  answer.success = false;
  answer.code = "NO_PLAN";
  answer.message = "too narrow";
  const Reason skipped = PlanPaths(answer, std::nullopt, &paths);
  EXPECT_EQ(skipped.code, "NO_PLAN");
  EXPECT_EQ(skipped.message, "too narrow");
  answer.code = "INTERNAL";
  EXPECT_EQ(PlanPaths(answer, std::nullopt, &paths).code, "PLANNING_FAILED");
  answer.code = "";
  EXPECT_EQ(PlanPaths(answer, std::nullopt, &paths).code, "PLANNING_FAILED");
}

namespace {

// A path along x from 0, a pose every 0.25 m.
JobPath Straight(int n, bool outline) {
  JobPath path;
  path.is_outline = outline;
  for (int i = 0; i < n; ++i) path.poses.push_back({0.25 * i, 0, 0, kSegmentPerimeter});
  return path;
}

}  // namespace

TEST(MowingJob, OtherPlacesOfThePathAreTriedBeforeThePoseThenAfterIt) {
  EXPECT_EQ(WaysOn(Straight(201, true), 60, 0, 200), (std::vector<int>{52, 40, 20, 0, 68, 80, 100, 140}));
  EXPECT_EQ(WaysOn(Straight(201, false), 60, 0, 200), (std::vector<int>{52, 40, 20, 68, 80, 100, 140}));
  EXPECT_EQ(WaysOn(Straight(201, true), 60, 0, 60), (std::vector<int>{52, 40, 20, 0}));
  // Not from before from, and then not from the start either.
  EXPECT_EQ(WaysOn(Straight(201, true), 60, 45, 60), (std::vector<int>{52}));
  EXPECT_TRUE(WaysOn(Straight(201, true), 60, 60, 60).empty());
  // 3 poses are left to drive after the last one, the start is none twice.
  EXPECT_EQ(WaysOn(Straight(201, true), 60, 60, 82), (std::vector<int>{68, 80}));
  EXPECT_EQ(WaysOn(Straight(201, true), 60, 60, 81), (std::vector<int>{68}));
  EXPECT_EQ(WaysOn(Straight(71, true), 60, 60, 200), (std::vector<int>{68}));
  EXPECT_TRUE(WaysOn(Straight(70, true), 60, 60, 200).empty());
  EXPECT_EQ(WaysOn(Straight(70, true), 8, 0, 8), (std::vector<int>{0}));
  EXPECT_TRUE(WaysOn(Straight(70, true), 0, 0, 0).empty());
  EXPECT_TRUE(WaysOn(Straight(70, true), 70, 0, 200).empty());
}

TEST(MowingJob, StandingOnThePathIsNearItAlongItsCourse) {
  const JobPath path = Straight(81, true);
  EXPECT_EQ(StandsOn(path, 20, {5.1, 0.1, 0.1}), 20);
  EXPECT_EQ(StandsOn(path, 20, {5.7, -0.19, 0}), 22);
  EXPECT_EQ(StandsOn(path, 20, {4.4, 0, 0}), 17);
  EXPECT_FALSE(StandsOn(path, 20, {5.1, 0.21, 0}));
  EXPECT_FALSE(StandsOn(path, 20, {5.1, 0, 0.6}));
  EXPECT_FALSE(StandsOn(path, 20, {5.1, 0, M_PI}));
  // More than 3 m along the path away.
  EXPECT_FALSE(StandsOn(path, 20, {8.6, 0, 0}));
  EXPECT_FALSE(StandsOn(path, 20, {1.4, 0, 0}));
  // The next loop, 0.19 m beside, is nearer.
  JobPath loops = Straight(9, true);
  for (int i = 8; i >= 0; --i) loops.poses.push_back({0.25 * i, 0.19, M_PI, kSegmentPerimeter});
  EXPECT_EQ(StandsOn(loops, 4, {1.1, 0.02, 0}), 4);
  EXPECT_FALSE(StandsOn(path, 81, {0, 0, 0}));
  EXPECT_FALSE(StandsOn(path, 20, {std::nan(""), 0, 0}));
}
