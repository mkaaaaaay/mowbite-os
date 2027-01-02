#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

#include "mowbite_logic/area_recorder.h"
#include "mowbite_logic/logic_core.h"
#include "logic_test_core.h"

using namespace mowbite_logic;

namespace {

// hw/wheel_odom of the Tron comes every 10 ms.
constexpr double kTick = 0.01;

AreaRecorder Writable(const RecorderConfig& config = RecorderConfig{}) {
  AreaRecorder recorder(config);
  recorder.SetMapWritable(true, Reason());
  recorder.TakeActionsChanged();
  return recorder;
}

bool On(const AreaRecorder& recorder, const std::string& name) {
  const auto& actions = AreaRecorder::Actions();
  for (size_t i = 0; i < actions.size(); i++) {
    if (actions[i].name == name) return recorder.Enabled()[i];
  }
  ADD_FAILURE() << "missing action " << name;
  return false;
}

// Drives the mower forward along the corners in steps of 0.05 m with a pose at every step, turning on the spot at
// each corner.
void Drive(AreaRecorder& recorder, const Ring& corners, float accuracy = 0.02f) {
  double heading = 0;
  for (size_t i = 0; i + 1 < corners.size(); i++) {
    const Point2& a = corners[i];
    const Point2& b = corners[i + 1];
    heading = std::atan2(b.y - a.y, b.x - a.x);
    const int steps = static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.05));
    for (int s = 0; s <= steps; s++) {
      const double t = static_cast<double>(s) / steps;
      recorder.OnPose(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, heading, accuracy, true);
    }
  }
}

// Around a rectangle of w by h metres from (x0, y0); at the end across the first side at 18 degrees, 0.45 m from the
// start, and on to 0.6 m past it.
Ring Lap(double w, double h, double x0 = 0, double y0 = 0) {
  return {{x0, y0}, {x0 + w, y0}, {x0 + w, y0 + h}, {x0, y0 + h}, {x0, y0 + 0.15}, {x0 + 0.6, y0 - 0.05}};
}

Ring Square(double side, double x0 = 0, double y0 = 0) {
  return Lap(side, side, x0, y0);
}

// Closes the open ring as the outline and saves it: why it was not driven, empty if it was.
std::string DrivenReason(AreaRecorder& recorder) {
  if (recorder.OnAction("recording.save:mow") != AreaRecorder::Result::kDone) return "not saved";
  return recorder.TakeMapEdit()->outline_driven_reason;
}

}  // namespace

TEST(Ring, ThreePointsMakeARing) {
  EXPECT_TRUE(RingProblem({{0, 0}, {1, 0}, {0, 1}}, 0.05).empty());
  EXPECT_DOUBLE_EQ(RingArea({{0, 0}, {1, 0}, {0, 1}}), 0.5);
}

TEST(Ring, TooFewPoints) {
  const Reason problem = RingProblem({{0, 0}, {1, 0}}, 0.05);
  EXPECT_EQ(problem.code, "RING_FEW_POINTS");
  EXPECT_EQ(problem.fields["points"], 2);
  EXPECT_EQ(problem.fields["limit"], 3);
}

TEST(Ring, PointsOnALineEncloseNothing) {
  const Reason problem = RingProblem({{0, 0}, {1, 0}, {2, 0}, {3, 0.01}}, 0.05);
  EXPECT_EQ(problem.code, "RING_TOO_SMALL");
  EXPECT_LT(problem.fields["area"].get<double>(), 0.05);
  EXPECT_DOUBLE_EQ(problem.fields["limit"].get<double>(), 0.05);
  EXPECT_NE(problem.message.find("encloses only"), std::string::npos) << problem.message;
}

TEST(Ring, AFigureEightCrossesItself) {
  EXPECT_TRUE(SelfIntersects({{0, 0}, {2, 2}, {2, 0}, {0, 2}}));
  EXPECT_EQ(RingProblem({{0, 0}, {2, 2}, {2, 0}, {0, 2}}, 0.05).code, "RING_CROSSES_ITSELF");
}

TEST(Ring, TheClosingSegmentCountsToo) {
  // A spiral that is fine as a line, but closing it runs through the segment from (0,1) to (2,1).
  const Ring spiral = {{0, 0}, {3, 0}, {3, 3}, {0, 3}, {0, 1}, {2, 1}, {2, 2}, {1, 2}};
  EXPECT_TRUE(SelfIntersects(spiral));
}

TEST(Ring, TouchingAnEarlierSegmentCounts) {
  EXPECT_TRUE(SelfIntersects({{0, 0}, {4, 0}, {4, 4}, {2, 0}, {0, 4}}));
}

TEST(Ring, AnEndBesideAnEdgeByRoundingStillMeetsIt) {
  // The fourth point lies 5.5e-17 m beside the first side, as rounding a zero leaves it; the edge after it crosses.
  EXPECT_TRUE(SelfIntersects({{0, 0}, {1, 0}, {1, 1}, {0.5, 5.5e-17}, {0.5, -0.5}}));
}

TEST(Ring, AConcaveRingIsFine) {
  EXPECT_FALSE(SelfIntersects({{0, 0}, {4, 0}, {4, 4}, {2, 1}, {0, 4}}));
}

TEST(Ring, CutOverhangKeepsTheLoopFromTheCrossing) {
  // The last segment runs through the first at (0.444, 0), past the start.
  const Ring ring = {{0, 0}, {4, 0}, {4, 4}, {0, 4}, {0.5, -0.5}};
  const auto cut = CutOverhang(ring, 2.0);
  ASSERT_TRUE(cut);
  ASSERT_EQ(cut->ring.size(), 4u);
  EXPECT_NEAR(cut->ring[0].x, 4.0 / 9, 1e-9);
  EXPECT_NEAR(cut->ring[0].y, 0, 1e-9);
  EXPECT_DOUBLE_EQ(cut->ring[3].x, 0);
  EXPECT_DOUBLE_EQ(cut->ring[3].y, 4);
  EXPECT_EQ(cut->dropped, 2u);
  EXPECT_TRUE(RingProblem(cut->ring, 0.05).empty());
  // Before the crossing 0.44 m, after it 0.5 m.
  EXPECT_FALSE(CutOverhang(ring, 0.9));
}

TEST(Ring, CutOverhangAtACornerKeepsTheCorner) {
  // The last segment runs through the point (1, 0).
  const auto cut = CutOverhang({{0, 0}, {1, 0}, {2, 0}, {2, 2}, {1, 2}, {1, -1}}, 2.0);
  ASSERT_TRUE(cut);
  ASSERT_EQ(cut->ring.size(), 4u);
  EXPECT_DOUBLE_EQ(cut->ring[0].x, 1);
  EXPECT_DOUBLE_EQ(cut->ring[0].y, 0);
  EXPECT_EQ(cut->dropped, 2u);
  EXPECT_TRUE(RingProblem(cut->ring, 0.05).empty());
}

TEST(Ring, CutOverhangNeedsACrossingNearTheEnds) {
  EXPECT_FALSE(CutOverhang({{0, 0}, {4, 0}, {4, 4}, {0, 4}}, 2.0));
  // A figure eight: half of it lies before and after the crossing.
  EXPECT_FALSE(CutOverhang({{0, 0}, {2, 2}, {2, 0}, {0, 2}}, 2.0));
}

TEST(Recorder, EveryActionHasAFlag) {
  EXPECT_EQ(Writable().Enabled().size(), AreaRecorder::Actions().size());
}

TEST(Recorder, StartsWithStartRecordingOnly) {
  AreaRecorder recorder = Writable();
  EXPECT_TRUE(On(recorder, "start_recording"));
  EXPECT_TRUE(On(recorder, "exit_recording_mode"));
  EXPECT_FALSE(On(recorder, "stop_recording"));
  EXPECT_FALSE(On(recorder, "finish_mowing_area"));
  EXPECT_FALSE(On(recorder, "start_manual_mowing"));
  EXPECT_FALSE(On(recorder, "stop_manual_mowing"));
  EXPECT_EQ(recorder.SubState(), "");
}

TEST(Recorder, PointsComeEveryTenthOfAMetre) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, true);
  EXPECT_TRUE(recorder.current().empty()) << "no points before start_recording";
  ASSERT_EQ(recorder.OnAction("recording.ring_start"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.SubState(), "RECORD_OUTLINE");
  // Every 0.05 m: the first point at once, then whenever more than 0.1 m from the last.
  Drive(recorder, {{0, 0}, {1, 0}});
  ASSERT_GE(recorder.current().size(), 7u);
  ASSERT_LE(recorder.current().size(), 10u);
  for (size_t i = 1; i < recorder.current().size(); i++) {
    const double d = std::hypot(recorder.current()[i].x - recorder.current()[i - 1].x,
                                recorder.current()[i].y - recorder.current()[i - 1].y);
    EXPECT_GT(d, 0.1);
  }
}

TEST(Recorder, NoPointsFromAnInaccuratePositionAndOneEventForIt) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnPose(0, 0, 0, 0.02f, true);
  Drive(recorder, {{0, 0}, {1, 0}}, 0.3f);
  EXPECT_EQ(recorder.current().size(), 1u);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "RECORDING_REFUSED");
  EXPECT_EQ(events[0].details["action"], "point");
  EXPECT_EQ(events[0].details["reason"], "POSITION_ACCURACY");
  EXPECT_FLOAT_EQ(events[0].details["accuracy"].get<float>(), 0.3f);
  EXPECT_DOUBLE_EQ(events[0].details["limit"].get<double>(), 0.1);
  EXPECT_NE(events[0].details["message"].get<std::string>().find("0.30 m"), std::string::npos);
  EXPECT_EQ(events[0].details["resume"], "auto");
  // Accurate again: points come and a log line says so.
  recorder.TakeNotices();
  Drive(recorder, {{1, 0}, {2, 0}});
  EXPECT_GT(recorder.current().size(), 5u);
  EXPECT_EQ(recorder.TakeNotices(), std::vector<std::string>{"Position accurate again, points are recorded"});
  EXPECT_TRUE(recorder.TakeEvents().empty());
}

TEST(Recorder, NanAccuracyCountsAsInaccurate) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnPose(0, 0, 0, std::nanf(""), true);
  EXPECT_TRUE(recorder.current().empty());
}

TEST(Recorder, ManualPointsOnlyOnRequestAndFarEnough) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  ASSERT_EQ(recorder.OnAction("recording.auto_points:off"), AreaRecorder::Result::kDone);
  EXPECT_TRUE(On(recorder, "collect_point"));
  EXPECT_TRUE(On(recorder, "auto_point_collecting_enable"));
  EXPECT_FALSE(On(recorder, "auto_point_collecting_disable"));
  // Without a position there is nothing to collect.
  EXPECT_EQ(recorder.OnAction("recording.point"), AreaRecorder::Result::kRefused);
  recorder.TakeEvents();
  Drive(recorder, {{0, 0}, {1, 0}});
  EXPECT_TRUE(recorder.current().empty());
  ASSERT_EQ(recorder.OnAction("recording.point"), AreaRecorder::Result::kDone);
  recorder.OnPose(1, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.current().size(), 1u);
  // A second one at the same spot is refused with the distance.
  recorder.OnAction("recording.point");
  recorder.OnPose(1.05, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), 1u);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["action"], "collect_point");
  EXPECT_EQ(events[0].details["reason"], "POINT_TOO_CLOSE");
  EXPECT_NEAR(events[0].details["distance"].get<double>(), 0.05, 1e-9);
  EXPECT_DOUBLE_EQ(events[0].details["limit"].get<double>(), 0.1);
  recorder.OnAction("recording.point");
  recorder.OnPose(1.5, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), 2u);
}

TEST(Recorder, ManualPointWithBadAccuracyOrLostPoseIsRefused) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnAction("recording.auto_points:off");
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.OnAction("recording.point");
  recorder.OnPose(0, 0, 0, 0.5f, true);
  recorder.OnAction("recording.point");
  recorder.OnPoseLost();
  EXPECT_TRUE(recorder.current().empty());
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].details["reason"], "POSITION_ACCURACY");
  EXPECT_EQ(events[0].details["resume"], "user");
  EXPECT_EQ(events[1].details["reason"], "NO_POSITION");
}

TEST(Recorder, OutlineThenObstacleThenSave) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(5));
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  ASSERT_TRUE(recorder.outline());
  EXPECT_FALSE(recorder.recording());
  EXPECT_TRUE(On(recorder, "start_recording"));
  EXPECT_TRUE(On(recorder, "finish_mowing_area"));
  EXPECT_TRUE(On(recorder, "finish_navigation_area"));
  EXPECT_TRUE(On(recorder, "finish_discard"));
  EXPECT_FALSE(On(recorder, "stop_recording"));

  recorder.OnAction("recording.ring_start");
  EXPECT_EQ(recorder.SubState(), "RECORD_OBSTACLE");
  Drive(recorder, Square(1, 2, 2));
  // Saving while recording closes the obstacle first.
  ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
  EXPECT_TRUE(recorder.EditPending());
  // Only exit while it is saved.
  for (const auto& action : AreaRecorder::Actions()) {
    EXPECT_EQ(On(recorder, action.name), action.name == "exit_recording_mode");
  }

  auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_FALSE(recorder.TakeMapEdit());
  EXPECT_EQ(edit->type, "mow");
  EXPECT_GT(edit->outline.size(), 100u);
  ASSERT_EQ(edit->obstacles.size(), 1u);
  EXPECT_GT(edit->obstacles[0].size(), 20u);

  recorder.TakeEvents();
  recorder.OnMapEditResult(true, "lawn1", "", "");
  EXPECT_FALSE(recorder.EditPending());
  EXPECT_FALSE(recorder.outline());
  EXPECT_TRUE(recorder.obstacles().empty());
  EXPECT_TRUE(On(recorder, "start_recording"));
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "AREA_RECORDED");
  EXPECT_EQ(events[0].details["area_id"], "lawn1");
  EXPECT_EQ(events[0].details["area_type"], "mow");
  EXPECT_EQ(events[0].details["obstacles"], 1);
  EXPECT_NEAR(events[0].details["area_m2"].get<double>(), 25.0, 0.5);
}

TEST(Recorder, NavigationAreaGoesAsNav) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(2));
  ASSERT_EQ(recorder.OnAction("recording.save:nav"), AreaRecorder::Result::kDone);
  auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_EQ(edit->type, "nav");
  EXPECT_TRUE(edit->obstacles.empty());
}

TEST(Recorder, ABadRingStaysOpen) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {0.15, 0}});
  EXPECT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kRefused);
  EXPECT_TRUE(recorder.recording());
  EXPECT_FALSE(recorder.outline());
  // Saving does not get around it either.
  EXPECT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kRefused);
  EXPECT_FALSE(recorder.TakeMapEdit());
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].details["action"], "stop_recording");
  EXPECT_EQ(events[0].details["reason"], "RING_FEW_POINTS");
  // Driving on makes it a ring.
  Drive(recorder, {{0.15, 0}, {2, 0}, {2, 2}, {0, 0.1}});
  EXPECT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
}

TEST(Recorder, AFigureEightIsRefused) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 2}, {2, 0}, {0, 2}});
  EXPECT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kRefused);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "RING_CROSSES_ITSELF");
  EXPECT_EQ(events[0].details["message"], "Cannot close the ring: the line crosses itself");
}

TEST(Recorder, ClosingCutsTheEndPastTheStart) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {4, 0}, {4, 4}, {0.37, 4}, {0.37, -0.6}});
  const size_t points = recorder.current().size();
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  ASSERT_TRUE(recorder.outline());
  const size_t trimmed = recorder.trimmed_points();
  EXPECT_GE(trimmed, 4u);
  // The crossing comes in as a point of its own.
  EXPECT_EQ(recorder.outline()->size(), points - trimmed + 1);
  for (const auto& p : *recorder.outline()) {
    EXPECT_GE(p.y, -1e-9);
    EXPECT_GE(p.x, 0.37 - 1e-9);
  }
  EXPECT_TRUE(recorder.TakeEvents().empty());
  EXPECT_NEAR(RingArea(*recorder.outline()), 3.63 * 4, 0.3);
}

TEST(Recorder, AFarOverhangNeedsUndo) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {4, 0}, {4, 4}, {0.37, 4}, {0.37, -3}});
  EXPECT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kRefused);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "RING_CROSSES_ITSELF");
  ASSERT_EQ(recorder.OnAction("recording.undo", nullptr, 3.2), AreaRecorder::Result::kDone);
  EXPECT_GT(recorder.current().back().y, 0);
  EXPECT_LT(recorder.current().back().y, 0.5);
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.trimmed_points(), 0u);
}

// Without the heading a point may be off by the antenna offset, which the accuracy does not hold.
TEST(Recorder, NoPointWithoutAHeading) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnPose(0, 0, 0, 0.5f, false);
  for (int s = 0; s <= 10; s++) recorder.OnPose(0.05 * s, 0, 0, 0.02f, false);
  EXPECT_TRUE(recorder.current().empty());
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 2u) << "once for each reason";
  EXPECT_EQ(events[0].details["reason"], "POSITION_ACCURACY");
  EXPECT_EQ(events[1].details["reason"], "NO_HEADING");
  EXPECT_EQ(events[1].details["action"], "point");
  EXPECT_EQ(events[1].details["resume"], "auto");
  recorder.OnPose(0.55, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), 1u);
  // A point by hand as well.
  recorder.OnAction("recording.auto_points:off");
  recorder.OnPose(1, 0, 0, 0.02f, false);
  ASSERT_EQ(recorder.OnAction("recording.point"), AreaRecorder::Result::kDone);
  recorder.OnPose(1, 0, 0, 0.02f, false);
  EXPECT_EQ(recorder.current().size(), 1u);
  events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["action"], "collect_point");
  EXPECT_EQ(events[0].details["reason"], "NO_HEADING");
  EXPECT_EQ(events[0].details["resume"], "user");
}

// Points taken back on the outline, then an obstacle: it is recorded, and never saved over without points.
TEST(Recorder, AnObstacleAfterUndoIsRecorded) {
  for (const bool by_hand : {false, true}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    Drive(recorder, Square(8));
    recorder.OnAction("recording.undo");
    if (by_hand) {
      recorder.OnAction("recording.auto_points:on");
      recorder.OnAction("recording.auto_points:off");
    }
    ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
    ASSERT_EQ(recorder.OnAction("recording.ring_start"), AreaRecorder::Result::kDone);
    recorder.TakeEvents();
    Drive(recorder, Square(2, 3, 3));
    if (!by_hand) {
      ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
      EXPECT_EQ(recorder.TakeMapEdit()->obstacles.size(), 1u);
      continue;
    }
    // Switched off by the user they stay off; the save then has an obstacle without points and says so.
    EXPECT_TRUE(recorder.current().empty());
    Reason why;
    EXPECT_EQ(recorder.OnAction("recording.save:mow", &why), AreaRecorder::Result::kRefused);
    EXPECT_EQ(why.code, "RING_FEW_POINTS");
    EXPECT_FALSE(recorder.TakeMapEdit());
    // Ended on purpose the area goes without it.
    ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
    ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
    EXPECT_TRUE(recorder.TakeMapEdit()->obstacles.empty());
  }
}

TEST(Recorder, UndoTakesBackThePathAndStopsAutoPoints) {
  AreaRecorder recorder = Writable();
  EXPECT_FALSE(On(recorder, "undo_points"));
  EXPECT_EQ(recorder.OnAction("recording.undo"), AreaRecorder::Result::kRefused);
  recorder.OnAction("recording.ring_start");
  EXPECT_FALSE(On(recorder, "undo_points")) << "no point yet";
  recorder.TakeActionsChanged();
  Drive(recorder, {{0, 0}, {3, 0}});
  EXPECT_TRUE(recorder.TakeActionsChanged()) << "undo_points comes with the first point";
  EXPECT_TRUE(On(recorder, "undo_points"));
  recorder.TakeOverlayChanged();
  const size_t before = recorder.current().size();
  ASSERT_EQ(recorder.OnAction("recording.undo"), AreaRecorder::Result::kDone);
  // 1 m by default: the end is at most 2 m from the start now, and not much less.
  EXPECT_LE(recorder.current().back().x, 2.0 + 1e-9);
  EXPECT_GT(recorder.current().back().x, 1.7);
  EXPECT_GE(before - recorder.current().size(), 7u);
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  EXPECT_TRUE(recorder.TakeActionsChanged());
  EXPECT_TRUE(On(recorder, "auto_point_collecting_enable"));
  EXPECT_FALSE(On(recorder, "auto_point_collecting_disable"));
  // Without automatic points the mower may drive back to the new end.
  const size_t left = recorder.current().size();
  Drive(recorder, {{3, 0}, {2, 0}});
  EXPECT_EQ(recorder.current().size(), left);
  EXPECT_TRUE(recorder.TakeEvents().empty());

  ASSERT_EQ(recorder.OnAction("recording.undo", nullptr, 50), AreaRecorder::Result::kDone);
  EXPECT_TRUE(recorder.current().empty());
  EXPECT_FALSE(On(recorder, "undo_points"));
  EXPECT_TRUE(recorder.recording());
}

TEST(Recorder, ARingWithoutPointsJustEnds) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.trimmed_points(), 0u);
  EXPECT_FALSE(recorder.recording());
  EXPECT_FALSE(recorder.outline());
  EXPECT_TRUE(On(recorder, "start_recording"));
  EXPECT_TRUE(recorder.TakeEvents().empty());

  // An obstacle ended without a point does not stop the save.
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(3));
  recorder.OnAction("recording.ring_stop");
  recorder.OnAction("recording.ring_start");
  EXPECT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kRefused);
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
  const auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_TRUE(edit->obstacles.empty());
}

TEST(Recorder, NoSavingWhileTheMapIsNotWritable) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(2));
  recorder.OnAction("recording.ring_stop");
  recorder.SetMapWritable(false, MapReason(MapDatum::kMismatch, "The map was recorded for another datum"));
  EXPECT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kRefused);
  EXPECT_FALSE(recorder.TakeMapEdit());
  EXPECT_TRUE(recorder.outline());
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "MAP_MISMATCH");
  EXPECT_EQ(events[0].details["message"], "The map was recorded for another datum");
  recorder.SetMapWritable(true, Reason());
  EXPECT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
}

TEST(Recorder, ARefusedSaveKeepsTheArea) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(2));
  recorder.OnAction("recording.save:mow");
  ASSERT_TRUE(recorder.TakeMapEdit());
  recorder.OnMapEditResult(false, "", "STORAGE", "Cannot store the map: disk full");
  EXPECT_TRUE(recorder.outline());
  EXPECT_TRUE(On(recorder, "finish_mowing_area"));
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "RECORDING_REFUSED");
  EXPECT_EQ(events[0].details["action"], "finish_mowing_area");
  EXPECT_EQ(events[0].details["reason"], "SAVE_FAILED");
  EXPECT_EQ(events[0].details["code"], "STORAGE");
  EXPECT_EQ(events[0].details["message"], "Cannot store the map: disk full");
  EXPECT_EQ(events[0].details["severity"], "error");
  // A late second answer changes nothing.
  recorder.OnMapEditResult(true, "x", "", "");
  EXPECT_TRUE(recorder.outline());
  EXPECT_TRUE(recorder.TakeEvents().empty());
}

TEST(Recorder, DiscardDropsEverything) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(2));
  recorder.OnAction("recording.ring_stop");
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0.5, 0.5}, {1, 0.5}});
  ASSERT_EQ(recorder.OnAction("recording.discard"), AreaRecorder::Result::kDone);
  EXPECT_FALSE(recorder.outline());
  EXPECT_FALSE(recorder.recording());
  EXPECT_TRUE(recorder.current().empty());
  EXPECT_TRUE(On(recorder, "start_recording"));
  EXPECT_FALSE(On(recorder, "finish_discard"));
}

TEST(Recorder, DisabledActionsAreRefused) {
  AreaRecorder recorder = Writable();
  EXPECT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kRefused);
  EXPECT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kRefused);
  // Manual mowing and the ids of OpenMower are none of the recorder.
  EXPECT_EQ(recorder.OnAction("start_manual_mowing"), AreaRecorder::Result::kUnknown);
  EXPECT_EQ(recorder.OnAction("finish_mowing_area"), AreaRecorder::Result::kUnknown);
  EXPECT_EQ(recorder.OnAction("record_nothing"), AreaRecorder::Result::kUnknown);
}

TEST(Recorder, StopsCollectingAtTheLimit) {
  RecorderConfig config;
  config.max_points = 5;
  AreaRecorder recorder = Writable(config);
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {3, 0}});
  EXPECT_EQ(recorder.current().size(), 5u);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "TOO_MANY_POINTS");
  EXPECT_EQ(events[0].details["limit"], 5);
}

TEST(Recorder, EveryRingAtTheLimitReportsIt) {
  RecorderConfig config;
  // Reached on the second or third side of the square, so the ring encloses an area.
  config.max_points = 20;
  AreaRecorder recorder = Writable(config);
  const auto full = [&recorder]() {
    const auto events = recorder.TakeEvents();
    return events.size() == 1 && events[0].details["reason"] == "TOO_MANY_POINTS";
  };
  // The second area of a session meets the limit like the first.
  for (const char* id : {"a", "b"}) {
    recorder.OnAction("recording.ring_start");
    Drive(recorder, Square(1));
    EXPECT_TRUE(full()) << id;
    ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone) << id;
    ASSERT_TRUE(recorder.TakeMapEdit()) << id;
    recorder.OnMapEditResult(true, id, "", "");
    recorder.TakeEvents();
  }
  // An obstacle begun at the limit takes no point and says why.
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(1));
  EXPECT_TRUE(full());
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(0.5, 0.2, 0.2));
  EXPECT_TRUE(recorder.current().empty());
  EXPECT_TRUE(full());
}

namespace {

HardwareSnapshot Healthy() {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  return hw;
}

PoseSnapshot At(double x, double y, float accuracy = 0.02f) {
  PoseSnapshot pose;
  pose.x = x;
  pose.y = y;
  pose.position_accuracy = accuracy;
  pose.orientation_accuracy = 0.05f;
  pose.orientation_valid = true;
  return pose;
}

bool Enabled(const TestCore& core, const std::string& id) {
  for (const auto& action : core.Actions()) {
    if (action.id == id) return action.enabled;
  }
  ADD_FAILURE() << "missing action " << id;
  return false;
}

void DriveCore(TestCore& core, const Ring& corners) {
  for (size_t i = 0; i + 1 < corners.size(); i++) {
    const Point2& a = corners[i];
    const Point2& b = corners[i + 1];
    const int steps = static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.05));
    for (int s = 0; s <= steps; s++) {
      const double t = static_cast<double>(s) / steps;
      PoseSnapshot pose = At(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
      pose.heading = std::atan2(b.y - a.y, b.x - a.x);
      core.OnPose(pose);
    }
  }
}

}  // namespace

TEST(LogicRecording, NeedsAMapThatFitsTheDatum) {
  TestCore core{LogicConfig{}};
  core.OnHardwareStatus(Healthy());
  // No map/status yet.
  EXPECT_FALSE(Enabled(core, "recording.start"));
  EXPECT_EQ(core.OnAction("recording.start"), ActionResult::kRejected);
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "RECORDING_REFUSED");
  EXPECT_EQ(events[0].details["reason"], "MAP_UNKNOWN");
  EXPECT_EQ(events[0].details["message"], "The map status is not known yet");

  core.OnMapStatus(MapDatum::kMismatch, "The map was recorded for the datum 52, 9");
  EXPECT_FALSE(Enabled(core, "recording.start"));
  core.OnAction("recording.start");
  const auto refused = core.TakeEvents();
  EXPECT_EQ(refused[0].details["reason"], "MAP_MISMATCH");
  EXPECT_EQ(refused[0].details["message"], "The map was recorded for the datum 52, 9");
  core.OnMapStatus(MapDatum::kUnbound, "");
  EXPECT_FALSE(Enabled(core, "recording.start"));
  core.OnMapStatus(MapDatum::kUnknown, "");
  EXPECT_FALSE(Enabled(core, "recording.start"));

  // An empty map takes the datum in use with its first area.
  core.TakeActionsChanged();
  core.OnMapStatus(MapDatum::kEmpty, "The map is empty");
  EXPECT_TRUE(core.TakeActionsChanged());
  EXPECT_TRUE(Enabled(core, "recording.start"));
  core.OnMapStatus(MapDatum::kMatch, "");
  EXPECT_EQ(core.OnAction("recording.start"), ActionResult::kDone);
}

TEST(LogicRecording, RecordsAndSavesThroughTheCore) {
  TestCore core{LogicConfig{}};
  core.OnHardwareStatus(Healthy());
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnAction("recording.start");
  // Outside of AREA_RECORDING all of them are off, now the recorder decides.
  EXPECT_TRUE(Enabled(core, "recording.ring_start"));
  EXPECT_FALSE(Enabled(core, "recording.ring_stop"));
  ASSERT_EQ(core.OnAction("recording.ring_start"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().sub_state, "RECORD_OUTLINE");
  DriveCore(core, Square(3));
  ASSERT_EQ(core.OnAction("recording.save:mow"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().sub_state, "");
  auto edit = core.TakeMapEdit();
  ASSERT_TRUE(edit);
  core.TakeEvents();
  core.OnMapEditResult(true, "a1", "", "");
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "AREA_RECORDED");
  // At the position of the mower, like every event.
  EXPECT_NEAR(events[0].details["x"].get<double>(), 0.6, 0.1);
  EXPECT_NEAR(events[0].details["y"].get<double>(), -0.05, 0.1);
}

TEST(LogicRecording, ExitDropsWhatIsNotSaved) {
  TestCore core{LogicConfig{}};
  core.OnHardwareStatus(Healthy());
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnAction("recording.start");
  core.OnAction("recording.ring_start");
  DriveCore(core, Square(3));
  core.OnAction("recording.ring_stop");
  ASSERT_EQ(core.OnAction("recording.exit"), ActionResult::kDone);
  EXPECT_FALSE(core.recorder().outline());
  for (const auto& action : AreaRecorder::Actions()) {
    if (!action.id.empty()) {
      EXPECT_FALSE(Enabled(core, action.id)) << action.id;
    }
  }
  // In IDLE the recording actions are refused.
  EXPECT_EQ(core.OnAction("recording.ring_start"), ActionResult::kRejected);
  // Poses outside of AREA_RECORDING make no points.
  core.OnAction("recording.start");
  EXPECT_TRUE(core.recorder().current().empty());
}

// Every action of the recorder is one of the catalog; manual mowing has none and is never offered.
TEST(LogicRecording, ActionsOfTheCatalog) {
  for (const auto& action : AreaRecorder::Actions()) {
    if (!action.id.empty()) {
      EXPECT_NE(mowbite_api::CommandOfAction(action.id, nullptr), nullptr) << action.id;
    }
  }
  TestCore core{LogicConfig{}};
  core.OnHardwareStatus(Healthy());
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnAction("recording.start");
  for (const auto& action : core.Actions()) {
    EXPECT_NE(mowbite_api::CommandOfAction(action.id, nullptr), nullptr) << action.id;
  }
  EXPECT_EQ(core.OnAction("start_manual_mowing"), ActionResult::kRejected);
}

TEST(RecorderDock, TwoPointsGiveTheHeading) {
  AreaRecorder recorder = Writable();
  EXPECT_TRUE(On(recorder, "record_dock"));
  recorder.OnPose(2, 1, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
  // The step the app calls dock: record_dock without start_recording.
  EXPECT_TRUE(On(recorder, "record_dock"));
  EXPECT_FALSE(On(recorder, "start_recording"));
  EXPECT_FALSE(On(recorder, "finish_mowing_area"));
  EXPECT_FALSE(recorder.TakeMapEdit());
  recorder.OnPose(2, 2, M_PI / 2, 0.02f, true);
  recorder.SetDockContact(true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_EQ(edit->kind, MapEdit::Kind::kDock);
  EXPECT_DOUBLE_EQ(edit->x, 2);
  EXPECT_DOUBLE_EQ(edit->y, 2);
  EXPECT_NEAR(edit->heading, M_PI / 2, 1e-9);
  recorder.TakeEvents();
  recorder.OnMapEditResult(true, "dock1", "", "");
  EXPECT_EQ(recorder.SubState(), "");
  EXPECT_TRUE(On(recorder, "start_recording"));
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "DOCK_RECORDED");
  EXPECT_EQ(events[0].details["dock_id"], "dock1");
  EXPECT_NEAR(events[0].details["heading"].get<double>(), M_PI / 2, 1e-9);
}

TEST(RecorderDock, TooCloseKeepsTheFirstPoint) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.OnAction("recording.dock");
  recorder.SetDockContact(true);
  recorder.OnPose(0.45, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  EXPECT_FALSE(recorder.TakeMapEdit());
  EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "DOCK_TOO_CLOSE");
  EXPECT_NEAR(events[0].details["distance"].get<double>(), 0.45, 1e-9);
  EXPECT_DOUBLE_EQ(events[0].details["limit"].get<double>(), 0.5);
  recorder.OnPose(1, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(recorder.TakeMapEdit()->heading, 0, 1e-9);
}

TEST(RecorderDock, NeedsAnAccuratePositionAndAWritableMap) {
  AreaRecorder recorder = Writable();
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  recorder.OnPose(0, 0, 0, 0.4f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.SetMapWritable(false, MapReason(MapDatum::kMismatch, "The map was recorded for another datum"));
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0].details["reason"], "NO_POSITION");
  EXPECT_EQ(events[1].details["reason"], "POSITION_ACCURACY");
  EXPECT_FLOAT_EQ(events[1].details["accuracy"].get<float>(), 0.4f);
  EXPECT_EQ(events[2].details["reason"], "MAP_MISMATCH");
  EXPECT_EQ(recorder.SubState(), "");
}

// RTK float gives no points and no docking station, whatever accuracy it tells.
TEST(Recorder, NoPointsAndNoStationFromRtkFloat) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.OnPose(1, 0, 0, 0.02f, true, true);
  recorder.OnPose(2, 0, 0, 0.02f, true, true);
  EXPECT_EQ(recorder.current().size(), 1u);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "POSITION_ACCURACY");
  EXPECT_NE(events[0].details["message"].get<std::string>().find("RTK float"), std::string::npos);
  recorder.OnPose(2, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), 2u);
  AreaRecorder station = Writable();
  station.OnPose(0, 0, 0, 0.02f, true, true);
  EXPECT_EQ(station.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  station.OnPose(0, 0, 0, 0.02f, true);
  EXPECT_EQ(station.OnAction("recording.dock"), AreaRecorder::Result::kDone);
}

// Points good enough for an outline (0.1 m) put the station beside the marker: it needs what docking needs.
TEST(RecorderDock, TakesItsPointsOnlyAsExactAsDockingNeeds) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.05f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "POSITION_ACCURACY");
  EXPECT_DOUBLE_EQ(events[0].details["limit"].get<double>(), 0.03);
  recorder.OnPose(0, 0, 0, 0.03f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  recorder.SetMaxPositionAccuracy(0.1, 0.02);
  recorder.SetDockContact(true);
  recorder.OnPose(1, 0, 0, 0.03f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
}

TEST(RecorderDock, ARefusedSaveKeepsTheFirstPoint) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.OnAction("recording.dock");
  recorder.SetDockContact(true);
  recorder.OnPose(1, 0, 0, 0.02f, true);
  recorder.OnAction("recording.dock");
  ASSERT_TRUE(recorder.TakeMapEdit());
  recorder.OnMapEditResult(false, "", "STORAGE", "Cannot store the map: disk full");
  EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
  EXPECT_EQ(recorder.TakeEvents().back().details["action"], "record_dock");
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_TRUE(recorder.TakeMapEdit());
}

TEST(RecorderDock, ThePointOnTheContactsNeedsTheContact) {
  RecorderConfig config;
  config.dock_backwards = true;
  AreaRecorder recorder = Writable(config);
  // The first point needs none.
  recorder.OnPose(0, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.TakeNotices().back(),
            "Recorded the point in front of the docking station, now drive backwards onto the contacts");
  recorder.OnPose(-1, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  EXPECT_FALSE(recorder.TakeMapEdit());
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "RECORDING_REFUSED");
  EXPECT_EQ(events[0].details["action"], "record_dock");
  EXPECT_EQ(events[0].details["reason"], "NO_DOCK_CONTACT");
  EXPECT_EQ(events[0].details["severity"], "warning");
  EXPECT_EQ(events[0].details["resume"], "user");
  EXPECT_NE(events[0].details["message"].get<std::string>().find("backwards onto the contacts"), std::string::npos);
  // The first point stays.
  EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
  recorder.SetDockContact(true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  const auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_DOUBLE_EQ(edit->x, -1);
  EXPECT_NEAR(std::fabs(edit->heading), M_PI, 1e-9);
}

// Drives in 1 cm steps from one point to the other.
void DriveTo(AreaRecorder& recorder, Point2 from, Point2 to, float accuracy = 0.02f) {
  const double length = Distance(from, to);
  const double heading = std::atan2(to.y - from.y, to.x - from.x);
  for (int i = 0; i <= static_cast<int>(length * 100 + 0.5); i++) {
    const double part = std::min(1.0, i / (length * 100));
    recorder.OnPose(from.x + (to.x - from.x) * part, from.y + (to.y - from.y) * part, heading, accuracy, true);
  }
}

TEST(RecorderDock, OnePressOnTheContactsIsEnoughAfterAStraightWayIn) {
  AreaRecorder recorder = Writable();
  // Turned towards the station first, then straight in.
  DriveTo(recorder, {0, 0}, {2, 0});
  DriveTo(recorder, {2, 0}, {2, 1.2});
  recorder.SetDockContact(true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  const auto edit = recorder.TakeMapEdit();
  ASSERT_TRUE(edit);
  EXPECT_DOUBLE_EQ(edit->x, 2);
  EXPECT_DOUBLE_EQ(edit->y, 1.2);
  EXPECT_NEAR(edit->heading, M_PI / 2, 0.03);
  recorder.OnMapEditResult(true, "d1", "", "");
  EXPECT_EQ(recorder.TakeEvents().back().type, "DOCK_RECORDED");
}

TEST(RecorderDock, OnePressNeedsAStraightWayInWithGoodPositions) {
  const auto press = [](AreaRecorder& recorder) {
    recorder.SetDockContact(true);
    EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
    EXPECT_FALSE(recorder.TakeMapEdit());
    // No first point on the contacts: the next press after a good way in counts.
    EXPECT_EQ(recorder.SubState(), "");
    const auto events = recorder.TakeEvents();
    return events.empty() ? json::object() : events.back().details;
  };
  // Stood on the contacts from the start.
  AreaRecorder stood = Writable();
  stood.OnPose(2, 0, 0, 0.02f, true);
  EXPECT_EQ(press(stood)["reason"], "DOCK_WAY_IN");
  EXPECT_DOUBLE_EQ(press(stood)["limit"].get<double>(), 0.5);
  // A corner 0.4 m in front of them.
  AreaRecorder corner = Writable();
  DriveTo(corner, {0, 0}, {1, 0});
  DriveTo(corner, {1, 0}, {1, 0.4});
  EXPECT_NEAR(press(corner)["distance"].get<double>(), 0.4, 0.05);
  // Out and in again over a short stretch: the way in is only the last one.
  AreaRecorder again = Writable();
  DriveTo(again, {0, 0}, {1, 0});
  DriveTo(again, {1, 0}, {0.7, 0});
  DriveTo(again, {0.7, 0}, {1, 0});
  EXPECT_NEAR(press(again)["distance"].get<double>(), 0.3, 0.05);
  // Bad positions, a jump and a lost position end what counts.
  AreaRecorder bad = Writable();
  DriveTo(bad, {0, 0}, {0.7, 0}, 0.05f);
  DriveTo(bad, {0.7, 0}, {1, 0});
  EXPECT_EQ(press(bad)["reason"], "DOCK_WAY_IN");
  AreaRecorder dropped = Writable();
  DriveTo(dropped, {0, 0}, {0.7, 0});
  dropped.OnPose(0.7, 0, 0, 0.05f, true);
  DriveTo(dropped, {0.7, 0}, {1, 0});
  EXPECT_EQ(press(dropped)["reason"], "DOCK_WAY_IN");
  AreaRecorder jumped = Writable();
  DriveTo(jumped, {0, 0}, {0.7, 0});
  jumped.OnPositionJump();
  DriveTo(jumped, {0.7, 0}, {1, 0});
  EXPECT_EQ(press(jumped)["reason"], "DOCK_WAY_IN");
  AreaRecorder lost = Writable();
  DriveTo(lost, {0, 0}, {0.7, 0});
  lost.OnPoseLost();
  DriveTo(lost, {0.7, 0}, {1, 0});
  EXPECT_EQ(press(lost)["reason"], "DOCK_WAY_IN");
  // Straight in after all.
  lost.SetDockContact(false);
  DriveTo(lost, {1, 0}, {0.2, 0});
  DriveTo(lost, {0.2, 0}, {1, 0});
  lost.SetDockContact(true);
  EXPECT_EQ(lost.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(lost.TakeMapEdit()->heading, 0, 1e-6);
}

// Onto the contacts in steps of 1 cm on an arc of this radius (m), over length m; its last heading and its position.
Point2 Arc(AreaRecorder& recorder, double radius, double length, bool backwards = false) {
  Point2 at{0, 0};
  for (int i = 0; i <= static_cast<int>(length * 100 + 0.5); i++) {
    const double turned = i * 0.01 / radius;
    at = {radius * std::sin(turned), radius * (1 - std::cos(turned))};
    recorder.OnPose(at.x, at.y, backwards ? turned + M_PI : turned, 0.02f, true);
  }
  return at;
}

TEST(RecorderDock, OnePressAfterAnArcGivesNoHeading) {
  // Within 2 cm of its chord over more than 0.5 m, but 5 to 9 degrees off it at the end.
  for (const double radius : {1.6, 2.0, 3.0}) {
    AreaRecorder recorder = Writable();
    Arc(recorder, radius, 1.2);
    recorder.SetDockContact(true);
    EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused) << radius;
    EXPECT_FALSE(recorder.TakeMapEdit()) << radius;
    const auto events = recorder.TakeEvents();
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].details["reason"], "DOCK_WAY_IN");
    EXPECT_LT(events[0].details["distance"].get<double>(), 0.5);
  }
  // Hardly bent: the heading is within the 4 degrees of the one it stands in.
  AreaRecorder recorder = Writable();
  Arc(recorder, 12, 1.0);
  recorder.SetDockContact(true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(recorder.TakeMapEdit()->heading, 1.0 / 12, 0.07);
}

// The Tron tells the contact for about 6 s after it drove off.
TEST(RecorderDock, APressOnTheWayOutIsTheFirstPointWhileTheContactIsStillTold) {
  for (const bool drove_in : {true, false}) {
    AreaRecorder recorder = Writable();
    if (drove_in) DriveTo(recorder, {0, 0}, {1.2, 0});
    else recorder.OnPose(1.2, 0, 0, 0.02f, true);
    recorder.SetDockContact(true);
    // Straight back out, the front to the station.
    for (int i = 0; i <= 80; i++) {
      recorder.OnPose(1.2 - i * 0.01, 0, 0, 0.02f, true);
      recorder.SetDockContact(true);
    }
    ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
    EXPECT_FALSE(recorder.TakeMapEdit());
    EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
    recorder.SetDockContact(false);
    recorder.OnPose(1.2, 0, 0, 0.02f, true);
    recorder.SetDockContact(true);
    ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
    const auto edit = recorder.TakeMapEdit();
    ASSERT_TRUE(edit);
    EXPECT_DOUBLE_EQ(edit->x, 1.2);
    EXPECT_NEAR(edit->heading, 0, 1e-6);
  }
}

TEST(RecorderDock, AJumpOnTheContactsMovesTheirPlaceWithIt) {
  AreaRecorder recorder = Writable();
  DriveTo(recorder, {0, 0}, {1.2, 0});
  recorder.SetDockContact(true);
  recorder.OnPositionJump();
  recorder.OnPose(1.2, 0.5, 0, 0.02f, true);
  // Still on the contacts, so no first point; the way in lies elsewhere now.
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  EXPECT_EQ(recorder.TakeEvents().back().details["reason"], "DOCK_WAY_IN");
  EXPECT_EQ(recorder.SubState(), "");
}

TEST(RecorderDock, AFirstPointBesideTheWayInGivesNoHeading) {
  // Half a metre beside the station, 2 m before it, then in a bend onto the contacts.
  const auto record = [](double straight, double heading) {
    AreaRecorder recorder = Writable();
    recorder.OnPose(-2, 0.5, 0, 0.02f, true);
    EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
    DriveTo(recorder, {-2, 0.5}, {-straight, 0});
    DriveTo(recorder, {-straight, 0}, {0, 0});
    recorder.OnPose(0, 0, heading, 0.02f, true);
    recorder.SetDockContact(true);
    return recorder;
  };
  AreaRecorder bent = record(0.3, 0);
  EXPECT_EQ(bent.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  const auto events = bent.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["reason"], "DOCK_WAY_IN");
  EXPECT_LT(events[0].details["distance"].get<double>(), 0.45);
  // Straight at the end: that way counts.
  AreaRecorder straight = record(0.8, 0);
  ASSERT_EQ(straight.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(straight.TakeMapEdit()->heading, 0, 0.03);
  // In line with the first point but for the error of the two positions.
  AreaRecorder line = record(0.1, std::atan2(-0.5, 2) + 5 * M_PI / 180);
  ASSERT_EQ(line.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(line.TakeMapEdit()->heading, std::atan2(-0.5, 2), 1e-6);
}

TEST(RecorderDock, AJumpDropsTheFirstPoint) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  recorder.OnPositionJump();
  EXPECT_EQ(recorder.SubState(), "");
  EXPECT_TRUE(On(recorder, "start_recording"));
  recorder.OnPose(1, 0.1, 0, 0.02f, true);
  recorder.SetDockContact(true);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  EXPECT_EQ(recorder.TakeEvents().back().details["reason"], "DOCK_WAY_IN");
}

TEST(RecorderDock, StandingOnTheContactsDoesNotWearTheWayInOff) {
  AreaRecorder recorder = Writable();
  DriveTo(recorder, {0, 0}, {1.2, 0});
  recorder.SetDockContact(true);
  // A minute of noise, up to 3 cm to each side and back.
  for (int i = 0; i < 600; i++) {
    recorder.OnPose(1.2 + 0.03 * std::sin(i * 0.7), 0.03 * std::cos(i * 1.1), 0, 0.02f, true);
  }
  recorder.OnPose(1.2, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(recorder.TakeMapEdit()->heading, 0, 0.01);
}

TEST(RecorderDock, OnePressOnAStationTheMowerBacksOnto) {
  RecorderConfig config;
  config.dock_backwards = true;
  AreaRecorder backwards = Writable(config);
  Arc(backwards, 1000, 1.0, true);
  backwards.SetDockContact(true);
  ASSERT_EQ(backwards.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  // The way onto the contacts, not the front of the mower.
  EXPECT_NEAR(backwards.TakeMapEdit()->heading, 0, 0.01);
  // Forwards onto such a station is not its way in.
  AreaRecorder forwards = Writable(config);
  Arc(forwards, 1000, 1.0);
  forwards.SetDockContact(true);
  EXPECT_EQ(forwards.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
}

TEST(RecorderDock, BothPointsNeedAValidHeading) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, false);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  EXPECT_EQ(recorder.SubState(), "");
  recorder.OnPose(0, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  recorder.SetDockContact(true);
  recorder.OnPose(0, 1, 0, 0.02f, false);
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].details["reason"], "NO_HEADING");
  EXPECT_EQ(events[1].details["reason"], "NO_HEADING");
  EXPECT_EQ(events[1].details["severity"], "warning");
  EXPECT_EQ(recorder.SubState(), "RECORD_DOCKING_POSITION");
  recorder.OnPose(0, 1, M_PI / 2, 0.02f, true);
  ASSERT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kDone);
  EXPECT_NEAR(recorder.TakeMapEdit()->heading, M_PI / 2, 1e-9);
}

TEST(RecorderDock, DiscardDropsTheFirstPoint) {
  AreaRecorder recorder = Writable();
  recorder.OnPose(0, 0, 0, 0.02f, true);
  recorder.OnAction("recording.dock");
  EXPECT_TRUE(On(recorder, "finish_discard"));
  ASSERT_EQ(recorder.OnAction("recording.discard"), AreaRecorder::Result::kDone);
  EXPECT_EQ(recorder.SubState(), "");
  EXPECT_TRUE(On(recorder, "start_recording"));
}

TEST(RecorderDock, NotWhileAnAreaIsRecorded) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  EXPECT_FALSE(On(recorder, "record_dock"));
  Drive(recorder, Square(2));
  recorder.OnAction("recording.ring_stop");
  EXPECT_FALSE(On(recorder, "record_dock"));
  EXPECT_EQ(recorder.OnAction("recording.dock"), AreaRecorder::Result::kRefused);
}

TEST(RecorderOverlay, EmptyAtFirst) {
  AreaRecorder recorder = Writable();
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  EXPECT_EQ(recorder.Overlay().dump(), R"({"polygons":[]})");
  EXPECT_FALSE(recorder.TakeOverlayChanged());
}

TEST(RecorderOverlay, LinesInMillimetres) {
  AreaRecorder recorder = Writable();
  recorder.TakeOverlayChanged();
  recorder.OnAction("recording.ring_start");
  recorder.OnPose(0, 0, 0, 0.02f, true);
  // One point is no line yet.
  EXPECT_TRUE(recorder.Overlay()["polygons"].empty());
  recorder.OnPose(1, 0, 0, 0.02f, true);
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  json line = recorder.Overlay()["polygons"][0];
  EXPECT_EQ(line["is_closed"], 0);
  EXPECT_EQ(line["color"], "blue");
  EXPECT_DOUBLE_EQ(line["line_width"].get<double>(), 0.1);
  ASSERT_EQ(line["poly"].size(), 2u);
  EXPECT_DOUBLE_EQ(line["poly"][1]["x"].get<double>(), 1.0);
  // Only the form of OpenMower.
  EXPECT_EQ(line.size(), 4u);
  recorder.OnPose(1.123456, 0.2, 0, 0.02f, true);
  EXPECT_EQ(recorder.Overlay()["polygons"][0]["poly"][2].dump(), R"({"x":1.123,"y":0.2})");
  recorder.OnAction("recording.undo", nullptr, 0.1);
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  EXPECT_EQ(recorder.Overlay()["polygons"][0]["poly"].size(), 2u);
  recorder.OnAction("recording.auto_points:on");

  // A pose too close changes nothing.
  recorder.OnPose(1.05, 0, 0, 0.02f, true);
  EXPECT_FALSE(recorder.TakeOverlayChanged());

  Drive(recorder, {{1, 0}, {1, 1}, {0, 1}, {0, 0.05}});
  recorder.OnAction("recording.ring_stop");
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  json polygons = recorder.Overlay()["polygons"];
  ASSERT_EQ(polygons.size(), 1u);
  EXPECT_EQ(polygons[0]["color"], "green");
  EXPECT_EQ(polygons[0]["is_closed"], 1);

  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0.2, 0.2}, {0.6, 0.2}, {0.6, 0.6}, {0.2, 0.55}});
  recorder.OnAction("recording.ring_stop");
  polygons = recorder.Overlay()["polygons"];
  ASSERT_EQ(polygons.size(), 2u);
  EXPECT_EQ(polygons[1]["color"], "red");

  recorder.OnAction("recording.save:mow");
  recorder.TakeMapEdit();
  recorder.TakeOverlayChanged();
  recorder.OnMapEditResult(true, "a", "", "");
  EXPECT_TRUE(recorder.TakeOverlayChanged());
  EXPECT_TRUE(recorder.Overlay()["polygons"].empty());
}

TEST(RecorderOverlay, LeavingRecordingClearsIt) {
  TestCore core{LogicConfig{}};
  core.OnHardwareStatus(Healthy());
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnAction("recording.start");
  core.OnAction("recording.ring_start");
  DriveCore(core, {{0, 0}, {1, 0}});
  EXPECT_EQ(core.MapOverlay()["polygons"].size(), 1u);
  core.TakeOverlayChanged();
  core.OnAction("recording.exit");
  EXPECT_TRUE(core.TakeOverlayChanged());
  EXPECT_TRUE(core.MapOverlay()["polygons"].empty());
}

namespace {

// A ring as the recorder takes it along the corners: a point whenever the mower is more than 0.1 m from the last one,
// turning on the spot at each corner; the heading is that of the side it drives on. noise: sigma (m) of each point,
// and a tenth of it in rad for the heading.
struct Track {
  Ring ring;
  std::vector<PointMark> marks;
};

Track Recorded(const Ring& corners, double noise = 0, unsigned seed = 1) {
  Track track;
  for (size_t i = 0; i + 1 < corners.size(); i++) {
    const Point2& a = corners[i];
    const Point2& b = corners[i + 1];
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    const int steps = static_cast<int>(std::round(Distance(a, b) / 0.01));
    for (int s = 0; s <= steps; s++) {
      const Point2 at{a.x + (b.x - a.x) * s / steps, a.y + (b.y - a.y) * s / steps};
      if (!track.ring.empty() && Distance(track.ring.back(), at) <= 0.1) continue;
      track.ring.push_back(at);
      PointMark mark;
      mark.heading = heading;
      mark.automatic = mark.joined = true;
      track.marks.push_back(mark);
    }
  }
  std::mt19937 source(seed);
  std::normal_distribution<double> error(0, noise > 0 ? noise : 1);
  if (noise > 0) {
    for (auto& p : track.ring) {
      p.x += error(source);
      p.y += error(source);
    }
    for (auto& mark : track.marks) mark.heading += error(source) / 10;
  }
  return track;
}

// A rectangle of w by h from the middle of its first side, ending 0.05 m short of the start on that side: a ring as
// closed over a crossing.
Ring Rectangle(double w, double h) {
  return {{w / 2, 0}, {w, 0}, {w, h}, {0, h}, {0, 0}, {w / 2 - 0.05, 0}};
}

// The same with its corners as arcs of radius r.
Ring Rounded(double w, double h, double r) {
  Ring corners;
  const double centres[4][3] = {{w - r, r, -M_PI / 2}, {w - r, h - r, 0}, {r, h - r, M_PI / 2}, {r, r, M_PI}};
  for (const auto& c : centres) {
    for (int k = 0; k <= 12; k++) {
      const double angle = c[2] + M_PI / 2 * k / 12;
      corners.push_back({c[0] + r * std::cos(angle), c[1] + r * std::sin(angle)});
    }
  }
  corners.push_back({corners.front().x - 0.05, corners.front().y});
  return corners;
}

// The track CloseRing judges for a ring closed over a crossing: on from the last point to the middle of the first
// edge, so that the last edge crosses the first.
Track Crossing(Track ring) {
  ring.ring.push_back({(ring.ring[0].x + ring.ring[1].x) / 2, (ring.ring[0].y + ring.ring[1].y) / 2});
  ring.marks.push_back(ring.marks[0]);
  return ring;
}

}  // namespace

TEST(DrivenRing, StraightSidesAndCornersTurnedOnTheSpot) {
  const Track track = Crossing(Recorded(Rectangle(3, 2)));
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "");
}

TEST(DrivenRing, AnArc) {
  Track track;
  for (int k = 0; k < 125; k++) {
    const double angle = 2 * M_PI * k / 126;
    track.ring.push_back({2 * std::cos(angle), 2 * std::sin(angle)});
    PointMark mark;
    mark.heading = angle + M_PI / 2;
    mark.automatic = mark.joined = true;
    track.marks.push_back(mark);
  }
  track = Crossing(track);
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "");
}

TEST(DrivenRing, AQuarterTurnOnTheSpotFromTheRecorder) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Lap(3, 2));
  EXPECT_EQ(DrivenReason(recorder), "");
}

TEST(DrivenRing, FiveHundredEdgesWithTheNoiseOfRtk) {
  // sigma 1.1 cm on every point. Over 1000 seeds 0.4 % of such rings fail by DIRECTION, and 5.5 % of rectangles with
  // corners turned on the spot by SHARP_TURN; with 5 mm none (the localization filters the pose).
  const Track track = Crossing(Recorded(Rounded(17, 10.5, 1.0), 0.011, 7));
  ASSERT_GE(track.ring.size(), 500u);
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "");
  const Track rectangle = Crossing(Recorded(Rectangle(17, 10.5), 0.005, 7));
  EXPECT_EQ(DrivenProblem(rectangle.ring, rectangle.marks, true), "");
}

TEST(DrivenRing, APointByHandOrAfterABreak) {
  for (const char* code : {"MANUAL_POINT", "INTERRUPTED"}) {
    Track track = Crossing(Recorded(Rectangle(3, 2)));
    PointMark& mark = track.marks[10];
    if (std::string(code) == "MANUAL_POINT") mark.automatic = false;
    if (std::string(code) == "INTERRUPTED") mark.joined = false;
    EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), code);
  }
  // joined of the first point belongs to the edge before the track, that of the last one counts.
  Track track = Crossing(Recorded(Rectangle(3, 2)));
  track.marks[0].joined = false;
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "");
  track.marks.back().joined = false;
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "INTERRUPTED");
  track.marks.back().joined = true;
  // The first reason in the order of the list; how the first point was taken counts.
  track.marks[5].joined = false;
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "INTERRUPTED");
  track.marks[0].automatic = false;
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "MANUAL_POINT");
}

TEST(DrivenRing, AnEdgeLongerThanThirtyCentimetres) {
  Track track = Crossing(Recorded(Rectangle(3, 2)));
  // Points 0.11 m apart: one out of three gaps of 0.33 m.
  const Ring with_gap = [&] {
    Ring ring = track.ring;
    ring.erase(ring.begin() + 10, ring.begin() + 12);
    return ring;
  }();
  std::vector<PointMark> marks = track.marks;
  marks.erase(marks.begin() + 10, marks.begin() + 12);
  EXPECT_EQ(DrivenProblem(with_gap, marks, true), "GAP");
  // Up to 0.3 m: two of 0.11 m are 0.22.
  track.ring.erase(track.ring.begin() + 10);
  track.marks.erase(track.marks.begin() + 10);
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "");
}

TEST(DrivenRing, AnEdgeBackwardsOrSideways) {
  Track track = Crossing(Recorded(Rectangle(3, 2)));
  // Point 10 behind point 9 on the first side, heading still east.
  Track backwards = track;
  backwards.ring[10] = {backwards.ring[9].x - 0.05, 0};
  EXPECT_EQ(DrivenProblem(backwards.ring, backwards.marks, true), "DIRECTION");
  // A step of 0.2 m to the side with the same heading, then on along the new line.
  Track sideways = track;
  for (size_t k = 10; k < 20; k++) sideways.ring[k].y += 0.2;
  EXPECT_EQ(DrivenProblem(sideways.ring, sideways.marks, true), "DIRECTION");
}

TEST(DrivenRing, AHalfTurnOnTheSpot) {
  // Out along y = 0, a half turn on the spot, back the same way: which way it turned is not in the line.
  const Track track = Crossing(Recorded({{0, 0}, {5, 0}, {4, 0}, {4, 2}, {-1, 2}, {-1, 0}, {-0.05, 0}}));
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, true), "SHARP_TURN");
  // Two quarter turns 0.1 m apart: each turn is clear, so the line is.
  const Track two = Crossing(Recorded({{0, 0}, {5, 0}, {5, 0.1}, {4, 0.1}, {4, 2}, {-1, 2}, {-1, 0}, {-0.05, 0}}));
  EXPECT_EQ(DrivenProblem(two.ring, two.marks, true), "");
}

TEST(DrivenRing, AFlatCrossingOrAStartReachedClosesTheRing) {
  // Without a crossing the closing edge counts up to 0.3 m, as a driven edge.
  const Track track = Recorded(Rectangle(3, 2));
  ASSERT_LE(Distance(track.ring.back(), track.ring.front()), 0.3);
  EXPECT_EQ(DrivenProblem(track.ring, track.marks, false), "");
  // Past the start and back to it: the closing edge turns round.
  const Track back = Recorded({{1.5, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0}, {1.7, 0}});
  ASSERT_LE(Distance(back.ring.back(), back.ring.front()), 0.3);
  EXPECT_EQ(DrivenProblem(back.ring, back.marks, false), "SHARP_TURN");
  // Before GAP: 0.5 m short of the start.
  const Track short_of = Recorded({{1.5, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0}, {1, 0}});
  EXPECT_EQ(DrivenProblem(short_of.ring, short_of.marks, false), "CLOSING");
  // Across the first edge at a right angle.
  const Track across = Recorded({{0, 0}, {3, 0}, {3, 2}, {0.05, 2}, {0.05, -0.1}});
  ASSERT_LT(across.ring.back().y, 0);
  EXPECT_EQ(DrivenProblem(across.ring, across.marks, true), "CLOSING");
}

TEST(RecorderDriven, ReversingTakesPointsBackAndTheRingStaysDriven) {
  AreaRecorder plain = Writable();
  plain.OnAction("recording.ring_start");
  Drive(plain, Lap(3, 2));
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  const size_t before = recorder.current().size();
  // 1 m straight back, heading east, then forward again; the wheels show it first, one hint for both.
  for (int s = 1; s <= 20; s++) {
    recorder.OnWheelTravel(-0.05, kTick);
    recorder.OnPose(2 - 0.05 * s, 0, 0, 0.02f, true);
  }
  EXPECT_LT(recorder.current().size(), before - 7);
  EXPECT_LE(recorder.current().back().x, 1.0 + 1e-9);
  Drive(recorder, {{1, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
  EXPECT_NEAR(static_cast<double>(recorder.current().size()), static_cast<double>(plain.current().size()), 2);
  for (const auto& p : recorder.current()) EXPECT_TRUE(std::fabs(p.y) < 1e-9 || p.x > 2.9 || p.y > 0.1 || p.x < 0.7);
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "RECORDING_REFUSED");
  EXPECT_EQ(events[0].details["action"], "point");
  EXPECT_EQ(events[0].details["reason"], "REVERSING");
  EXPECT_EQ(events[0].details["resume"], "auto");
  const auto notices = recorder.TakeNotices();
  EXPECT_NE(std::find_if(notices.begin(), notices.end(),
                         [](const std::string& line) { return line.find("while reversing") != std::string::npos; }),
            notices.end());
  // Back on the line and forward again: the edge after it is short and keeps its direction.
  EXPECT_EQ(DrivenReason(recorder), "");
  EXPECT_EQ(DrivenReason(plain), "");
}

TEST(RecorderDriven, ReversingOnAnArcWithAnOffsetFails) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  // Back 1 m bending 0.3 m to the left, then forward along y = 0.3.
  for (int s = 1; s <= 20; s++) {
    const double t = 0.05 * s;
    recorder.OnPose(2 - t, 0.3 * t * t, std::atan2(-0.6 * t, 1), 0.02f, true);
  }
  Drive(recorder, {{1, 0.3}, {3, 0.3}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
  EXPECT_EQ(DrivenReason(recorder), "GAP");
}

TEST(RecorderDriven, LessThanTwoStepsBackwardsChangeNothing) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  const size_t before = recorder.current().size();
  // 0.09 m back is at most one judged step.
  for (int k = 1; k <= 9; k++) recorder.OnPose(2 - 0.01 * k, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), before);
  Drive(recorder, {{1.91, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
  EXPECT_TRUE(recorder.TakeEvents().empty());
  EXPECT_EQ(DrivenReason(recorder), "");
}

TEST(RecorderDriven, AHalfTurnOnTheSpotTakesNothingBack) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  const size_t before = recorder.current().size();
  for (int k = 0; k <= 18; k++) recorder.OnPose(2, 0, M_PI * k / 18, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), before);
  // Forward the other way: on, nothing taken back.
  for (int s = 1; s <= 10; s++) recorder.OnPose(2 - 0.05 * s, 0, M_PI, 0.02f, true);
  EXPECT_GT(recorder.current().size(), before);
  EXPECT_TRUE(recorder.TakeEvents().empty());
}

// Reversing, then a turn on the spot: the points now ahead of the mower stay, only a step back takes any.
TEST(RecorderDriven, ATurnOnTheSpotWhileReversingTakesNothingBack) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  for (int s = 1; s <= 8; s++) recorder.OnPose(2 - 0.05 * s, 0, 0, 0.02f, true);
  ASSERT_EQ(recorder.TakeEvents().size(), 1u);
  const size_t after_back = recorder.current().size();
  ASSERT_GT(after_back, 2u);
  for (int k = 0; k <= 18; k++) recorder.OnPose(1.6, 0, M_PI * k / 18, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), after_back);
}

// Turned away from the track it drove, the mower has all of it ahead: backwards it loses no more than the way back.
TEST(RecorderDriven, ReversingAcrossTheTrackKeepsTheRestOfIt) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {10, 0}});
  const size_t before = recorder.current().size();
  for (int k = 0; k <= 9; k++) recorder.OnPose(10, 0, M_PI / 2 * k / 9, 0.02f, true);
  ASSERT_EQ(recorder.current().size(), before);
  for (int s = 1; s <= 8; s++) recorder.OnPose(10, -0.05 * s, M_PI / 2, 0.02f, true);
  EXPECT_LT(recorder.current().size(), before);
  EXPECT_GT(recorder.current().back().x, 10 - 0.4 * 1.5 - 0.4);
  // Each stretch counts for itself.
  for (int s = 1; s <= 8; s++) recorder.OnPose(10, -0.4 + 0.05 * s, M_PI / 2, 0.02f, true);
  const size_t again = recorder.current().size();
  for (int s = 1; s <= 4; s++) recorder.OnPose(10, -0.05 * s, M_PI / 2, 0.02f, true);
  EXPECT_LT(recorder.current().size(), again);
  EXPECT_GT(recorder.current().back().x, 9);
}

// Back along a bend all of it goes, although the way back is shorter than the track.
TEST(RecorderDriven, ReversingAlongABendTakesAllOfIt) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {3, 0}});
  const size_t straight = recorder.current().size();
  // A quarter of a circle of 1 m to the left, forward and back.
  for (int k = 1; k <= 30; k++) {
    const double a = M_PI / 2 * k / 30;
    recorder.OnPose(3 + std::sin(a), 1 - std::cos(a), a, 0.02f, true);
  }
  ASSERT_GT(recorder.current().size(), straight + 8);
  for (int k = 29; k >= -4; k--) {
    const double a = M_PI / 2 * std::max(k, 0) / 30;
    recorder.OnPose(3 + std::sin(a) + std::min(k, 0) * 0.05, 1 - std::cos(a), a, 0.02f, true);
  }
  EXPECT_LE(recorder.current().size(), straight);
  EXPECT_LE(recorder.current().back().x, 3);
}

TEST(RecorderDriven, StandingWithNoiseTakesNothingBack) {
  // The pose of the localization, which averages GNSS while the wheels stand (5 mm).
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  const size_t before = recorder.current().size();
  std::mt19937 source(3);
  for (double sigma : {0.005, 0.011}) {
    // 60 s at 10 Hz; 1.1 cm is RTK without the filter, where two steps backwards in a row keep it.
    std::normal_distribution<double> error(0, sigma);
    for (int k = 0; k < 600; k++) recorder.OnPose(2 + error(source), error(source), error(source) / 10, 0.02f, true);
    EXPECT_EQ(recorder.current().size(), before) << sigma;
    EXPECT_TRUE(recorder.TakeEvents().empty()) << sigma;
  }
}

TEST(RecorderDriven, OneHintForEachStretchBackwards) {
  for (const bool wheels : {false, true}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    Drive(recorder, {{0, 0}, {3, 0}});
    for (int round = 0; round < 2; round++) {
      for (const double step : {-0.05, 0.05}) {
        for (int s = 1; s <= 10; s++) {
          if (wheels) recorder.OnWheelTravel(step, kTick);
          recorder.OnPose(step < 0 ? 3 - 0.05 * s : 2.5 + 0.05 * s, 0, 0, 0.02f, true);
        }
      }
    }
    int hints = 0;
    for (const auto& event : recorder.TakeEvents()) hints += event.details["reason"] == "REVERSING";
    EXPECT_EQ(hints, 2) << wheels;
  }
}

TEST(RecorderDriven, OneHintAlsoWhenAPointComesWhileReversing) {
  // Points every 0.125 m up to 2 m. Back from there in steps of 1/64 m the wheels show it after 0.03 m, a point comes
  // at 0.11 m, the pose shows it at 0.125 m.
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  for (int k = 0; k <= 32; k++) recorder.OnPose(k / 16.0, 0, 0, 0.02f, true);
  for (int k = 1; k <= 30; k++) {
    recorder.OnWheelTravel(-1 / 64.0, kTick);
    recorder.OnPose(2 - k / 64.0, 0, 0, 0.02f, true);
    if (k == 7) {
      ASSERT_EQ(recorder.current().back().x, 2 - 7 / 64.0);
    }
  }
  int hints = 0;
  for (const auto& event : recorder.TakeEvents()) hints += event.details["reason"] == "REVERSING";
  EXPECT_EQ(hints, 1);
}

TEST(RecorderDriven, TheWheelsShowReversingFromTwoCentimetres) {
  // Wheel travel (m) while the pose stands at (2, 0), and whether that is reversing.
  const std::vector<std::pair<std::vector<double>, bool>> cases = {{{-0.01, -0.01, -0.01}, true},
                                                                   {{-0.015, 0.015}, false},
                                                                   {{-0.015, 0.005, -0.015}, true},
                                                                   {{-0.015, 0.015, -0.015}, false}};
  for (const auto& [travel, reversing] : cases) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    Drive(recorder, {{0, 0}, {2, 0}});
    const size_t before = recorder.current().size();
    for (const double metres : travel) recorder.OnWheelTravel(metres, kTick);
    EXPECT_EQ(recorder.current().size(), before);
    Drive(recorder, {{2, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
    int hints = 0;
    for (const auto& event : recorder.TakeEvents()) hints += event.details["reason"] == "REVERSING";
    EXPECT_EQ(hints, reversing ? 1 : 0) << travel.size();
    EXPECT_EQ(DrivenReason(recorder), "") << travel.size();
  }
}

// Standing wheels: the reported speed swings by up to 9 mm/s around a bias of -0.5 mm/s, as measured on the Tron.
TEST(RecorderDriven, StandingWheelsAreNoReversingForTenMinutes) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  std::mt19937 source(7);
  std::uniform_real_distribution<double> noise(-0.009, 0.009);
  for (int k = 0; k < 60000; k++) recorder.OnWheelTravel((-0.0005 + noise(source)) * kTick, kTick);
  Drive(recorder, {{2, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
  for (const auto& event : recorder.TakeEvents()) EXPECT_NE(event.details["reason"], "REVERSING");
  EXPECT_EQ(DrivenReason(recorder), "");
}

// Back at speed (m/s) for seconds: reversing, and when it is seen at the latest (s).
TEST(RecorderDriven, ReversingAboveTheLeakIsSeen) {
  const struct {
    double speed, seconds;
    bool reversing;
    double by;
  } cases[] = {{0.05, 1.0, true, 0.5}, {0.04, 1.0, true, 0.6}, {0.006, 30.0, true, 21.0}, {0.004, 120.0, false, 0}};
  for (const auto& c : cases) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    Drive(recorder, {{0, 0}, {2, 0}});
    double seen = -1;
    for (int k = 1; k * kTick <= c.seconds + 1e-9; k++) {
      recorder.OnWheelTravel(-c.speed * kTick, kTick);
      for (const auto& event : recorder.TakeEvents()) {
        if (event.details["reason"] == "REVERSING" && seen < 0) seen = k * kTick;
      }
    }
    EXPECT_EQ(seen >= 0, c.reversing) << c.speed;
    if (c.reversing) {
      EXPECT_LE(seen, c.by) << c.speed;
    }
  }
}

TEST(RecorderDriven, UnderTenCentimetresBackOnlyTheWheelsShowIt) {
  // 0.09 m back on the second side, under the two steps of the pose, then on the spot 60 degrees outwards and on:
  // the edge from the last point turns away from the way driven.
  for (const bool wheels : {false, true}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    Drive(recorder, {{0, 0}, {3, 0}, {3, 1}});
    for (int k = 1; k <= 9; k++) {
      if (wheels) recorder.OnWheelTravel(-0.01, kTick);
      recorder.OnPose(3, 1 - 0.01 * k, M_PI / 2, 0.02f, true);
    }
    const Point2 out{3 + 0.5 * std::cos(M_PI / 6), 0.91 + 0.5 * std::sin(M_PI / 6)};
    Drive(recorder, {{3, 0.91}, out, {out.x, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
    int hints = 0;
    for (const auto& event : recorder.TakeEvents()) hints += event.details["reason"] == "REVERSING";
    EXPECT_EQ(hints, wheels ? 1 : 0);
    EXPECT_EQ(DrivenReason(recorder), "") << wheels;
  }
}

TEST(RecorderDriven, ReversingWithoutAutomaticPointsTakesNothingBack) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {2, 0}});
  recorder.OnAction("recording.auto_points:off");
  const size_t before = recorder.current().size();
  for (int s = 1; s <= 10; s++) recorder.OnPose(2 - 0.05 * s, 0, 0, 0.02f, true);
  EXPECT_EQ(recorder.current().size(), before);
}

TEST(RecorderDriven, AreaRecordedSaysWhichRingsWereDriven) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Lap(5, 5));
  recorder.OnAction("recording.ring_stop");
  // One obstacle driven, one with a break of the position.
  recorder.OnAction("recording.ring_start");
  Drive(recorder, Square(1, 1, 1));
  recorder.OnAction("recording.ring_stop");
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{3, 3}, {4, 3}, {4, 3.5}});
  recorder.OnPoseLost();
  Drive(recorder, {{4, 3.5}, {4, 4}, {3, 4}, {3, 3.15}, {3.6, 2.95}});
  recorder.OnAction("recording.ring_stop");
  ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
  const auto edit = recorder.TakeMapEdit();
  EXPECT_EQ(edit->outline_driven_reason, "");
  EXPECT_EQ(edit->obstacles_driven_reason, (std::vector<std::string>{"", "INTERRUPTED"}));
  recorder.TakeEvents();
  recorder.OnMapEditResult(true, "lawn1", "", "");
  auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["driven"], true);
  EXPECT_FALSE(events[0].details.contains("driven_reason"));
  EXPECT_EQ(events[0].details["obstacles_driven"], 1);
}

TEST(RecorderDriven, AnOutlineByHandIsNotDriven) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  recorder.OnAction("recording.auto_points:off");
  for (const Point2& p : Ring{{0, 0}, {2, 0}, {2, 2}, {0, 2}}) {
    recorder.OnAction("recording.point");
    recorder.OnPose(p.x, p.y, 0, 0.02f, true);
  }
  ASSERT_EQ(recorder.OnAction("recording.save:mow"), AreaRecorder::Result::kDone);
  recorder.TakeMapEdit();
  recorder.TakeEvents();
  recorder.OnMapEditResult(true, "lawn1", "", "");
  const auto events = recorder.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["driven"], false);
  EXPECT_EQ(events[0].details["driven_reason"], "MANUAL_POINT");
  EXPECT_EQ(events[0].details["obstacles_driven"], 0);
}

TEST(RecorderDriven, AJumpOfThePositionIsABreak) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {3, 0}, {3, 1}});
  recorder.OnPositionJump();
  Drive(recorder, {{3, 1}, {3, 2}, {0, 2}, {0, 0.15}, {0.6, -0.05}});
  EXPECT_EQ(DrivenReason(recorder), "INTERRUPTED");
}

namespace {

// Around 3 by 2 m from (from, 0) and down the last side to (0, d); then poses every 0.11 m at angle degrees below the
// first side, so that each makes a point, up to past. stop(k) comes before the pose k, after the corner.
template <typename Stop>
void LapCrossingAt(AreaRecorder& recorder, double degrees, double d, double past, Stop stop, double from = 0) {
  Drive(recorder, {{from, 0}, {3, 0}, {3, 2}, {0, 2}, {0, d}});
  const double a = degrees * M_PI / 180;
  recorder.OnPose(0, d, -a, 0.02f, true);
  const double crossing = d / std::sin(a);
  for (int k = 1; 0.11 * k <= crossing + past; k++) {
    stop(k);
    recorder.OnPose(0.11 * k * std::cos(a), d - 0.11 * k * std::sin(a), -a, 0.02f, true);
  }
}

}  // namespace

TEST(RecorderDriven, ClosingOverACrossingOfUpToThirtyDegrees) {
  // 29.9 for 30: the direction of the edges is computed, the limit not.
  for (const double degrees : {3.0, 15.0, 29.9, 45.0}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    LapCrossingAt(recorder, degrees, degrees < 10 ? 0.03 : 0.15, 0.5, [](int) {});
    ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone) << degrees;
    EXPECT_GT(recorder.trimmed_points(), 0u) << degrees;
    EXPECT_EQ(DrivenReason(recorder), degrees < 30 ? "" : "CLOSING") << degrees;
  }
}

TEST(RecorderDriven, AStraightLineOfPointsDoesNotCrossItself) {
  // Points of one straight line, poses every 0.01 m: two pieces 1.2 m apart once seemed to cross by rounding, so
  // that the line from inside at 60 degrees kept the ring open.
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  // These exact poses; other steps round differently.
  const Ring way{{5, 0}, {10, 0}, {10, 6}, {0, 6}, {0, 0}, {5, 0.866}, {6, -0.866}};
  for (size_t k = 0; k + 1 < way.size(); k++) {
    const Point2& a = way[k];
    const Point2& b = way[k + 1];
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    const int steps = static_cast<int>(std::ceil(Distance(a, b) / 0.01 - 1e-9));
    for (int s = 0; s <= steps; s++) {
      recorder.OnPose(a.x + (b.x - a.x) * s / steps, a.y + (b.y - a.y) * s / steps, heading, 0.02f, true);
    }
  }
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  EXPECT_GT(recorder.trimmed_points(), 0u);
  EXPECT_EQ(DrivenReason(recorder), "CLOSING");
}

TEST(RecorderDriven, ABreakOrReversingOnTheEdgeIntoTheCrossingCounts) {
  // At 15 degrees from 0.15 m the track crosses the first side 0.58 m after the corner: the point at 0.55 m is the
  // last one kept, the one at 0.66 m the first cut off.
  AreaRecorder plain = Writable();
  plain.OnAction("recording.ring_start");
  LapCrossingAt(plain, 15, 0.15, 0.5, [](int) {});
  EXPECT_EQ(DrivenReason(plain), "");

  AreaRecorder broken = Writable();
  broken.OnAction("recording.ring_start");
  LapCrossingAt(broken, 15, 0.15, 0.5, [&](int k) {
    if (k != 6) return;
    ASSERT_NEAR(broken.current().back().y, 0.15 - 0.55 * std::sin(15 * M_PI / 180), 1e-9);
    broken.OnPositionJump();
  });
  EXPECT_EQ(DrivenReason(broken), "INTERRUPTED");

  // Back from 0.55 m to 0.43 m takes back the points at 0.44 and 0.55 m; the first point after it comes at 0.66 m.
  AreaRecorder reversed = Writable();
  reversed.OnAction("recording.ring_start");
  const double a = 15 * M_PI / 180;
  LapCrossingAt(reversed, 15, 0.15, 0.5, [&](int k) {
    if (k != 6) return;
    for (const double s : {0.49, 0.43}) reversed.OnPose(s * std::cos(a), 0.15 - s * std::sin(a), -a, 0.02f, true);
  });
  EXPECT_EQ(DrivenReason(reversed), "GAP");
}

TEST(RecorderDriven, BothEdgesAtTheCrossingCountWhole) {
  // The end crosses the first side at 15 degrees from 0.06 m, 0.22 m from the corner, between the points at 0.15 and
  // 0.3 m. Points by hand: with the one at 0.15 m the ring has no body, the one at 0 m alone is cut off.
  for (const int by_hand : {1, 2}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    recorder.OnAction("recording.auto_points:off");
    recorder.OnPose(0, 0, 0, 0.02f, true);
    for (int s = 0; s < by_hand; s++) {
      recorder.OnAction("recording.point");
      recorder.OnPose(0.15 * s, 0, 0, 0.02f, true);
    }
    ASSERT_EQ(recorder.current().size(), static_cast<size_t>(by_hand));
    recorder.OnAction("recording.auto_points:on");
    recorder.OnPose(0.15, 0, 0, 0.02f, true);
    LapCrossingAt(recorder, 15, 0.06, 0.5, [](int) {}, 0.3);
    EXPECT_EQ(DrivenReason(recorder), by_hand == 1 ? "" : "MANUAL_POINT");
  }
  // An edge of 0.35 m into the crossing: the piece past the crossing is short, the edge is not.
  AreaRecorder gap = Writable();
  gap.OnAction("recording.ring_start");
  gap.OnPose(0, 0, 0, 0.02f, true);
  LapCrossingAt(gap, 15, 0.06, 0.5, [](int) {}, 0.35);
  EXPECT_EQ(DrivenReason(gap), "GAP");
}

TEST(RecorderDriven, ACrossingOnAPointOfTheEndTurnsByItsAngle) {
  // At 63 degrees the second point past the corner lies 0.1 micrometres before the first side, so the ring ends on it:
  // the closing turn is the angle of the crossing all the same.
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  LapCrossingAt(recorder, 63, (0.22 + 1e-7) * std::sin(63 * M_PI / 180), 0.2, [](int) {});
  ASSERT_EQ(recorder.OnAction("recording.ring_stop"), AreaRecorder::Result::kDone);
  ASSERT_NEAR(recorder.outline()->back().y, 0, 1e-6);
  EXPECT_EQ(DrivenReason(recorder), "CLOSING");
}

TEST(RecorderDriven, PointsSetWhileTheWheelsWereLostDoNotJoin) {
  // As above the point at 0.66 m is the first one cut off, and the last of the track the ring is judged by. The loss
  // shows only after the next point, at 0.77 m, is due: it counts for every point since the last travel.
  for (const int last_travel : {5, 7}) {
    AreaRecorder recorder = Writable();
    recorder.OnAction("recording.ring_start");
    LapCrossingAt(recorder, 15, 0.15, 0.5, [&](int k) {
      if (k <= last_travel) recorder.OnWheelTravel(0.11, kTick);
      if (k == 8) recorder.OnWheelsLost();
    });
    EXPECT_EQ(DrivenReason(recorder), last_travel < 6 ? "INTERRUPTED" : "") << last_travel;
  }
}

TEST(RecorderDriven, LostWheelsLeaveReversingByThePoseAsItIs) {
  AreaRecorder recorder = Writable();
  recorder.OnAction("recording.ring_start");
  Drive(recorder, {{0, 0}, {1, 0}});
  const size_t before = recorder.current().size();
  for (const double x : {0.94, 0.88, 0.82, 0.76, 0.7}) {
    recorder.OnPose(x, 0, 0, 0.02f, true);
    recorder.OnWheelsLost();
  }
  // The points ahead of the mower are taken back and none comes on the way.
  EXPECT_LT(recorder.current().size(), before);
  EXPECT_LT(recorder.current().back().x, 0.75);
}

TEST(LogicRecording, TheWheelsTellTheDrivenTrack) {
  // Wheel travel with every pose; none; none for 0.6 s halfway; 5 cm back halfway while the pose stands; one value
  // that is no number halfway.
  const std::vector<std::string> expected = {"", "INTERRUPTED", "INTERRUPTED", "", "INTERRUPTED"};
  for (size_t c = 0; c < expected.size(); c++) {
    TestCore core{LogicConfig{}};
    core.OnHardwareStatus(Healthy());
    core.OnMapStatus(MapDatum::kMatch, "");
    core.OnAction("recording.start");
    ASSERT_EQ(core.OnAction("recording.ring_start"), ActionResult::kDone);
    double now = 0;
    // Every 0.1 s as the node gives them: the wheels, the pose, the tick.
    const auto at = [&](const PoseSnapshot& pose, double vx) {
      now += 0.1;
      const bool no_number = c == 4 && now > 5 && now < 5.15;
      if (c != 1 && !(c == 2 && now > 5 && now < 5.6)) core.OnWheelOdom(no_number ? std::nan("") : vx, now);
      core.OnPose(pose);
      core.OnTick(now);
    };
    const Ring corners = Lap(3, 2);
    for (size_t i = 0; i + 1 < corners.size(); i++) {
      const Point2& a = corners[i];
      const Point2& b = corners[i + 1];
      const int steps = static_cast<int>(std::ceil(Distance(a, b) / 0.05));
      for (int s = 0; s <= steps; s++) {
        PoseSnapshot pose = At(a.x + (b.x - a.x) * s / steps, a.y + (b.y - a.y) * s / steps);
        pose.heading = std::atan2(b.y - a.y, b.x - a.x);
        at(pose, 0.5);
        if (c == 3 && i == 1 && s == 0) {
          for (int k = 0; k < 5; k++) at(pose, -0.1);
        }
      }
    }
    ASSERT_EQ(core.OnAction("recording.save:mow"), ActionResult::kDone);
    const auto edit = core.TakeMapEdit();
    ASSERT_TRUE(edit);
    EXPECT_EQ(edit->outline_driven_reason, expected[c]) << c;
  }
}

TEST(LogicRecording, AFailedFollowOfTheBodyIsAnEvent) {
  TestCore core{LogicConfig{}};
  core.TakeEvents();
  core.RecordedBodyKept(2, "STORAGE", "Cannot store the map: disk full");
  core.RecordedBodyKept(-1, "NO_ANSWER", "No answer from mowbite_map");
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].type, "RECORDED_BODY_KEPT");
  EXPECT_EQ(events[0].details["areas"], 2);
  EXPECT_EQ(events[0].details["reason"], "SAVE_FAILED");
  EXPECT_EQ(events[0].details["code"], "STORAGE");
  EXPECT_EQ(events[0].details["severity"], "warning");
  EXPECT_EQ(events[0].details["resume"], "user");
  EXPECT_NE(events[0].details["message"].get<std::string>().find("keep the old body"), std::string::npos);
  EXPECT_FALSE(events[1].details.contains("areas"));
  EXPECT_EQ(events[1].details["code"], "NO_ANSWER");
}
