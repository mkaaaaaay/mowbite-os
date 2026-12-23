#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "logic_test_core.h"
#include "mowbite_logic/logic_core.h"

using namespace mowbite_logic;

namespace {

// A lawn of 10 x 6 m with a tree at 4..5 x 2..3 and the station at its west edge; the body reaches 0.6 m, so the
// alignment needs 1.8 m all around the mower.
const Ring kLawn{{0.0, 0.0}, {10.0, 0.0}, {10.0, 6.0}, {0.0, 6.0}};
const Ring kTree{{4.0, 2.0}, {5.0, 2.0}, {5.0, 3.0}, {4.0, 3.0}};
const DockPose kDock{0.5, 3.0, M_PI};

HardwareSnapshot Healthy() {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  return hw;
}

PoseSnapshot PoseAt(double x, double y, bool valid = false, float accuracy = 0.02f) {
  PoseSnapshot pose;
  pose.x = x;
  pose.y = y;
  pose.position_accuracy = accuracy;
  pose.position_accuracy_at_heading = accuracy;
  pose.orientation_accuracy = valid ? 0.01f : 999.0f;
  pose.orientation_valid = valid;
  return pose;
}

// IDLE on the lawn at (7.5, 3), RTK fixed, without a heading.
TestCore Ready(PoseSnapshot pose = PoseAt(7.5, 3.0)) {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  TestCore core{config};
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnHardwareStatus(Healthy());
  core.OnCapabilities(true);
  core.SetTurningRadius(0.6);
  core.OnPose(pose);
  core.OnMowMap({{"lawn", "Lawn", true}}, Reason());
  core.OnMapDock(kDock);
  core.OnDrivableAreas({kLawn}, {kTree});
  core.TakeEvents();
  core.TakeNotices();
  core.TakeActionsChanged();
  return core;
}

const Event* Find(const std::vector<Event>& events, const std::string& type) {
  for (const auto& event : events) {
    if (event.type == type) return &event;
  }
  return nullptr;
}

const json kParams = {{"client", "app"}};

// A thing in the stop zone ahead of the nose, as mowbite_obstacles reports it.
ObstacleSample InTheWay(const char* kind, bool in_view) {
  return {true, {{1, kind, true, in_view, 0.5, 2, 8.6, 3.0, 0.2, 0.05}}};
}

bool Aligning(const TestCore& core) {
  return core.RobotState().sub_state == "ALIGNING";
}

const std::vector<Reason> kNoHeading = {Reason("NO_HEADING", "The heading is not aligned yet"),
                                        Reason("NO_ROOM", "No room for a calibration drive here")};

}  // namespace

TEST(Align, DockingWithoutAHeadingDrivesStraightAheadFirstAndThenGoesHome) {
  TestCore core = Ready();
  const CommandOutcome out = core.Command("docking.start", kParams);
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_EQ(out.result["sub_state"], "ALIGNING");
  EXPECT_TRUE(Aligning(core));
  EXPECT_EQ(core.RobotState().sub_state, "ALIGNING");
  auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "STATE"));
  EXPECT_EQ(Find(events, "STATE")->details["sub_state"], "ALIGNING");
  EXPECT_FALSE(Find(events, "DRIVE_REFUSED"));
  EXPECT_FALSE(core.TickAlign(10.0));
  core.OnPose(PoseAt(7.8, 3.0));
  EXPECT_FALSE(core.TickAlign(11.5));
  core.OnPose(PoseAt(8.0, 3.0, true));
  EXPECT_TRUE(core.TickAlign(12.5));
  EXPECT_FALSE(Aligning(core));
  EXPECT_TRUE(core.TakeStopRequest());
  const auto aligned = core.TakeAligned();
  ASSERT_EQ(aligned.size(), 1u);
  EXPECT_EQ(aligned[0].command, "docking.start");
  EXPECT_EQ(aligned[0].params, kParams);
  // The node sends it again: now it goes home.
  EXPECT_TRUE(core.Command(aligned[0].command, aligned[0].params).accepted);
  EXPECT_TRUE(Find(core.TakeEvents(), "DOCKING"));
}

TEST(Align, NoHeadingAfterItsDistanceOrTimeRefusesTheCommandWithFailed) {
  for (const bool by_time : {false, true}) {
    TestCore core = Ready();
    ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
    core.TakeEvents();
    EXPECT_FALSE(core.TickAlign(0.0));
    if (by_time) {
      EXPECT_FALSE(core.TickAlign(kAlignMaxMove - kAlignTimeReserve - 0.1));
      EXPECT_TRUE(core.TickAlign(kAlignMaxMove - kAlignTimeReserve));
    } else {
      core.OnPose(PoseAt(7.5 + kAlignDistance, 3.0));
      EXPECT_TRUE(core.TickAlign(3.0));
    }
    EXPECT_FALSE(Aligning(core));
    EXPECT_TRUE(core.TakeStopRequest());
    EXPECT_TRUE(core.TakeAligned().empty());
    const auto refused_events = core.TakeEvents();
    const Event* refused = Find(refused_events, "DRIVE_REFUSED");
    ASSERT_TRUE(refused) << by_time;
    EXPECT_EQ(refused->details["reason"], "NO_HEADING");
    EXPECT_EQ(refused->details["align"], "FAILED");
  }
}

TEST(Align, UnderWayAFewFixesMayGoMissingButNeverRtkFixed) {
  for (const bool rtk_float : {false, true}) {
    TestCore core = Ready();
    ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
    core.TakeEvents();
    EXPECT_FALSE(core.TickAlign(0.0));
    PoseSnapshot pose = PoseAt(7.7, 3.0, false, 0.49f);
    core.OnPose(pose);
    EXPECT_FALSE(core.TickAlign(1.0));
    pose.rtk_float = rtk_float;
    pose.position_accuracy = rtk_float ? 0.06f : 0.51f;
    core.OnPose(pose);
    EXPECT_TRUE(core.TickAlign(1.1));
    EXPECT_FALSE(Aligning(core));
    EXPECT_TRUE(core.TakeStopRequest());
    EXPECT_TRUE(core.TakeAligned().empty());
    const auto refused_events = core.TakeEvents();
    const Event* refused = Find(refused_events, "DRIVE_REFUSED");
    ASSERT_TRUE(refused) << rtk_float;
    EXPECT_EQ(refused->details["align"], "ACCURACY");
  }
}

// The circle was checked on the map before.
TEST(Align, ANewMapUnderWayEndsItWithFailed) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
  core.TakeEvents();
  EXPECT_FALSE(core.TickAlign(0.0));
  core.OnDrivableAreas({kLawn}, {});
  EXPECT_TRUE(core.TickAlign(0.1));
  EXPECT_FALSE(Aligning(core));
  EXPECT_TRUE(core.TakeStopRequest());
  EXPECT_TRUE(core.TakeAligned().empty());
  const auto events = core.TakeEvents();
  const Event* refused = Find(events, "DRIVE_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["align"], "FAILED");
  // A map from before the next start does not end that.
  ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
  EXPECT_FALSE(core.TickAlign(1.0));
  EXPECT_TRUE(Aligning(core));
}

TEST(Align, AnAntennaBehindTheAxleNeedsMoreRoom) {
  TestCore core = Ready(PoseAt(8.15, 3.0));
  EXPECT_TRUE(core.Command("docking.start", kParams).accepted);
  core = Ready(PoseAt(8.15, 3.0));
  core.SetAlignBeyond(0.156);
  const auto refused = core.Command("docking.start", kParams);
  ASSERT_FALSE(refused.accepted);
  EXPECT_EQ(refused.data["align"], "ROOM");
  EXPECT_NEAR(refused.data["needed"].get<double>(), 1.956, 1e-9);
}

TEST(Align, RefusedWithWhyAndWhatToDoWhereItCannotAlign) {
  struct Case {
    PoseSnapshot pose;
    const char* align;
  };
  const Case cases[] = {{PoseAt(8.5, 3.0), "ROOM"}, {PoseAt(6.5, 2.5), "ROOM"}, {PoseAt(7.5, 3.0, false, 0.05f),
                                                                                  "ACCURACY"}};
  for (const auto& c : cases) {
    TestCore core = Ready(c.pose);
    const CommandOutcome out = core.Command("docking.start", kParams);
    EXPECT_FALSE(out.accepted);
    EXPECT_EQ(out.why.code, "NO_HEADING");
    EXPECT_EQ(out.why.fields["align"], c.align);
    EXPECT_NE(out.why.message.find("1 to 2 m straight ahead by hand"), std::string::npos) << out.why.message;
    EXPECT_FALSE(Aligning(core));
    const auto refused_events = core.TakeEvents();
    const Event* refused = Find(refused_events, "DRIVE_REFUSED");
    ASSERT_TRUE(refused) << c.align;
    EXPECT_EQ(refused->details["align"], c.align);
  }
  TestCore unknown = Ready();
  unknown.SetTurningRadius(0);
  EXPECT_EQ(unknown.Command("docking.start", kParams).why.fields["align"], "BODY");
  // Mowing says so the same way.
  TestCore mowing = Ready(PoseAt(8.5, 3.0));
  const CommandOutcome out = mowing.Command("mowing.start", kParams);
  EXPECT_EQ(out.why.fields["align"], "ROOM");
  const auto refused_events = mowing.TakeEvents();
  const Event* refused = Find(refused_events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "NO_HEADING");
}

// Without a heading the mower never gets off an inactive area: it aligns there, beside the lawn too.
TEST(Align, AlignsOnTheInactiveAreaItStandsOn) {
  const Ring beside{{10.0, 0.0}, {16.0, 0.0}, {16.0, 6.0}, {10.0, 6.0}};
  TestCore off = Ready(PoseAt(8.5, 3.0));
  off.OnInactiveAreas({beside});
  EXPECT_EQ(off.Command("mowing.start", kParams).why.fields["align"], "ROOM");
  TestCore on = Ready(PoseAt(13.0, 3.0));
  EXPECT_EQ(on.Command("mowing.start", kParams).why.fields["align"], "ROOM");
  on.OnInactiveAreas({beside});
  EXPECT_TRUE(on.Command("mowing.start", kParams).accepted);
  EXPECT_TRUE(Aligning(on));
}

TEST(Align, AnotherReasonGoesBeforeTheHeading) {
  TestCore core = Ready();
  core.OnMowMap({}, Reason());
  const CommandOutcome out = core.Command("mowing.start", kParams);
  EXPECT_FALSE(out.accepted);
  EXPECT_EQ(out.why.code, "NO_MOWING_AREA");
  EXPECT_FALSE(Aligning(core));
  TestCore planner = Ready();
  const CommandOutcome missing =
      planner.Command("docking.start", kParams, Reason("PLANNER_MISSING", "The planner is not running"));
  EXPECT_EQ(missing.why.code, "PLANNER_MISSING");
  EXPECT_FALSE(Aligning(planner));
}

TEST(Align, MowingStartStaysEnabledWithoutAHeading) {
  TestCore core = Ready();
  for (const auto& action : core.Actions()) {
    if (action.id == "mowing.start") {
      EXPECT_TRUE(action.enabled);
      EXPECT_EQ(action.reason, "NO_HEADING");
    }
  }
}

TEST(Align, MowingStartWithoutAHeadingShowsAnotherReasonAgainstIt) {
  TestCore core = Ready();
  core.OnMowMap({{"bed", "", false}}, Reason());
  for (const auto& action : core.Actions()) {
    if (action.id == "mowing.start") {
      EXPECT_FALSE(action.enabled);
      EXPECT_EQ(action.reason, "NO_MOWING_AREA");
    }
  }
}

TEST(Align, AnEmergencyEndsItAndAnAbortStopsItWithoutARefusal) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
  core.TakeEvents();
  HardwareSnapshot hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = kEmergencyStop;
  core.OnHardwareStatus(hw);
  EXPECT_FALSE(Aligning(core));
  const auto refused_events = core.TakeEvents();
  const Event* refused = Find(refused_events, "DRIVE_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "EMERGENCY");

  TestCore stopped = Ready();
  ASSERT_TRUE(stopped.Command("mowing.start", kParams).accepted);
  stopped.TakeEvents();
  EXPECT_TRUE(stopped.Command("mowing.abort", kParams).accepted);
  EXPECT_FALSE(Aligning(stopped));
  EXPECT_TRUE(stopped.TakeStopRequest());
  const auto events = stopped.TakeEvents();
  EXPECT_FALSE(Find(events, "MOWING_REFUSED"));
  EXPECT_FALSE(stopped.TickAlign(1.0));
  EXPECT_TRUE(stopped.TakeAligned().empty());
}

TEST(Align, CalibrationAlignsFirstWhenOnlyTheHeadingAndTheRoomAreMissing) {
  TestCore core = Ready();
  const std::vector<Reason> heading = {Reason("NO_HEADING", "The heading is not aligned yet"),
                                       Reason("NO_ROOM", "No room for a calibration drive here")};
  CommandOutcome out = core.CalibrationStart(heading, "app", 1.0);
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_TRUE(Aligning(core));
  core.OnPose(PoseAt(7.7, 3.0, true));
  EXPECT_TRUE(core.TickAlign(2.0));
  const auto aligned = core.TakeAligned();
  ASSERT_EQ(aligned.size(), 1u);
  EXPECT_EQ(aligned[0].command, "calibration.start");
  EXPECT_EQ(aligned[0].params["client"], "app");
  // The calibration program stops it like a calibration drive.
  TestCore aborted = Ready();
  ASSERT_TRUE(aborted.CalibrationStart(heading, "app", 1.0).accepted);
  EXPECT_TRUE(aborted.AbortCalibration(Reason("STOPPED", "Stopped by calibration.abort")));
  EXPECT_FALSE(Aligning(aborted));
  // Another reason first.
  TestCore low = Ready();
  out = low.CalibrationStart({heading[0], Reason("BATTERY_LOW", "Battery 10 %")}, "app", 1.0);
  EXPECT_FALSE(out.accepted);
  EXPECT_EQ(out.why.code, "BATTERY_LOW");
  EXPECT_FALSE(Aligning(low));
}

TEST(Align, AThingInViewThatHoldsTheMowerRefusesTheAlignment) {
  // The alignment drives forwards: an object counts as a person does.
  for (const char* kind : {"PERSON", "OBJECT"}) {
    for (const char* command : {"mowing.start", "docking.start"}) {
      TestCore core = Ready();
      core.SetObstacleMode(2, 2);
      core.OnObstacleStatus(InTheWay(kind, true), 0);
      core.TakeEvents();
      const CommandOutcome out = core.Command(command, kParams);
      EXPECT_FALSE(out.accepted) << command;
      EXPECT_EQ(out.why.code, "OBSTACLE") << command;
      EXPECT_EQ(out.why.fields.value("kind", ""), kind) << command;
      EXPECT_FALSE(Aligning(core)) << command;
      const auto events = core.TakeEvents();
      const Event* refused =
          Find(events, std::string(command) == "mowing.start" ? "MOWING_REFUSED" : "DRIVE_REFUSED");
      ASSERT_TRUE(refused) << command;
      EXPECT_EQ(refused->details["reason"], "OBSTACLE");
    }
    TestCore core = Ready();
    core.SetObstacleMode(2, 2);
    core.OnObstacleStatus(InTheWay(kind, true), 0);
    core.TakeEvents();
    const CommandOutcome out = core.CalibrationStart(kNoHeading, "app", 1.0);
    EXPECT_FALSE(out.accepted);
    EXPECT_EQ(out.why.code, "OBSTACLE");
    EXPECT_FALSE(Aligning(core));
    const auto events = core.TakeEvents();
    const Event* refused = Find(events, "CALIBRATION_REFUSED");
    ASSERT_TRUE(refused);
    EXPECT_EQ(refused->details["reason"], "OBSTACLE");
  }
  // obstacle_mode show holds nothing.
  TestCore shown = Ready();
  shown.SetObstacleMode(1, 2);
  shown.OnObstacleStatus(InTheWay("PERSON", true), 0);
  EXPECT_TRUE(shown.Command("mowing.start", kParams).accepted);
  EXPECT_TRUE(Aligning(shown));
}

TEST(Align, AStaleStatusWithAThingInTheWayRefusesTheAlignment) {
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  core.OnObstacleStatus(InTheWay("PERSON", false), 0);
  core.OnTick(5.0);
  const CommandOutcome out = core.Command("mowing.start", kParams);
  EXPECT_FALSE(out.accepted);
  EXPECT_EQ(out.why.code, "OBSTACLE");
  EXPECT_FALSE(Aligning(core));
}

TEST(Align, LetsGoWhatLiesOutOfViewAndEndsOnceItIsSeenAgain) {
  for (const char* command : {"mowing.start", "docking.start", "calibration.start"}) {
    const bool calibration = std::string(command) == "calibration.start";
    TestCore core = Ready();
    core.SetObstacleMode(2, 2);
    core.OnObstacleStatus(InTheWay("PERSON", false), 0);
    const CommandOutcome out =
        calibration ? core.CalibrationStart(kNoHeading, "app", 0.1) : core.Command(command, kParams);
    ASSERT_TRUE(out.accepted) << command << " " << out.why.message;
    ASSERT_TRUE(Aligning(core)) << command;
    core.TakeEvents();
    core.OnObstacleStatus(InTheWay("PERSON", false), 0.2);
    EXPECT_FALSE(core.TickAlign(0.2)) << command;
    // A sensor sees it again: the mower stands.
    core.OnObstacleStatus(InTheWay("PERSON", true), 0.3);
    EXPECT_TRUE(core.TickAlign(0.3)) << command;
    EXPECT_FALSE(Aligning(core)) << command;
    EXPECT_TRUE(core.TakeStopRequest()) << command;
    EXPECT_TRUE(core.TakeAligned().empty()) << command;
    const auto events = core.TakeEvents();
    const Event* refused = Find(events, calibration ? "CALIBRATION_REFUSED"
                                        : std::string(command) == "mowing.start" ? "MOWING_REFUSED" : "DRIVE_REFUSED");
    ASSERT_TRUE(refused) << command;
    EXPECT_EQ(refused->details["reason"], "OBSTACLE") << command;
    EXPECT_EQ(refused->details.value("kind", ""), "PERSON") << command;
  }
}

// obstacles/local_status: what stands ahead while the heading is not known.
TEST(Align, AThingTheSensorsSeeWithoutAHeadingRefusesTheAlignment) {
  for (const char* kind : {"PERSON", "OBJECT"}) {
    TestCore core = Ready();
    core.SetObstacleMode(2, 2);
    core.OnLocalObstacles(InTheWay(kind, true), 0);
    core.TakeEvents();
    const CommandOutcome out = core.Command("mowing.start", kParams);
    EXPECT_FALSE(out.accepted);
    EXPECT_EQ(out.why.code, "OBSTACLE");
    EXPECT_EQ(out.why.fields.value("kind", ""), kind);
    EXPECT_FALSE(Aligning(core));
    // Gone, the next command goes.
    core.OnLocalObstacles({true, {}}, 0.1);
    EXPECT_TRUE(core.Command("mowing.start", kParams).accepted);
    EXPECT_TRUE(Aligning(core));
  }
  // obstacle_mode show holds nothing.
  TestCore shown = Ready();
  shown.SetObstacleMode(1, 2);
  shown.OnLocalObstacles(InTheWay("PERSON", true), 0);
  EXPECT_TRUE(shown.Command("mowing.start", kParams).accepted);
}

// Seen, then dark: once the tracker counts it as in view no more the command goes, until a sensor sees it again.
TEST(Align, WhatWasSeenBeforeTheDarkBarsTheStartOnlyWhileItCountsAsInView) {
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  core.OnLocalObstacles(InTheWay("PERSON", true), 0);
  ObstacleSample dark = InTheWay("PERSON", true);
  dark.sight = false;
  core.OnLocalObstacles(dark, 0.5);
  EXPECT_EQ(core.Command("mowing.start", kParams).why.code, "OBSTACLE");
  dark.tracks[0].in_view = false;
  core.OnLocalObstacles(dark, 1.0);
  ASSERT_TRUE(core.Command("mowing.start", kParams).accepted);
  double t = 1.1;
  for (; t < 1.2 + kAlignSightWait; t += 0.1) {
    core.OnLocalObstacles(dark, t);
    ASSERT_FALSE(core.TickAlign(t)) << t;
  }
  EXPECT_TRUE(core.AlignDriving());
  core.OnLocalObstacles(InTheWay("PERSON", true), t);
  EXPECT_TRUE(core.TickAlign(t));
  EXPECT_FALSE(core.AlignDriving());
}

TEST(Align, AThingThatComesAheadWithoutAHeadingEndsTheDrive) {
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  double t = 0.0;
  for (; t < 1.05; t += 0.1) core.OnLocalObstacles({true, {}}, t);
  ASSERT_TRUE(core.Command("mowing.start", kParams).accepted);
  EXPECT_FALSE(core.TickAlign(t));
  EXPECT_TRUE(core.AlignDriving());
  core.TakeEvents();
  core.OnLocalObstacles(InTheWay("PERSON", true), t + 0.1);
  EXPECT_TRUE(core.TickAlign(t + 0.1));
  EXPECT_FALSE(Aligning(core));
  EXPECT_FALSE(core.AlignDriving());
  EXPECT_TRUE(core.TakeStopRequest());
  EXPECT_TRUE(core.TakeAligned().empty());
  const auto events = core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "OBSTACLE");
  EXPECT_EQ(refused->details.value("kind", ""), "PERSON");
}

TEST(Align, StandsUntilTheSensorsAheadHaveLookedAndGoesWithoutThemAtLast) {
  // Sight that comes after the command: the drive begins once it has lasted.
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  ASSERT_TRUE(core.Command("mowing.start", kParams).accepted);
  for (int i = 0; i < 20; ++i) {
    core.OnLocalObstacles({false, {}}, 0.1 * i);
    EXPECT_FALSE(core.TickAlign(0.1 * i));
    ASSERT_FALSE(core.AlignDriving()) << i;
  }
  for (int i = 0; i < 10; ++i) {
    core.OnLocalObstacles({true, {}}, 2.0 + 0.1 * i);
    EXPECT_FALSE(core.TickAlign(2.0 + 0.1 * i));
    ASSERT_FALSE(core.AlignDriving()) << i;
  }
  core.OnLocalObstacles({true, {}}, 3.01);
  EXPECT_FALSE(core.TickAlign(3.01));
  EXPECT_TRUE(core.AlignDriving());
  // The time of the drive counts from there, as S2 counts it.
  EXPECT_FALSE(core.TickAlign(3.0 + kAlignMaxMove - kAlignTimeReserve));
  EXPECT_TRUE(core.TickAlign(3.02 + kAlignMaxMove - kAlignTimeReserve));

  // Dark, or no status at all: it goes as mowing does.
  for (const bool status : {true, false}) {
    TestCore dark = Ready();
    dark.SetObstacleMode(2, 2);
    ASSERT_TRUE(dark.Command("mowing.start", kParams).accepted);
    dark.TakeNotices();
    for (double t = 0.0; t < kAlignSightWait - 0.05; t += 0.1) {
      if (status) dark.OnLocalObstacles({false, {}}, t);
      EXPECT_FALSE(dark.TickAlign(t));
      ASSERT_FALSE(dark.AlignDriving()) << t;
    }
    EXPECT_FALSE(dark.TickAlign(kAlignSightWait));
    EXPECT_TRUE(dark.AlignDriving());
    EXPECT_EQ(dark.TakeNotices().size(), 1u);
  }

  // Without obstacle_mode stop nothing is waited for.
  TestCore off = Ready();
  off.SetObstacleMode(1, 2);
  ASSERT_TRUE(off.Command("mowing.start", kParams).accepted);
  EXPECT_FALSE(off.TickAlign(0.0));
  EXPECT_TRUE(off.AlignDriving());
}

TEST(Align, WhatStoodAheadWithoutAHeadingEndsWithIt) {
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  core.OnLocalObstacles(InTheWay("PERSON", true), 0);
  core.OnPose(PoseAt(7.5, 3.0, true));
  // It holds no mowing, and nothing once the heading is lost again and no status has come yet.
  EXPECT_TRUE(core.GateGo());
  core.OnTick(20.0);
  core.OnPose(PoseAt(7.5, 3.0));
  EXPECT_TRUE(core.Command("mowing.start", kParams).accepted);
  EXPECT_TRUE(Aligning(core));
}

TEST(Align, TheHeadingThatCameGoesBeforeAThingInTheWay) {
  // The command that waited weighs the hold itself.
  TestCore core = Ready();
  core.SetObstacleMode(2, 2);
  ASSERT_TRUE(core.Command("docking.start", kParams).accepted);
  core.OnObstacleStatus(InTheWay("PERSON", true), 0.1);
  core.OnPose(PoseAt(7.8, 3.0, true));
  EXPECT_TRUE(core.TickAlign(0.2));
  EXPECT_EQ(core.TakeAligned().size(), 1u);
}
