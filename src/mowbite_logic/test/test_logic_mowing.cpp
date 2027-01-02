#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/logic_core.h"
#include "logic_test_core.h"

using namespace mowbite_logic;

namespace {

const std::string kStart = "mowing.start";

HardwareSnapshot Healthy() {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  hw.blade.ok = true;
  hw.left.ok = true;
  hw.right.ok = true;
  return hw;
}

PoseSnapshot PoseAt(double x, double y, float accuracy = 0.02f) {
  PoseSnapshot pose;
  pose.x = x;
  pose.y = y;
  pose.position_accuracy = accuracy;
  pose.orientation_accuracy = 0.01f;
  pose.orientation_valid = true;
  return pose;
}

std::vector<JobArea> Garden() {
  return {{"front", "Front", true}, {"bed", "Bed", false}, {"back", "Back", true}};
}

// A path along y = 2 from x0, 5 poses 0.5 m apart: a transit pose, then lane.
JobPath Lane(double x0) {
  JobPath path;
  for (int i = 0; i < 5; ++i) {
    JobPose pose;
    pose.x = x0 + 0.5 * i;
    pose.y = 2;
    pose.kind = i == 0 ? kSegmentTransit : kSegmentLane;
    path.poses.push_back(pose);
  }
  return path;
}

// blade: what the driver said of its blade, nothing without a value.
TestCore Ready(LogicConfig config = LogicConfig{}, std::optional<bool> blade = true) {
  TestCore core{config};
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnHardwareStatus(Healthy());
  core.OnCapabilities(true);
  if (blade) core.OnBladeAllowed(*blade);
  core.OnPose(PoseAt(1, 2));
  core.OnMowMap(Garden(), Reason());
  core.TakeEvents();
  core.TakeActionsChanged();
  return core;
}

bool Enabled(const TestCore& core, const std::string& id) {
  for (const auto& action : core.Actions()) {
    if (action.id == id) return action.enabled;
  }
  ADD_FAILURE() << "missing action " << id;
  return false;
}

std::vector<std::string> Types(const std::vector<Event>& events) {
  std::vector<std::string> types;
  for (const auto& e : events) types.push_back(e.type);
  return types;
}

const Event* Find(const std::vector<Event>& events, const std::string& type) {
  auto it = std::find_if(events.begin(), events.end(), [&](const Event& e) { return e.type == type; });
  return it == events.end() ? nullptr : &*it;
}

// Started, the first area planned with two lanes from the pose on.
TestCore Following(LogicConfig config = LogicConfig{}) {
  TestCore core = Ready(config);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  const JobStep step = core.NextJobStep(0);
  EXPECT_EQ(step.kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  core.TakeDriveCancel();
  core.TakeStopRequest();
  return core;
}

}  // namespace

TEST(LogicMowing, StartRefusedWithAReasonAndAnEvent) {
  struct Case {
    const char* why;
    std::function<void(TestCore&)> spoil;
  };
  const std::vector<Case> cases = {
      {"EMERGENCY", [](TestCore& c) { auto hw = Healthy(); hw.emergency = true; c.OnHardwareStatus(hw); }},
      {"NO_SAFETY_MEASUREMENT", [](TestCore& c) { c.OnCapabilities(false); }},
      // On the contacts without a docking station in the map.
      {"NO_DOCK", [](TestCore& c) { auto hw = Healthy(); hw.dock_contact = true; c.OnHardwareStatus(hw); }},
      {"RAIN", [](TestCore& c) { auto hw = Healthy(); hw.rain = true; c.OnHardwareStatus(hw); }},
      {"BATTERY_LOW", [](TestCore& c) { auto hw = Healthy(); hw.battery_voltage = 20; c.OnHardwareStatus(hw); }},
      {"BATTERY_LOW", [](TestCore& c) { auto hw = Healthy(); hw.battery_ok = false; c.OnHardwareStatus(hw); }},
      {"NO_POSITION", [](TestCore& c) { c.OnPoseTimeout(); }},
      {"POSITION_ACCURACY", [](TestCore& c) { c.OnPose(PoseAt(1, 2, 0.5f)); }},
      {"NO_HEADING", [](TestCore& c) { auto p = PoseAt(1, 2); p.orientation_valid = false; c.OnPose(p); }},
      {"MAP_FRAME_OPEN", [](TestCore& c) { c.OnMowMap(Garden(), FrameReason({"lawn"}, "waits")); }},
      {"MAP_MISMATCH", [](TestCore& c) { c.OnMowMap(Garden(), MapReason(MapDatum::kMismatch, "map mismatch")); }},
      {"NO_MOWING_AREA", [](TestCore& c) { c.OnMowMap({{"bed", "", false}}, Reason()); }},
      {"BUSY", [](TestCore& c) { c.OnAction("recording.start"); }},
  };
  LogicConfig config;
  config.rain_mode = 1;
  for (const auto& test : cases) {
    TestCore core = Ready(config);
    EXPECT_TRUE(Enabled(core, "mowing.start"));
    test.spoil(core);
    core.TakeEvents();
    // Without a heading the start stays enabled: it aligns the mower first or tells why it cannot.
    EXPECT_EQ(Enabled(core, "mowing.start"), std::string(test.why) == "NO_HEADING") << test.why;
    EXPECT_EQ(core.OnAction(kStart), ActionResult::kRejected) << test.why;
    EXPECT_FALSE(core.Mowing());
    const auto events = core.TakeEvents();
    const Event* refused = Find(events, "MOWING_REFUSED");
    ASSERT_TRUE(refused) << test.why;
    EXPECT_EQ(refused->details["reason"], test.why);
    EXPECT_EQ(refused->details["resume"], "user") << test.why;
    EXPECT_TRUE(refused->details.contains("severity")) << test.why;
    EXPECT_FALSE(refused->details["message"].get<std::string>().empty()) << test.why;
  }
}

// rain_mode 0: the mower takes no notice of rain, at the start as well.
TEST(LogicMowing, WithRainModeOffItStartsInRain) {
  TestCore core = Ready();
  HardwareSnapshot rain = Healthy();
  rain.rain = true;
  core.OnHardwareStatus(rain);
  EXPECT_TRUE(Enabled(core, "mowing.start"));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_TRUE(core.Mowing());
}

// mow_with_blade on a mower whose driver does not let the blade turn, or has not said so yet: nothing starts.
TEST(LogicMowing, StartWithTheBladeNeedsTheDriverToAllowIt) {
  LogicConfig config;
  config.mow_with_blade = true;
  for (const std::optional<bool> told : {std::optional<bool>(false), std::optional<bool>()}) {
    TestCore core = Ready(config, told);
    EXPECT_FALSE(Enabled(core, "mowing.start"));
    EXPECT_EQ(core.OnAction(kStart), ActionResult::kRejected);
    EXPECT_FALSE(core.Mowing());
    EXPECT_EQ(core.RobotState().state, "IDLE");
    const auto events = core.TakeEvents();
    const Event* refused = Find(events, "MOWING_REFUSED");
    ASSERT_TRUE(refused);
    EXPECT_EQ(refused->details["reason"], "BLADE_NOT_RELEASED");
    EXPECT_EQ(refused->details["resume"], "user");
    EXPECT_EQ(refused->details["severity"], "warning");
    core.TakeActionsChanged();
    core.OnBladeAllowed(true);
    EXPECT_TRUE(core.TakeActionsChanged());
    EXPECT_TRUE(Enabled(core, "mowing.start"));
    EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
    EXPECT_TRUE(core.Mowing());
  }
}

// Without mow_with_blade the blade is never asked for: the mower drives its paths whatever the driver allows.
TEST(LogicMowing, StartWithoutTheBladeAsksNoDriver) {
  TestCore core = Ready(LogicConfig{}, false);
  EXPECT_TRUE(Enabled(core, "mowing.start"));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_TRUE(core.Mowing());
}

TEST(LogicMowing, StartOpensAJobAndASessionCarriedByEveryEvent) {
  TestCore core = Ready();
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_TRUE(core.Mowing());
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.RobotState().current_area, 0);
  EXPECT_FALSE(Enabled(core, "mowing.start"));
  EXPECT_FALSE(Enabled(core, "recording.start"));
  EXPECT_TRUE(Enabled(core, "mowing.pause"));
  EXPECT_FALSE(Enabled(core, "mowing.continue"));
  EXPECT_TRUE(Enabled(core, "mowing.abort"));
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "STATE");
  EXPECT_EQ(events[0].details["state"], "MOWING");
  const std::string job = events[0].details["job_id"];
  const std::string session = events[0].details["session_id"];
  EXPECT_EQ(job.size(), 32u);
  EXPECT_EQ(session.size(), 32u);
  EXPECT_NE(job, session);
  // Not for the app while mowing: a second start, recording, a drive.
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kRejected);
  EXPECT_FALSE(core.StartDrive(3, 3).empty());
  auto hw = Healthy();
  hw.blade.rpm = 2500;
  core.OnHardwareStatus(hw);
  const auto blades = core.TakeEvents();
  ASSERT_TRUE(Find(blades, "BLADES"));
  EXPECT_EQ(Find(blades, "BLADES")->details["job_id"], job);
  EXPECT_EQ(Find(blades, "BLADES")->details["session_id"], session);
}

TEST(LogicMowing, PlansEachMowableAreaFollowsItsPathsAndCompletesTheJob) {
  TestCore core = Ready();
  core.OnAction(kStart);
  const std::string job = core.TakeEvents()[0].details["job_id"];
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "front");
  auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "AREA"));
  EXPECT_EQ(Find(events, "AREA")->details["area_name"], "Front");
  // Nothing more while the plan is on its way.
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  // The first path starts at the pose: no approach.
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 0u);
  EXPECT_EQ(step.path.poses.size(), 5u);
  EXPECT_TRUE(core.FollowerActive());
  core.OnJobProgress(3);
  EXPECT_EQ(core.RobotState().current_path, 0);
  EXPECT_EQ(core.RobotState().current_path_index, 3);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_EQ(core.RobotState().current_path, 1);
  // The second path starts 4 m away: approach first, then follow.
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(step.goal.x, 5);
  core.OnPose(PoseAt(5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // On to the third area, the second one is not mowed.
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "back");
  EXPECT_EQ(core.RobotState().current_area, 2);
  core.TakeEvents();
  core.OnJobPlanned({}, "fp2");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.Mowing());
  events = core.TakeEvents();
  EXPECT_EQ(Types(events), (std::vector<std::string>{"JOB_COMPLETE", "STATE"}));
  EXPECT_EQ(events[0].details["job_id"], job);
  EXPECT_TRUE(events[0].details.contains("session_id"));
  // The finished job is gone with the session.
  EXPECT_EQ(events[1].details["state"], "IDLE");
  EXPECT_FALSE(events[1].details.contains("job_id"));
  EXPECT_FALSE(events[1].details.contains("session_id"));
  EXPECT_TRUE(core.TakeStopRequest());
  const auto saved = ParseCheckpoint(*core.TakeCheckpoint());
  ASSERT_TRUE(saved);
  EXPECT_EQ(saved->job_id, "");
  EXPECT_EQ(saved->area, 0);
  EXPECT_FALSE(Enabled(core, "mowing.reset_job"));
}

// An area taken out of the map while it is mowed: the plan goes, the mower waits for the user.
TEST(LogicMowing, AMapChangeOfTheAreaMowedPausesAndPlansAnew) {
  TestCore core = Following();
  std::vector<JobArea> areas = Garden();
  areas.erase(areas.begin());
  core.OnMowMap(areas, Reason());
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "MAP_CHANGED");
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  // The same areas again change nothing more.
  core.OnMowMap(areas, Reason());
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep next = core.NextJobStep(0);
  ASSERT_EQ(next.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(next.area_id, "back");
}

// The area mowed keeps its id but changed its shape: the plan goes as well.
TEST(LogicMowing, AnotherShapeOfTheAreaMowedPausesAndPlansAnew) {
  TestCore core = Following();
  std::vector<JobArea> areas = Garden();
  // The same shapes again change nothing.
  core.OnMowMap(areas, Reason());
  EXPECT_EQ(core.RobotState().state, "MOWING");
  for (auto& area : areas) area.shape = 7;
  core.OnMowMap(areas, Reason());
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "MAP_CHANGED");
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep next = core.NextJobStep(0);
  ASSERT_EQ(next.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(next.area_id, "front");
}

// Changed while its plan is on its way: the plan of the old shape is not taken, the area is planned anew.
TEST(LogicMowing, AnotherShapeWhileTheAreaIsPlannedDropsThePlanOnItsWay) {
  TestCore core = Ready();
  core.OnAction(kStart);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  std::vector<JobArea> areas = Garden();
  // The same shapes again: the plan still fits.
  core.OnMowMap(areas, Reason());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  for (auto& area : areas) area.shape = 7;
  core.OnMowMap(areas, Reason());
  core.OnJobPlanned({Lane(1)}, "old shape");
  EXPECT_FALSE(core.FollowerActive());
  JobStep next = core.NextJobStep(0);
  ASSERT_EQ(next.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(next.area_id, "front");
  // Not mowed any more: on to the next one.
  areas[0].mowable = false;
  core.OnMowMap(areas, Reason());
  core.OnJobPlanned({Lane(1)}, "not mowed");
  next = core.NextJobStep(0);
  ASSERT_EQ(next.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(next.area_id, "back");
  // Also in a pause.
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  for (auto& area : areas) area.shape = 8;
  core.OnMowMap(areas, Reason());
  core.OnJobPlanned({Lane(1)}, "old shape");
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
}

// A continue before the follower ended the leg the pause stopped: neither blade nor follower until it did.
TEST(LogicMowing, AQuickContinueWaitsForTheStoppedLeg) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.OnJobProgress(1);
  ASSERT_TRUE(core.BladeWanted());
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kNone);
}

TEST(LogicMowing, PauseStopsAtOnceAndContinueGoesOnFromWhereItStopped) {
  TestCore core = Following();
  core.OnJobProgress(2);
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_TRUE(core.TakeStopRequest());
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["state"], "PAUSED");
  EXPECT_EQ(events[0].details["reason"], "MANUAL");
  EXPECT_EQ(events[0].details["message"], "Paused by the app");
  EXPECT_EQ(events[0].details["severity"], "info");
  EXPECT_EQ(events[0].details["resume"], "user");
  EXPECT_FALSE(Enabled(core, "mowing.pause"));
  EXPECT_TRUE(Enabled(core, "mowing.continue"));
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kRejected);
  // The follower reports where it stopped.
  core.OnLegEnded(LegEnd::kCanceled, 3, Reason("CANCELED", ""));
  EXPECT_EQ(core.RobotState().current_path_index, 3);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  ASSERT_TRUE(core.TakeCheckpoint());
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.TakeEvents()[0].details["state"], "MOWING");
  core.OnPose(PoseAt(2.5, 2));
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 3u);
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kRejected);
}

TEST(LogicMowing, EmergencyPausesAndWaitsForContinueAfterTheReset) {
  TestCore core = Following();
  auto hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = kEmergencyLatch | kEmergencyLift;
  core.OnHardwareStatus(hw);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_FALSE(Enabled(core, "mowing.continue"));
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kRejected);
  core.OnLegEnded(LegEnd::kEmergency, 1, Reason("EMERGENCY", ""));
  core.OnHardwareStatus(Healthy());
  // Released, but it does not drive off by itself.
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(Enabled(core, "mowing.continue"));
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
}

TEST(LogicMowing, ABladeRefusedForAnEmergencyPausesAsTheEmergencyDoes) {
  LogicConfig config;
  config.mow_with_blade = true;
  // The same stop, once told by hw/status, once first by the answer of hw/blade.
  TestCore by_status = Following(config);
  TestCore by_blade = Following(config);
  by_status.OnJobProgress(1);
  by_blade.OnJobProgress(1);
  ASSERT_TRUE(by_blade.BladeWanted());
  auto hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = kEmergencyLatch | kEmergencyStop;
  by_status.OnHardwareStatus(hw);
  by_blade.OnBladeRefused("mower blocked", kEmergencyLatch | kEmergencyStop);
  EXPECT_EQ(by_blade.RobotState().state, "PAUSED");
  EXPECT_FALSE(by_blade.BladeWanted());
  EXPECT_TRUE(by_blade.TakeDriveCancel());
  const auto told_by_status = by_status.TakeEvents();
  const auto told_by_blade = by_blade.TakeEvents();
  const Event* paused = Find(told_by_blade, "STATE");
  const Event* expected = Find(told_by_status, "STATE");
  ASSERT_NE(paused, nullptr);
  ASSERT_NE(expected, nullptr);
  EXPECT_EQ(paused->details.at("reason"), "EMERGENCY");
  EXPECT_EQ(paused->details.at("message"), "Emergency: LATCH, STOP");
  for (const char* key : {"state", "reason", "message", "severity", "resume"}) {
    EXPECT_EQ(paused->details.at(key), expected->details.at(key)) << key;
  }
  // Flag and event of the emergency come with hw/status, which also refuses continue until the reset.
  EXPECT_EQ(Find(told_by_blade, "EMERGENCY"), nullptr);
  EXPECT_FALSE(by_blade.RobotState().emergency);
  by_blade.OnHardwareStatus(hw);
  EXPECT_EQ(Types(by_blade.TakeEvents()), std::vector<std::string>{"EMERGENCY"});
  EXPECT_TRUE(by_blade.RobotState().emergency);
  EXPECT_EQ(by_blade.RobotState().emergency_reason, kEmergencyLatch | kEmergencyStop);
  EXPECT_EQ(by_blade.OnAction("mowing.continue"), ActionResult::kRejected);
  by_blade.OnLegEnded(LegEnd::kEmergency, 1, Reason("EMERGENCY", ""));
  by_blade.OnHardwareStatus(Healthy());
  EXPECT_EQ(by_blade.RobotState().state, "PAUSED");
  EXPECT_EQ(by_blade.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(by_blade.RobotState().state, "MOWING");
  // Without reason bits a refusal stays a fault of its own.
  TestCore refused = Following(config);
  refused.OnJobProgress(1);
  refused.OnBladeRefused("mower on the dock", 0);
  const auto events = refused.TakeEvents();
  ASSERT_NE(Find(events, "STATE"), nullptr);
  EXPECT_EQ(Find(events, "STATE")->details.at("reason"), "BLADE_REFUSED");
  EXPECT_EQ(Find(events, "STATE")->details.at("message"), "The blade was refused: mower on the dock");
}

TEST(LogicMowing, ALiftTheBoardDidNotLatchPausesWithoutAnEmergency) {
  LogicConfig config;
  config.mow_with_blade = true;
  for (const int reason : {kEmergencyLift, kEmergencyLiftMultiple}) {
    TestCore core = Following(config);
    core.OnJobProgress(1);
    ASSERT_TRUE(core.BladeWanted());
    core.OnBladeRefused("mower blocked", reason);
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    EXPECT_FALSE(core.BladeWanted());
    const auto events = core.TakeEvents();
    const Event* paused = Find(events, "STATE");
    ASSERT_NE(paused, nullptr);
    EXPECT_EQ(paused->details.at("reason"), "LIFTED_BRIEFLY");
    EXPECT_EQ(paused->details.at("resume"), "user");
    EXPECT_FALSE(core.RobotState().emergency);
    // Nothing to release: it goes on when the user says so, not by itself.
    core.OnLegEnded(LegEnd::kEmergency, 1, Reason("EMERGENCY", ""));
    core.OnHardwareStatus(Healthy());
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
    EXPECT_EQ(core.RobotState().state, "MOWING");
  }
}

TEST(LogicMowing, AnEmergencyRightAfterTheLiftBecomesTheReasonOfThePause) {
  // The driver refuses the blade as soon as the input switches; the emergency of the board comes a moment later.
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.OnJobProgress(1);
  core.OnBladeRefused("mower blocked", kEmergencyLift);
  EXPECT_EQ(core.RobotState().pause_reason, "LIFTED_BRIEFLY");
  auto hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = kEmergencyLatch | kEmergencyLiftMultiple;
  core.OnHardwareStatus(hw);
  EXPECT_EQ(core.RobotState().pause_reason, "EMERGENCY");
  EXPECT_TRUE(core.RobotState().emergency);
}

TEST(LogicMowing, ARefusalOfABladeThatIsNotWantedChangesNothing) {
  // Without mow_with_blade the blade is never wanted, so a late answer of hw/blade does not pause.
  TestCore core = Following();
  core.OnJobProgress(1);
  ASSERT_FALSE(core.BladeWanted());
  core.OnBladeRefused("allow_blade is off", 0);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_TRUE(core.TakeEvents().empty());
}

TEST(LogicMowing, AnEmergencyCancelsADriveOnlyWhereOneRuns) {
  auto stopped = Healthy();
  stopped.emergency = true;
  stopped.emergency_reason = kEmergencyLatch | kEmergencyStop;
  TestCore idle = Ready();
  idle.TakeDriveCancel();
  idle.OnHardwareStatus(stopped);
  EXPECT_FALSE(idle.TakeDriveCancel());
  // Mowing: once when it begins, not again when it ends before the follower told the end of its leg.
  TestCore core = Following();
  core.OnHardwareStatus(stopped);
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.TakeDriveCancel());
}

TEST(LogicMowing, TheGpsPauseCarriesTheAccuracyAndTheLimit) {
  LogicConfig config;
  TestCore core = Following(config);
  core.OnPose(PoseAt(1, 2, 0.3f));
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "Position accuracy 0.30 m"));
  const auto events = core.TakeEvents();
  const Event* state = Find(events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["reason"], "POSITION_ACCURACY");
  EXPECT_NEAR(state->details["accuracy"].get<double>(), 0.3, 1e-6);
  EXPECT_NEAR(state->details["limit"].get<double>(), config.max_position_accuracy, 1e-6);
}

// The follower loses the position each time it goes on, without getting 1 m further: the second time leaves the piece
// ahead out, the third time there the user decides.
TEST(LogicMowing, GpsLostAgainAndAgainWithoutGettingOnWaitsForTheUser) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Following(config);
  core.OnPose(PoseAt(2, 2));
  double t = 100;
  for (int i = 0; i < kLostPauses - 1; i++) {
    core.OnLegEnded(LegEnd::kGps, 2, Reason("POSE_LOST", "No recent pose"));
    ASSERT_EQ(core.RobotState().pause_reason, "POSE_LOST") << i;
    core.OnTick(t);
    core.OnTick(t + 10);
    t += 20;
    ASSERT_EQ(core.RobotState().state, "MOWING") << i;
    ASSERT_NE(core.NextJobStep(t).kind, JobStep::Kind::kNone) << i;
  }
  core.OnLegEnded(LegEnd::kGps, 0, Reason("POSE_LOST", "No recent pose"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "POSITION_UNSTABLE");
  core.OnTick(t);
  core.OnTick(t + 30);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  // Going on counts anew.
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(t + 31).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(Find(core.TakeEvents(), "DRIVE_ON_START"));
  ASSERT_NE(core.NextJobStep(t + 31 + kDriveOnNotice).kind, JobStep::Kind::kNone);
  core.OnLegEnded(LegEnd::kGps, 0, Reason("POSE_LOST", "No recent pose"));
  EXPECT_EQ(core.RobotState().pause_reason, "POSE_LOST");
}

namespace {

// A lane along y from x = 1, n poses 0.25 m apart.
JobPath LongLane(double y, int n = 41) {
  JobPath path;
  for (int i = 0; i < n; ++i) {
    JobPose pose;
    pose.x = 1 + 0.25 * i;
    pose.y = y;
    pose.kind = kSegmentLane;
    path.poses.push_back(pose);
  }
  return path;
}

// Mowing two long lanes of the first area, the follower on the first one.
TestCore OnLongLanes(int n = 41) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Ready(config);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({LongLane(2, n), LongLane(3, n)}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  return core;
}

// The follower lost the position at pose index of the first lane, the mower there; then it stays good for the wait.
void LoseAt(TestCore& core, int index, double* t) {
  core.OnPose(PoseAt(1 + 0.25 * index, 2));
  core.OnJobProgress(static_cast<size_t>(index));
  core.OnTick(*t - 10);
  core.OnLegEnded(LegEnd::kGps, static_cast<size_t>(index), Reason("POSE_LOST", "No recent pose"));
  core.OnTick(*t);
  core.OnTick(*t + 10);
  *t += 20;
}

}  // namespace

TEST(LogicMowing, TheSecondLossAtAPlaceLeavesOutThePieceAheadAndDrivesOnWithTheBladeOff) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  // 0.25 m on, within 1 m of the first loss.
  core.OnPose(PoseAt(3.25, 2));
  core.OnJobProgress(9);
  core.OnLegEnded(LegEnd::kGps, 9, Reason("POSE_LOST", "No recent pose"));
  const auto events = core.TakeEvents();
  const Event* left = Find(events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_EQ(left->details["reason"], "POSITION_UNSTABLE");
  EXPECT_EQ(left->details["area_id"], "front");
  EXPECT_EQ(left->details["path"], 0);
  EXPECT_EQ(left->details["first"], 9);
  // The first pose farther than 2 m from the mower at x = 3.25.
  EXPECT_EQ(left->details["last"], 18);
  EXPECT_NEAR(left->details["left_out"].get<double>(), 2.25, 1e-9);
  EXPECT_TRUE(left->details["retry"].get<bool>());
  EXPECT_EQ(core.RobotState().pause_reason, "POSE_LOST");
  EXPECT_EQ(core.RobotState().current_path_index, 18);
  ASSERT_EQ(core.RobotState().left_out.size(), 1u);
  EXPECT_EQ(core.RobotState().retry_index, -1);
  core.OnTick(t);
  core.OnTick(t + 10);
  const JobStep on = core.NextJobStep(t + 10);
  ASSERT_EQ(on.kind, JobStep::Kind::kApproach);
  // Over the drivable areas, the blade off.
  EXPECT_TRUE(on.area_id.empty());
  EXPECT_DOUBLE_EQ(on.goal.x, 5.5);
}

TEST(LogicMowing, TheThirdLossBeforeTheMowerGotAMetreAwayWaitsForTheUser) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  // On the way to the end of the piece, 0.5 m from the first loss.
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(3.5, 2));
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kGps, 0, Reason("POSE_LOST", "No recent pose"));
  const RobotStateData state = core.RobotState();
  EXPECT_EQ(state.state, "PAUSED");
  EXPECT_EQ(state.pause_reason, "POSITION_UNSTABLE");
  const auto paused_events = core.TakeEvents();
  const Event* paused = Find(paused_events, "STATE");
  ASSERT_TRUE(paused);
  EXPECT_EQ(paused->details["times"], 2);
}

TEST(LogicMowing, ALossFartherThanAMetreAwayCountsAnew) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  // 1.5 m on: a new place.
  LoseAt(core, 14, &t);
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
  core.NextJobStep(t);
  // Good 1.25 m away from the place, then lost there again: anew as well.
  core.OnPose(PoseAt(1 + 0.25 * 19, 2));
  core.OnTick(t);
  LoseAt(core, 14, &t);
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
  core.NextJobStep(t);
  LoseAt(core, 15, &t);
  EXPECT_TRUE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
}

TEST(LogicMowing, APieceLeftOutIsMowedOnceThePlanIsDoneWhileTheStatusStaysAtItsEnd) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(5.5, 2));
  core.OnTick(t);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(40);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(1, 3));
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(11, 3));
  core.OnJobProgress(40);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.TakeEvents();
  // The plan is done: its last pose stays in the status, the piece is mowed again.
  RobotStateData state = core.RobotState();
  EXPECT_EQ(state.current_path, 1);
  EXPECT_EQ(state.current_path_index, 40);
  EXPECT_EQ(state.retry_index, 9);
  const JobStep there = core.NextJobStep(t);
  ASSERT_EQ(there.kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(there.area_id.empty());
  EXPECT_DOUBLE_EQ(there.goal.x, 3.25);
  core.OnPose(PoseAt(3.25, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const JobStep along = core.NextJobStep(t);
  ASSERT_EQ(along.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(along.start_index, 9u);
  EXPECT_EQ(along.path.poses.size(), 19u);
  core.OnJobProgress(12);
  EXPECT_EQ(core.RobotState().retry_index, 12);
  EXPECT_EQ(core.RobotState().current_path_index, 40);
  core.OnLegEnded(LegEnd::kDone, 18, Reason());
  const auto events = core.TakeEvents();
  const Event* mowed = Find(events, "PIECE_MOWED");
  ASSERT_TRUE(mowed);
  EXPECT_EQ(mowed->details["first"], 9);
  EXPECT_EQ(mowed->details["last"], 18);
  // The area is done, the next one is planned.
  EXPECT_TRUE(core.RobotState().left_out.empty());
  EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kPlan);
}

// The way to it is asked for over the drivable areas: none is a pause, also after an approach within the area.
TEST(LogicMowing, NoWayToAPieceLeftOutWaitsForTheUser) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(5.5, 2));
  core.OnTick(t);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(40);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(11, 2));
  const JobStep within = core.NextJobStep(t);
  ASSERT_EQ(within.kind, JobStep::Kind::kApproach);
  ASSERT_FALSE(within.area_id.empty());
  core.OnPose(PoseAt(1, 3));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(11, 3));
  core.OnJobProgress(40);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  const JobStep there = core.NextJobStep(t);
  ASSERT_EQ(there.kind, JobStep::Kind::kApproach);
  ASSERT_TRUE(there.area_id.empty());
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("APPROACH_FAILED", "no way"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, APieceLostAgainWhileMowedAgainStaysUnmowedAndTheJobTellsIt) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  core.NextJobStep(t);
  core.OnPose(PoseAt(5.5, 2));
  core.OnTick(t);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  core.NextJobStep(t);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(1, 3));
  core.NextJobStep(t);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(3.25, 2));
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  LoseAt(core, 10, &t);
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  LoseAt(core, 11, &t);
  const auto events = core.TakeEvents();
  const Event* left = Find(events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_FALSE(left->details["retry"].get<bool>());
  EXPECT_EQ(left->details["reason"], "POSITION_UNSTABLE");
  // On with the next area; the last one without paths ends the job with the piece in it.
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({}, "empty");
  core.NextJobStep(t);
  const auto done_events = core.TakeEvents();
  const Event* done = Find(done_events, "JOB_COMPLETE");
  ASSERT_TRUE(done);
  EXPECT_EQ(done->details["left_out_pieces"], 1);
  EXPECT_NEAR(done->details["left_out"].get<double>(), 2.25, 1e-9);
}

TEST(LogicMowing, MoreThanTenPiecesOpenInAnAreaWaitForTheUser) {
  TestCore core = OnLongLanes(200);
  double t = 100;
  int at = 4;
  for (int piece = 0; piece < kLeftOutMax; ++piece) {
    LoseAt(core, at, &t);
    core.NextJobStep(t);
    LoseAt(core, at + 1, &t);
    ASSERT_TRUE(Find(core.TakeEvents(), "PIECE_LEFT_OUT")) << piece;
    at = core.RobotState().current_path_index;
    core.OnPose(PoseAt(1 + 0.25 * at, 2));
    ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow) << piece;
  }
  LoseAt(core, at, &t);
  core.NextJobStep(t);
  core.OnPose(PoseAt(1 + 0.25 * (at + 1), 2));
  core.OnJobProgress(static_cast<size_t>(at + 1));
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kGps, static_cast<size_t>(at + 1), Reason("POSE_LOST", "No recent pose"));
  EXPECT_EQ(core.RobotState().pause_reason, "POSITION_UNSTABLE");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "PIECE_LEFT_OUT"));
  const Event* paused = Find(events, "STATE");
  ASSERT_TRUE(paused);
  EXPECT_EQ(paused->details["pieces"], kLeftOutMax);
}

TEST(LogicMowing, SkippingThePieceMowedAgainLeavesItUnmowed) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  core.NextJobStep(t);
  core.OnPose(PoseAt(5.5, 2));
  core.OnTick(t);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  core.NextJobStep(t);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(1, 3));
  core.NextJobStep(t);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  core.OnPose(PoseAt(3.25, 2));
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  EXPECT_EQ(core.OnAction("mowing.skip_path"), ActionResult::kDone);
  core.OnLegEnded(LegEnd::kCanceled, 10, Reason());
  const auto left_events = core.TakeEvents();
  const Event* left = Find(left_events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_EQ(left->details["reason"], "MANUAL");
  EXPECT_FALSE(left->details["retry"].get<bool>());
  EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kPlan);
}

TEST(LogicMowing, ADroppedJobTellsThePiecesNotYetMowedAgain) {
  TestCore core = OnLongLanes();
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  EXPECT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  core.TakeEvents();
  // Idle with the job open: reset drops it.
  if (!core.Idle()) GTEST_SKIP() << "abort goes home here";
  EXPECT_EQ(core.OnAction("mowing.reset_job"), ActionResult::kDone);
  const auto reset_events = core.TakeEvents();
  const Event* reset = Find(reset_events, "JOB_RESET");
  ASSERT_TRUE(reset);
  EXPECT_EQ(reset->details["left_out_pieces"], 1);
}

TEST(LogicMowing, AfterBadGpsItGoesOnByItselfOnceThePositionIsGoodLongEnough) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Following(config);
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "Position accuracy 0.30 m"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnPose(PoseAt(1, 2, 0.3f));
  core.OnTick(100);
  core.OnTick(120);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnPose(PoseAt(2, 2));
  core.OnTick(121);
  core.OnTick(126);
  core.OnPose(PoseAt(2, 2, 0.3f));
  core.OnTick(127);
  core.OnPose(PoseAt(2, 2));
  core.OnTick(128);
  core.OnTick(137);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnTick(138);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.NextJobStep(138).kind, JobStep::Kind::kFollow);
  // A lost pose pauses as well; continue does not skip the wait for it.
  core.OnPoseTimeout();
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kRejected);
}

namespace {

// A pause for GPS from 100 on, over by itself at 100 + stands.
void StandForGps(TestCore& core, double stands) {
  core.OnTick(99);
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "Position accuracy 0.30 m"));
  core.OnPose(PoseAt(1, 2, 0.3f));
  for (double t = 100; t < 90 + stands; t += 1) core.OnTick(t);
  core.OnPose(PoseAt(2, 2));
  core.OnTick(90 + stands);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnTick(100 + stands);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

}  // namespace

// Who came to the mower while it stood hears that it drives on, before it does.
TEST(LogicMowing, AfterALongStandItTellsBeforeItDrivesOn) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Following(config);
  StandForGps(core, 60);
  core.TakeEvents();
  EXPECT_EQ(core.NextJobStep(160).kind, JobStep::Kind::kNone);
  auto events = core.TakeEvents();
  const Event* told = Find(events, "DRIVE_ON_START");
  ASSERT_TRUE(told);
  EXPECT_EQ(told->details["seconds"], kDriveOnNotice);
  // A pause meanwhile begins it anew.
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  core.TakeEvents();
  EXPECT_EQ(core.NextJobStep(162).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(Find(core.TakeEvents(), "DRIVE_ON_START"));
  EXPECT_EQ(core.NextJobStep(164.9).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.NextJobStep(165).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(Find(core.TakeEvents(), "DRIVE_ON_START"));
  // It drove: a short stand after it is none of this.
  core.OnTick(166);
  core.OnLegEnded(LegEnd::kDone, 9, Reason());
  core.OnTick(167);
  EXPECT_NE(core.NextJobStep(167).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(Find(core.TakeEvents(), "DRIVE_ON_START"));

  TestCore brief = Following(config);
  StandForGps(brief, 58);
  EXPECT_EQ(brief.NextJobStep(158).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(Find(brief.TakeEvents(), "DRIVE_ON_START"));
}

// A leg the planner does not answer drives nothing: the stand goes on.
TEST(LogicMowing, AfterLegsThatNeverDroveItTellsBeforeItDrives) {
  for (const bool drives : {false, true}) {
    TestCore core = Ready();
    core.OnTick(0);
    ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
    ASSERT_EQ(core.NextJobStep(1).kind, JobStep::Kind::kPlan);
    core.OnJobPlanned({Lane(5), Lane(5)}, "fp");
    core.OnTick(1);
    ASSERT_EQ(core.NextJobStep(1).kind, JobStep::Kind::kApproach);
    for (int t = 2; t <= 61; ++t) {
      if (drives) core.OnPose(PoseAt(0.05 * t, 0));
      core.OnTick(t);
    }
    core.OnLegEnded(LegEnd::kFailed, 0, Reason("PLANNER_TIMEOUT", "No answer"));
    ASSERT_EQ(core.RobotState().state, "MOWING");
    core.TakeEvents();
    core.NextJobStep(62);
    EXPECT_EQ(Find(core.TakeEvents(), "DRIVE_ON_START") == nullptr, drives) << drives;
  }
}

TEST(LogicMowing, AfterAPlanThatTookLongItTellsBeforeItDrives) {
  for (const double took : {50.0, 70.0}) {
    TestCore core = Ready();
    core.OnTick(0);
    ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
    core.OnTick(1);
    ASSERT_EQ(core.NextJobStep(1).kind, JobStep::Kind::kPlan);
    core.OnTick(took);
    core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
    const bool tells = took > kLongStand;
    EXPECT_EQ(core.NextJobStep(took).kind, tells ? JobStep::Kind::kNone : JobStep::Kind::kFollow) << took;
    EXPECT_EQ(Find(core.TakeEvents(), "DRIVE_ON_START") != nullptr, tells) << took;
    if (!tells) continue;
    EXPECT_EQ(core.NextJobStep(took + kDriveOnNotice).kind, JobStep::Kind::kFollow);
  }
}

// RTK float lets a drive go on, it does not start one again: the wait asks for RTK fixed.
TEST(LogicMowing, AfterBadGpsRtkFloatDoesNotStartTheMowerAgain) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Following(config);
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "RTK float near a hard edge"));
  PoseSnapshot on_float = PoseAt(2, 2);
  on_float.rtk_float = true;
  core.OnPose(on_float);
  core.OnTick(100);
  core.OnTick(130);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnPose(PoseAt(2, 2));
  core.OnTick(131);
  core.OnTick(141);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicMowing, GpsSettingsCountAtOnceAndOnlyIdleTakesSettings) {
  TestCore core = Ready();
  EXPECT_TRUE(core.Idle());
  // The pose is at 0.02 m.
  core.SetGpsSettings(0.01, 10, 10);
  const Reason problem = core.StartProblem();
  EXPECT_EQ(problem.code, "POSITION_ACCURACY");
  EXPECT_DOUBLE_EQ(problem.fields["limit"].get<double>(), 0.01);
  EXPECT_FALSE(Enabled(core, "mowing.start"));
  core.SetGpsSettings(0.1, 10, 10);
  EXPECT_TRUE(core.StartProblem().empty());
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_FALSE(core.Idle());
  core.OnAction("mowing.pause");
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.Idle());
}

TEST(LogicMowing, GpsWaitTimeOfTheSettings) {
  TestCore core = Following();
  core.SetGpsSettings(0.1, 3, 10);
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "Position accuracy 0.30 m"));
  core.OnPose(PoseAt(2, 2));
  core.OnTick(200);
  core.OnTick(202.9);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnTick(203);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

// A contact of the station while mowing pauses for the user: the blade does not come back on its own.
TEST(LogicMowing, AContactOfTheStationPausesMowing) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.OnJobProgress(1);
  ASSERT_TRUE(core.BladeWanted());
  auto hw = Healthy();
  hw.dock_contact = true;
  core.OnHardwareStatus(hw);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "DOCK_CONTACT");
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, TheBladeOnlyOnMowSegmentsAndOnlyWhenAllowed) {
  TestCore off = Following();
  off.OnJobProgress(2);
  EXPECT_FALSE(off.BladeWanted());

  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  // Index 0 starts the transit to the lane.
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
  core.OnHardwareTimeout();
  EXPECT_FALSE(core.BladeWanted());
  core.OnHardwareStatus(Healthy());
  core.OnAction("mowing.pause");
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason("CANCELED", ""));
  core.OnAction("mowing.continue");
  // Continued, but off until the follower drives again.
  EXPECT_FALSE(core.BladeWanted());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(core.BladeWanted());
  // A refusal of hw/blade pauses; the blade is off and stays off.
  core.OnBladeRefused("allow_blade is off");
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason("CANCELED", ""));
  core.OnAction("mowing.abort");
  EXPECT_FALSE(core.BladeWanted());
  // An approach is a transit.
  TestCore approach = Ready(config);
  approach.OnAction(kStart);
  approach.NextJobStep(0);
  approach.OnJobPlanned({Lane(6)}, "fp");
  ASSERT_EQ(approach.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_FALSE(approach.BladeWanted());
  // Without a safety measurement never.
  approach.OnCapabilities(false);
  EXPECT_EQ(approach.RobotState().state, "PAUSED");
}

// Tron 1, 05.12.: off between the outline and the lanes and on again 0.4 s later, the board faulted on the blade that
// still ran down.
TEST(LogicMowing, TheBladeRunsOnFromOnePathToTheNextInTheArea) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // Between the paths.
  EXPECT_TRUE(core.BladeWanted());
  // A transit of the plan keeps it off, as the planner made it.
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
  // The area done: off while the next one is planned and approached.
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_FALSE(core.BladeWanted());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobPlanned({Lane(6)}, "fp2");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, APauseBetweenThePathsEndsTheBladeThatRanOn) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.OnJobProgress(4);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_TRUE(core.BladeWanted());
  core.OnAction("mowing.pause");
  EXPECT_FALSE(core.BladeWanted());
  core.OnAction("mowing.continue");
  EXPECT_FALSE(core.BladeWanted());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(core.BladeWanted());
}

// The blade runs on along an approach in the area; the mower stands until the planner has the way.
TEST(LogicMowing, AWayThatTakesLongStopsTheBladeUntilTheNextPath) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnWayLate();
  core.OnJobProgress(3);
  EXPECT_TRUE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(core.BladeWanted());
  core.TakeNotices();
  core.OnWayLate();
  EXPECT_FALSE(core.BladeWanted());
  core.OnWayLate();
  EXPECT_EQ(core.TakeNotices().size(), 1u);
  // Asked again after no answer at all: still without it.
  core.OnLegEnded(LegEnd::kFailed, 0, Reason("PLANNER_TIMEOUT", "no answer"));
  const JobStep step = core.NextJobStep(1);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "");
  EXPECT_FALSE(core.BladeWanted());
  core.OnPose(PoseAt(5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(2).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
}

// The planner takes long to find that there is no way with the blade on: then over the drivable areas, no pause.
TEST(LogicMowing, ALateNoWayWithinTheAreaStillGoesOverTheDrivableAreas) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(3);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "front");
  core.OnWayLate();
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_FALSE(core.BladeWanted());
  step = core.NextJobStep(1);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "");
  // None over the drivable areas either: the pause as ever.
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("APPROACH_FAILED", "no way"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, WhichCodesOfThePlannerMeanThereIsNoWay) {
  for (const bool in_area : {false, true}) {
    EXPECT_TRUE(NoWayThere("NO_WAY", in_area));
    EXPECT_TRUE(NoWayThere("START_OUTSIDE", in_area));
    EXPECT_EQ(NoWayThere("GOAL_OUTSIDE", in_area), in_area);
    EXPECT_EQ(NoWayThere("SEARCH_LIMIT", in_area), in_area);
    EXPECT_FALSE(NoWayThere("NOT_READY", in_area));
  }
}

// Off an inactive area first by an approach with the blade off, also where the next pose is near.
TEST(LogicMowing, FromAnInactiveAreaTheMowerApproachesWithTheBladeOff) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.mower_spinup_rpm = 2000;
  TestCore core = Ready(config);
  core.OnInactiveAreas({Ring{{0, 1}, {1.2, 1}, {1.2, 3}, {0, 3}}});
  EXPECT_TRUE(core.OnInactive());
  core.OnAction(kStart);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "");
  EXPECT_FALSE(core.BladeWanted());
  // Once an approach ended there the path goes on, wherever it did.
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  EXPECT_NE(core.NextJobStep(1).kind, JobStep::Kind::kApproach);
  // On its edge line the mower is beside it.
  core.OnPose(PoseAt(1.15, 2));
  EXPECT_FALSE(core.OnInactive());
}

TEST(LogicMowing, AnApproachInTheAreaKeepsTheBladeWithinItOrGoesWithoutIt) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(3);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "front");
  EXPECT_TRUE(core.BladeWanted());
  // No way within the area: over the drivable areas, the blade off, and no pause for it.
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "MOWING");
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_EQ(step.area_id, "");
  EXPECT_FALSE(core.BladeWanted());
  core.OnPose(PoseAt(5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
}

TEST(LogicMowing, WaitsForTheBladeToSpinUpOrPausesWhenItDoesNot) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.mower_spinup_rpm = 2000;
  config.mower_spinup_timeout = 10;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  core.NextJobStep(0);
  JobPath path = Lane(1);
  path.poses[0].kind = kSegmentLane;
  core.OnJobPlanned({path, path}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(core.BladeWanted());
  auto hw = Healthy();
  hw.blade.rpm = 2100;
  core.OnHardwareStatus(hw);
  EXPECT_EQ(core.NextJobStep(5).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  core.OnHardwareStatus(Healthy());
  core.TakeEvents();
  EXPECT_EQ(core.NextJobStep(20).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.NextJobStep(30).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.NextJobStep(30.5).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(Find(core.TakeEvents(), "MOW_MOTOR_SPINUP_FAILED"));
}

TEST(LogicMowing, ASpinUpEndsWhenTheMowerHasToDriveToThePathFirst) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.mower_spinup_rpm = 2000;
  config.mower_spinup_timeout = 10;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  core.NextJobStep(0);
  JobPath path = Lane(1);
  path.poses[0].kind = kSegmentLane;
  core.OnJobPlanned({path, path}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  ASSERT_TRUE(core.BladeWanted());
  // The position jumps away from the start of the path: no blade on the way back to it.
  core.OnPose(PoseAt(20, 20));
  EXPECT_EQ(core.NextJobStep(1).kind, JobStep::Kind::kApproach);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, BladesEventsFollowTheRpmTheMcuReports) {
  TestCore core = Ready();
  auto hw = Healthy();
  hw.blade.rpm = 50;
  core.OnHardwareStatus(hw);
  EXPECT_TRUE(core.TakeEvents().empty());
  hw.blade.rpm = -2400;
  core.OnHardwareStatus(hw);
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "BLADES");
  EXPECT_EQ(events[0].details["enabled"], true);
  core.OnHardwareStatus(hw);
  EXPECT_TRUE(core.TakeEvents().empty());
  hw.blade.ok = false;
  core.OnHardwareStatus(hw);
  events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["enabled"], false);
}

TEST(LogicMowing, SkipPathAndSkipAreaWaitForTheLegToEnd) {
  TestCore core = Following();
  EXPECT_EQ(core.OnAction("mowing.skip_path"), ActionResult::kDone);
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_EQ(core.RobotState().current_path, 0);
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  EXPECT_EQ(core.RobotState().current_path, 1);
  EXPECT_EQ(core.RobotState().current_path_index, 0);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  EXPECT_EQ(core.OnAction("mowing.skip_area"), ActionResult::kDone);
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason("CANCELED", ""));
  const auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "AREA_SKIPPED"));
  EXPECT_EQ(Find(events, "AREA_SKIPPED")->details["area_id"], "front");
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "back");
  // A skip while planning drops the plan on its way.
  core.OnAction("mowing.skip_area");
  core.OnJobPlanned({Lane(1)}, "late");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.Mowing());
  EXPECT_TRUE(Find(core.TakeEvents(), "JOB_COMPLETE"));
}

TEST(LogicMowing, AbortKeepsTheJobForTheNextStartAndResetJobDropsIt) {
  TestCore core = Following();
  core.OnJobProgress(2);
  EXPECT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  EXPECT_FALSE(core.Mowing());
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_TRUE(core.TakeStopRequest());
  EXPECT_EQ(core.RobotState().current_area, -1);
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["state"], "IDLE");
  const std::string job = events[0].details["job_id"];
  EXPECT_FALSE(events[0].details.contains("session_id"));
  // A late end of the leg changes nothing.
  core.OnLegEnded(LegEnd::kCanceled, 4, Reason("CANCELED", ""));
  EXPECT_TRUE(Enabled(core, "mowing.reset_job"));
  auto saved = ParseCheckpoint(*core.TakeCheckpoint());
  ASSERT_TRUE(saved);
  EXPECT_EQ(saved->job_id, job);
  EXPECT_EQ(saved->index, 2);
  // Started again: the same job in a new session, planned anew and from the same place.
  core.OnPose(PoseAt(2, 2));
  core.OnAction(kStart);
  events = core.TakeEvents();
  EXPECT_EQ(events[0].details["job_id"], job);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 2u);
  core.OnAction("mowing.abort");
  core.TakeEvents();
  EXPECT_EQ(core.OnAction("mowing.reset_job"), ActionResult::kDone);
  events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "JOB_RESET");
  EXPECT_EQ(events[0].details["job_id"], job);
  EXPECT_FALSE(Enabled(core, "mowing.reset_job"));
  EXPECT_EQ(core.OnAction("mowing.reset_job"), ActionResult::kRejected);
  saved = ParseCheckpoint(*core.TakeCheckpoint());
  EXPECT_EQ(saved->job_id, "");
  EXPECT_EQ(saved->index, 0);
  core.OnAction(kStart);
  EXPECT_NE(core.TakeEvents()[0].details["job_id"], job);
}

TEST(LogicMowing, GoesOnFromARestoredCheckpoint) {
  JobProgress saved;
  saved.job_id = "J";
  saved.area = 2;
  saved.area_id = "back";
  saved.path = 1;
  saved.index = 3;
  saved.fingerprint = "fp";
  TestCore core = Ready();
  core.RestoreJob(saved);
  EXPECT_TRUE(Enabled(core, "mowing.reset_job"));
  core.OnPose(PoseAt(2.5, 2));
  core.OnAction(kStart);
  EXPECT_EQ(core.TakeEvents()[0].details["job_id"], "J");
  const JobStep plan = core.NextJobStep(0);
  ASSERT_EQ(plan.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(plan.area_id, "back");
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 3u);
  EXPECT_EQ(core.RobotState().current_path, 1);
}

namespace {

// Started, the plan of the first area asked for and not come yet.
TestCore WaitingForThePlan() {
  TestCore core = Ready();
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  return core;
}

std::string StateOf(const TestCore& core) {
  const RobotStateData state = core.RobotState();
  return state.state + "/" + state.sub_state;
}

}  // namespace

// PLANNING only while the job waits for the plan of its area, and in MOWING only; it switches nothing.
TEST(LogicMowing, PlanningIsToldWhileTheJobWaitsForThePlanOfItsArea) {
  {
    TestCore core = WaitingForThePlan();
    EXPECT_EQ(StateOf(core), "MOWING/PLANNING");
    EXPECT_FALSE(core.BladeWanted());
    core.OnJobPlanned({Lane(1)}, "fp");
    EXPECT_EQ(StateOf(core), "MOWING/");
  }
  {
    // A pause is a change of the state; on again it still waits for the plan asked for before it.
    TestCore core = WaitingForThePlan();
    EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
    EXPECT_EQ(StateOf(core), "PAUSED/");
    EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
    EXPECT_EQ(StateOf(core), "MOWING/PLANNING");
    auto hw = Healthy();
    hw.emergency = true;
    hw.emergency_reason = kEmergencyLatch | kEmergencyLift;
    core.OnHardwareStatus(hw);
    EXPECT_EQ(StateOf(core), "PAUSED/");
  }
  {
    TestCore core = WaitingForThePlan();
    core.OnJobPlanFailed(Reason("PLANNER_TIMEOUT", "No answer from the planner in 600 s"));
    EXPECT_NE(core.RobotState().sub_state, "PLANNING");
  }
  {
    TestCore core = WaitingForThePlan();
    core.OnJobPlanFailed(Reason("PLANNING_FAILED", "no lanes fit"));
    EXPECT_EQ(StateOf(core), "PAUSED/");
  }
  {
    TestCore core = WaitingForThePlan();
    // The next area waits for its plan too, also while the answer for the skipped one is still on its way.
    EXPECT_EQ(core.OnAction("mowing.skip_area"), ActionResult::kDone);
    EXPECT_EQ(StateOf(core), "MOWING/PLANNING");
    core.OnJobPlanned({Lane(1)}, "late");
    EXPECT_EQ(StateOf(core), "MOWING/PLANNING");
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
    // No area is left after the last one.
    EXPECT_EQ(core.OnAction("mowing.skip_area"), ActionResult::kDone);
    EXPECT_EQ(StateOf(core), "MOWING/");
  }
  {
    // The areas after the only one of the job do not wait for a plan.
    TestCore core = Ready();
    ASSERT_TRUE(core.Command("mowing.start", json::parse(R"({"tasks": [{"area_id": "front"}]})")).accepted);
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
    EXPECT_EQ(StateOf(core), "MOWING/PLANNING");
    EXPECT_EQ(core.OnAction("mowing.skip_area"), ActionResult::kDone);
    EXPECT_EQ(StateOf(core), "MOWING/");
  }
  {
    TestCore core = WaitingForThePlan();
    EXPECT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
    EXPECT_FALSE(core.Mowing());
    EXPECT_NE(core.RobotState().sub_state, "PLANNING");
  }
  {
    TestCore core = Following();
    EXPECT_EQ(StateOf(core), "MOWING/");
  }
}

TEST(LogicMowing, AFailedPlanOrLegPausesUntilContinue) {
  TestCore core = Ready();
  core.OnAction(kStart);
  core.NextJobStep(0);
  core.OnJobPlanFailed(Reason("PLANNING_FAILED", "no lanes fit"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kFailed, 2, Reason("CROSS_TRACK", "Cross track 0.6 m"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().current_path_index, 2);
  EXPECT_FALSE(core.TakeDriveCancel());
  // A map that no longer fits pauses as well.
  core.OnAction("mowing.continue");
  core.OnMowMap(Garden(), MapReason(MapDatum::kMismatch, ""));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, AFollowerThatStopsAnsweringPausesWithTheBladeOff) {
  // G22: the node ends the leg itself with FOLLOWER_MISSING; the job waits for the user, the blade is off.
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.OnJobProgress(1);
  ASSERT_TRUE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kFailed, 3,
                  Reason("FOLLOWER_MISSING", "No answer from the follower for 2.1 s").With("seconds", 2.1).With("limit", 2.0));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().current_path_index, 3);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.FollowerActive());
  const auto events = core.TakeEvents();
  const Event* paused = Find(events, "STATE");
  ASSERT_TRUE(paused);
  EXPECT_EQ(paused->details["state"], "PAUSED");
  EXPECT_EQ(paused->details["reason"], "FOLLOWER_MISSING");
  EXPECT_DOUBLE_EQ(paused->details["seconds"].get<double>(), 2.1);
  EXPECT_DOUBLE_EQ(paused->details["limit"].get<double>(), 2.0);
  EXPECT_EQ(paused->details["severity"], "error");
  EXPECT_EQ(paused->details["resume"], "user");
  // Continue goes on from where it stopped.
  core.OnPose(PoseAt(2.5, 2));
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_EQ(core.RobotState().current_path_index, 3);
}

// Without a docking station in the map: BATTERY_LOW and IDLE once the highest voltage of 20 s is below empty.
TEST(LogicMowing, ALowBatteryEndsMowingAfterAWhile) {
  TestCore core = Following();
  auto hw = Healthy();
  hw.battery_voltage = 20.5f;
  core.OnHardwareStatus(hw);
  for (double t = 100; t < 120; t += 1) core.OnTick(t);
  EXPECT_TRUE(core.Mowing());
  core.OnTick(120);
  EXPECT_FALSE(core.Mowing());
  const auto events = core.TakeEvents();
  const Event* low = Find(events, "BATTERY_LOW");
  ASSERT_TRUE(low);
  EXPECT_NEAR(low->details["battery_voltage"].get<double>(), 20.5, 1e-6);
  EXPECT_DOUBLE_EQ(low->details["limit"].get<double>(), 21.0);
  EXPECT_FALSE(Find(events, "DOCKING"));
  EXPECT_TRUE(core.TakeDriveCancel());
}

TEST(LogicMowing, CheckpointsWhileFollowingInItsPeriod) {
  TestCore core = Following();
  core.TakeCheckpoint();
  core.OnJobProgress(1);
  core.OnTick(10);
  EXPECT_FALSE(core.TakeCheckpoint());
  core.OnTick(30);
  ASSERT_TRUE(core.TakeCheckpoint());
  core.OnTick(50);
  EXPECT_FALSE(core.TakeCheckpoint());
  core.OnJobProgress(2);
  core.OnTick(60);
  const auto saved = ParseCheckpoint(*core.TakeCheckpoint());
  ASSERT_TRUE(saved);
  EXPECT_EQ(saved->index, 2);
  EXPECT_EQ(saved->area_id, "front");
  EXPECT_EQ(saved->fingerprint, "fp");
}

namespace {

// n poses 0.5 m apart along x at the height y, all of one kind.
JobPath Row(double y, int n, uint8_t kind) {
  JobPath path;
  for (int i = 0; i < n; ++i) {
    JobPose pose;
    pose.x = 0.5 * i;
    pose.y = y;
    pose.kind = kind;
    path.poses.push_back(pose);
  }
  return path;
}

// A path through the given points, all of one kind.
JobPath Through(std::initializer_list<std::pair<double, double>> points, uint8_t kind) {
  JobPath path;
  for (const auto& [x, y] : points) {
    JobPose pose;
    pose.x = x;
    pose.y = y;
    pose.kind = kind;
    path.poses.push_back(pose);
  }
  return path;
}

const Reason kRefused("APPROACH_FAILED", "Transit planning failed: no way leaves the start");

// Mowing the first of the paths with the blade, skipped at its pose of the given index, where the mower stands; the
// approach to the path after it is on its way.
TestCore SkippedAt(const std::vector<JobPath>& paths, size_t index) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  const std::vector<JobPose>& poses = paths[0].poses;
  core.OnPose(PoseAt(poses[0].x, poses[0].y));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned(paths, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(core.OnAction("mowing.skip_path"), ActionResult::kDone);
  core.OnPose(PoseAt(poses[index].x, poses[index].y));
  core.OnLegEnded(LegEnd::kCanceled, index, Reason("CANCELED", ""));
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.TakeEvents();
  core.TakeNotices();
  core.TakeDriveCancel();
  core.TakeStopRequest();
  return core;
}

// An outline of 6 m skipped at its pose 2 (x = 1); the lane after it starts 4 m away.
TestCore SkippedOnTheOutline() { return SkippedAt({Row(2, 13, kSegmentPerimeter), Row(6, 5, kSegmentLane)}, 2); }

}  // namespace

TEST(LogicMowing, AfterASkipARefusedWayGoesOnAlongThePathLeftInPieces) {
  TestCore core = SkippedOnTheOutline();
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_TRUE(core.TakeEvents().empty());
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  // 2 m on from pose 2: the path handed over ends at pose 6 and is a transit all along.
  EXPECT_EQ(step.start_index, 2u);
  ASSERT_EQ(step.path.poses.size(), 7u);
  EXPECT_EQ(step.path.poses.back().x, 3.0);
  for (const JobPose& pose : step.path.poses) EXPECT_EQ(pose.kind, kSegmentTransit);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.FollowerActive());
  EXPECT_EQ(core.TakeNotices().size(), 1u);
  // The job stays at the start of the next path, whatever the follower reports.
  core.OnJobProgress(4);
  EXPECT_EQ(core.RobotState().current_path, 1);
  EXPECT_EQ(core.RobotState().current_path_index, 0);
  core.OnPose(PoseAt(3, 2));
  core.OnLegEnded(LegEnd::kDone, 6, Reason("DONE", ""));
  // Asked again from there, and still no way: the next piece.
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(step.start_index, 6u);
  EXPECT_EQ(step.path.poses.size(), 11u);
  EXPECT_FALSE(core.BladeWanted());
  core.OnPose(PoseAt(5, 2));
  core.OnLegEnded(LegEnd::kDone, 10, Reason("DONE", ""));
  // Now the planner finds the way: the lane is mowed as after any approach.
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(0, 6));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.path.poses.size(), 5u);
  EXPECT_EQ(step.path.poses[1].kind, kSegmentLane);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicMowing, AtTheEndOfThePathLeftARefusedWayPausesAsBefore) {
  TestCore core = SkippedOnTheOutline();
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  for (const size_t end : {size_t{6}, size_t{10}, size_t{12}}) {
    const JobStep step = core.NextJobStep(0);
    ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
    ASSERT_EQ(step.path.poses.size(), end + 1);
    core.OnPose(PoseAt(0.5 * static_cast<double>(end), 2));
    core.OnLegEnded(LegEnd::kDone, end, Reason("DONE", ""));
    EXPECT_EQ(core.RobotState().state, "MOWING");
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
    core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
    EXPECT_FALSE(core.BladeWanted());
  }
  // No pose of the path is left.
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "STATE"));
  EXPECT_EQ(Find(events, "STATE")->details["reason"], "APPROACH_FAILED");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  // Continued there, the way is asked for again and pauses the same way.
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, AMowerOffThePathLeftPausesOnARefusedWay) {
  TestCore core = SkippedOnTheOutline();
  core.OnPose(PoseAt(1, 2.6));
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(Find(core.TakeEvents(), "STATE")->details["reason"], "APPROACH_FAILED");
  // Put back and continued: asked again, then the path left counts.
  core.OnPose(PoseAt(1, 2.2));
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kSkippedPath);
  // Moved between the answer and the piece: the way is asked for again from there.
  TestCore moved = SkippedOnTheOutline();
  moved.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  moved.OnPose(PoseAt(1, 3));
  EXPECT_EQ(moved.NextJobStep(0).kind, JobStep::Kind::kApproach);
  moved.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(moved.RobotState().state, "PAUSED");
}

namespace {

Reason NoWay(const std::string& cause = "GOAL_OUTSIDE") {
  return Reason("APPROACH_FAILED", "Transit planning failed: the goal: no way out fits").With("cause", cause);
}

// Mowing on the first of these paths, stopped by a fault at its pose index; then the mower stands at (x, y) and the
// user lets it go on.
TestCore StoppedAt(std::vector<JobPath> paths, size_t index, double x, double y) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.OnPose(PoseAt(paths[0].poses[0].x, paths[0].poses[0].y));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned(std::move(paths), "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(index);
  core.OnLegEnded(LegEnd::kFailed, index, Reason("INVALID", "The follower refused the path"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnPose(PoseAt(x, y));
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  core.TakeEvents();
  core.TakeNotices();
  core.TakeDriveCancel();
  core.TakeStopRequest();
  return core;
}

JobPath Outline(double y, int n) {
  JobPath path = LongLane(y, n);
  path.is_outline = true;
  return path;
}

// The x of the approach asked for next, which no way is found for then.
double Refused(TestCore& core) {
  const JobStep step = core.NextJobStep(0);
  EXPECT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(step.area_id.empty());
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kFailed, 0, NoWay());
  return step.goal.x;
}

}  // namespace

// Pose i of these paths lies at x = 1 + 0.25 i.
TEST(LogicMowing, WithoutAWayBackToItsPlaceOnAnOutlineTheMowerComesByItsStartWithTheBladeOff) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 60, 16, 5);
  // The place, 2, 5 and 10 m before it.
  EXPECT_DOUBLE_EQ(Refused(core), 16);
  EXPECT_DOUBLE_EQ(Refused(core), 14);
  EXPECT_DOUBLE_EQ(Refused(core), 11);
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  const JobStep start = core.NextJobStep(0);
  ASSERT_EQ(start.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(start.goal.x, 1);
  core.OnPose(PoseAt(1, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const JobStep along = core.NextJobStep(0);
  ASSERT_EQ(along.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(along.start_index, 0u);
  ASSERT_EQ(along.path.poses.size(), 61u);
  for (const JobPose& pose : along.path.poses) EXPECT_EQ(pose.kind, kSegmentTransit);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().current_path_index, 60);
  core.OnPose(PoseAt(16, 2));
  core.OnLegEnded(LegEnd::kDone, 60, Reason());
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 60u);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
}

TEST(LogicMowing, StoppedOnTheWayAlongAnOutlineItGoesOnFromThere) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 10, 3.5, 5);
  EXPECT_DOUBLE_EQ(Refused(core), 3.5);
  EXPECT_DOUBLE_EQ(Refused(core), 1.5);
  ASSERT_DOUBLE_EQ(core.NextJobStep(0).goal.x, 1);
  core.OnPose(PoseAt(1, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kSkippedPath);
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnPose(PoseAt(2.3, 2));
  core.OnLegEnded(LegEnd::kCanceled, 5, Reason("CANCELED", ""));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(on.start_index, 5u);
  // Taken off the path in the next pause: the way to the place is asked for again.
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnLegEnded(LegEnd::kCanceled, 6, Reason("CANCELED", ""));
  core.OnPose(PoseAt(5, 6));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  JobStep again = core.NextJobStep(0);
  if (again.kind == JobStep::Kind::kNone) again = core.NextJobStep(0);
  ASSERT_EQ(again.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(again.goal.x, 3.5);
}

TEST(LogicMowing, WithoutAWayToItsPlaceAPieceIsLeftOutAndMowedAtTheEnd) {
  // Lanes: their start is no way in, 2 m back would be.
  TestCore core = StoppedAt({LongLane(2, 81), LongLane(3)}, 10, 3.5, 5);
  EXPECT_DOUBLE_EQ(Refused(core), 3.5);
  EXPECT_DOUBLE_EQ(Refused(core), 1.5);
  core.TakeEvents();
  const JobStep after = core.NextJobStep(0);
  ASSERT_EQ(after.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(after.goal.x, 5.5);
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
  core.OnPose(PoseAt(5.5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const auto events = core.TakeEvents();
  const Event* left = Find(events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_EQ(left->details["reason"], "NO_WAY");
  EXPECT_EQ(left->details["first"], 10);
  EXPECT_EQ(left->details["last"], 18);
  EXPECT_DOUBLE_EQ(left->details["x"].get<double>(), 3.5);
  EXPECT_NEAR(left->details["left_out"].get<double>(), 2, 1e-9);
  EXPECT_TRUE(left->details["retry"].get<bool>());
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 18u);
  core.OnPose(PoseAt(21, 2));
  core.OnLegEnded(LegEnd::kDone, 80, Reason());
  core.OnPose(PoseAt(1, 3));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(11, 3));
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  // The piece, then the poses before it: none after it. No way to either: it stays unmowed and the next area comes.
  EXPECT_DOUBLE_EQ(Refused(core), 3.5);
  core.TakeEvents();
  EXPECT_DOUBLE_EQ(Refused(core), 1.5);
  const auto last_events = core.TakeEvents();
  const Event* unmowed = Find(last_events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(unmowed);
  EXPECT_EQ(unmowed->details["reason"], "NO_WAY");
  EXPECT_FALSE(unmowed->details["retry"].get<bool>());
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
}

TEST(LogicMowing, WithoutAnyWayTheJobPausesForTheFirstReasonAndLeavesNothingOut) {
  TestCore core = StoppedAt({LongLane(2, 25), LongLane(3)}, 10, 3.5, 5);
  // The place, before it, after it, the next path.
  for (const double x : {3.5, 1.5, 5.5}) EXPECT_DOUBLE_EQ(Refused(core), x);
  const JobStep next = core.NextJobStep(0);
  EXPECT_DOUBLE_EQ(next.goal.x, 1);
  EXPECT_DOUBLE_EQ(next.goal.y, 3);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  core.OnLegEnded(LegEnd::kNoWay, 0, NoWay("NO_WAY"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "PIECE_LEFT_OUT"));
  const Event* paused = Find(events, "STATE");
  ASSERT_TRUE(paused);
  EXPECT_EQ(paused->details["reason"], "APPROACH_FAILED");
  EXPECT_EQ(paused->details["cause"], "GOAL_OUTSIDE");
  EXPECT_EQ(core.RobotState().current_path_index, 10);
  // The user lets it go on: all of it anew.
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_DOUBLE_EQ(core.NextJobStep(0).goal.x, 3.5);
}

TEST(LogicMowing, StandingOnItsPathTheMowerNeedsNoWayBack) {
  // 0.6 m past its place: the piece between comes at the end.
  TestCore ahead = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 6.6, 2.05);
  EXPECT_DOUBLE_EQ(Refused(ahead), 6);
  const auto events = ahead.TakeEvents();
  const Event* left = Find(events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_EQ(left->details["first"], 20);
  EXPECT_EQ(left->details["last"], 22);
  JobStep on = ahead.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 22u);
  EXPECT_NEAR(on.path.poses[22].x, 6.6, 1e-9);
  // Paused there and pushed back a bit: never on from before the piece left out.
  TestCore paused = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 6.6, 2.05);
  Refused(paused);
  ASSERT_EQ(paused.OnAction("mowing.pause"), ActionResult::kDone);
  paused.OnPose(PoseAt(6.3, 2));
  ASSERT_EQ(paused.OnAction("mowing.continue"), ActionResult::kDone);
  on = paused.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 22u);
  // 0.7 m before it: on along the path, the blade on.
  TestCore behind = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 5.3, 2);
  EXPECT_DOUBLE_EQ(Refused(behind), 6);
  EXPECT_FALSE(Find(behind.TakeEvents(), "PIECE_LEFT_OUT"));
  on = behind.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 17u);
  EXPECT_TRUE(behind.BladeWanted());
  EXPECT_EQ(behind.RobotState().current_path_index, 20);
  // Also where the planner refused the place the mower stands at, and only on the path.
  TestCore start = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 5.3, 2);
  start.NextJobStep(0);
  start.OnLegEnded(LegEnd::kNoWay, 0, NoWay("START_OUTSIDE"));
  EXPECT_EQ(start.NextJobStep(0).kind, JobStep::Kind::kFollow);
  TestCore beside = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 5.3, 2.5);
  beside.NextJobStep(0);
  beside.OnLegEnded(LegEnd::kNoWay, 0, NoWay("START_OUTSIDE"));
  EXPECT_EQ(beside.RobotState().state, "PAUSED");
}

namespace {

// An outline whose poses first..last are a transit, over a way for example.
JobPath WithTransit(size_t first, size_t last) {
  JobPath path = Outline(2, 81);
  for (size_t i = first; i <= last; ++i) path.poses[i].kind = kSegmentTransit;
  return path;
}

// Stopped at pose 20 (x = 6) with the mower at x on the path, whose turn there the planner refuses: it goes on along
// the path from the pose it stands at.
JobStep OnFromBefore(TestCore& core) {
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  const JobStep on = core.NextJobStep(0);
  EXPECT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_LT(on.start_index, 20u);
  return on;
}

}  // namespace

TEST(LogicMowing, FromBeforeItsPlaceTheBladeGoesByThePoseTheMowerIsAt) {
  // Poses 13 to 19 are a transit, the job stands at the first one mowed after it.
  TestCore core = StoppedAt({WithTransit(13, 19), LongLane(3)}, 20, 4.3, 2);
  EXPECT_EQ(OnFromBefore(core).start_index, 13u);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(19);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().current_path_index, 20);
  core.OnJobProgress(20);
  EXPECT_TRUE(core.BladeWanted());
}

TEST(LogicMowing, OnAPieceMowedAgainTheBladeIsOffOverItsTransit) {
  TestCore core = StoppedAt({WithTransit(30, 50), LongLane(3)}, 10, 3.5, 5);
  // No way to any pose of the path: the rest of it is left out, on with the next path.
  JobStep next = core.NextJobStep(0);
  while (next.kind == JobStep::Kind::kApproach && next.goal.y < 3) {
    core.OnLegEnded(LegEnd::kFailed, 0, NoWay());
    next = core.NextJobStep(0);
  }
  ASSERT_EQ(next.kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(1, 3));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.RobotState().left_out.size(), 1u);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(11, 3));
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(3.5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(core.BladeWanted());
  core.OnJobProgress(29);
  EXPECT_TRUE(core.BladeWanted());
  core.OnJobProgress(30);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(50);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(51);
  EXPECT_TRUE(core.BladeWanted());
}

TEST(LogicMowing, LostBeforeItsPlaceNothingIsLeftOut) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 3.55, 2);
  OnFromBefore(core);
  double t = 100;
  for (int i = 0; i < 2; ++i) {
    core.OnLegEnded(LegEnd::kGps, 11, Reason("POSE_LOST", "no position"));
    ASSERT_EQ(core.RobotState().state, "PAUSED");
    for (const double until = t + 40; t < until; t += 1) {
      core.OnPose(PoseAt(3.75, 2));
      core.OnTick(t);
    }
    ASSERT_EQ(core.RobotState().state, "MOWING");
    OnFromBefore(core);
  }
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
}

// The way round by the start leads over the place where the position gets lost: it does not go round for ever.
TEST(LogicMowing, LostAgainAndAgainOnTheWayRoundTheMowerWaitsForTheUser) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 40, 11, 5);
  double t = 100;
  int rounds = 0;
  while (core.RobotState().state == "MOWING" && rounds < 10) {
    ++rounds;
    JobStep step = core.NextJobStep(t);
    while (step.kind == JobStep::Kind::kApproach && step.goal.x > 1) {
      core.OnLegEnded(LegEnd::kFailed, 0, NoWay());
      step = core.NextJobStep(t);
    }
    ASSERT_EQ(step.kind, JobStep::Kind::kApproach);
    core.OnPose(PoseAt(1, 2));
    core.OnTick(t);
    core.OnLegEnded(LegEnd::kDone, 0, Reason());
    ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kSkippedPath);
    core.OnPose(PoseAt(4, 2));
    core.OnTick(t);
    core.OnLegEnded(LegEnd::kGps, 12, Reason("POSE_LOST", "no position"));
    // Found again 0.6 m beside the path.
    for (const double until = t + 40; t < until; t += 1) {
      core.OnPose(PoseAt(4, 2.6));
      core.OnTick(t);
    }
  }
  EXPECT_LT(rounds, 10);
  EXPECT_EQ(core.RobotState().pause_reason, "POSITION_UNSTABLE");
}

TEST(LogicMowing, WhereItCannotBeginAlongItsPathItSeeksAnotherWay) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 3.55, 2);
  OnFromBefore(core);
  core.OnLegEnded(LegEnd::kFailed, 10, Reason("OUTSIDE", "no room for the turn"));
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  const JobStep other = core.NextJobStep(0);
  ASSERT_EQ(other.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(other.goal.x, 4);
}

// The same where the mower stands just before the next pose and starts at that one.
TEST(LogicMowing, WhereItCannotBeginJustBeforeAPoseItSeeksAnotherWay) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 3.71, 2);
  EXPECT_EQ(OnFromBefore(core).start_index, 11u);
  core.OnLegEnded(LegEnd::kFailed, 11, Reason("OUTSIDE", "no room for the turn"));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  const JobStep other = core.NextJobStep(0);
  ASSERT_EQ(other.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(other.goal.x, 4);
}

// Paused between two pieces to mow, just before the job's place: the blade comes on there and not on the way.
TEST(LogicMowing, PausedJustBeforeItsPlaceTheBladeStaysOffUntilThere) {
  TestCore core = StoppedAt({WithTransit(13, 19), LongLane(3)}, 20, 4.3, 2);
  OnFromBefore(core);
  core.OnJobProgress(18);
  core.OnPose(PoseAt(5.55, 2));
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnLegEnded(LegEnd::kCanceled, 18, Reason("CANCELED", "stopped"));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 18u);
  EXPECT_FALSE(core.BladeWanted());
  core.OnJobProgress(20);
  EXPECT_TRUE(core.BladeWanted());
  // Pushed aside from there it starts at its place as ever.
  TestCore moved = StoppedAt({WithTransit(13, 19), LongLane(3)}, 20, 4.3, 2);
  OnFromBefore(moved);
  moved.OnJobProgress(14);
  ASSERT_EQ(moved.OnAction("mowing.pause"), ActionResult::kDone);
  moved.OnLegEnded(LegEnd::kCanceled, 14, Reason("CANCELED", "stopped"));
  moved.OnPose(PoseAt(6.1, 2));
  ASSERT_EQ(moved.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep there = moved.NextJobStep(0);
  ASSERT_EQ(there.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(there.start_index, 20u);
}

// What the follower still tells while a pause stops it lets no blade on after the pause.
TEST(LogicMowing, ALateProgressLeavesTheBladeOffAfterThePause) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 6, 2);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(22);
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnJobProgress(23);
  core.OnLegEnded(LegEnd::kCanceled, 23, Reason("CANCELED", "stopped"));
  EXPECT_EQ(core.RobotState().current_path_index, 23);
  // Pushed off the path meanwhile.
  core.OnPose(PoseAt(6.75, 5));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep back = core.NextJobStep(0);
  ASSERT_EQ(back.kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(back.area_id.empty());
  EXPECT_FALSE(core.BladeWanted());
}

namespace {

// Lost twice at x on the path, the follower still under way each time: it ends with index.
void LostTwiceUnderWay(TestCore& core, double x, double y, size_t index) {
  double t = 100;
  for (int i = 0; i < 2; ++i) {
    JobStep step = core.NextJobStep(t);
    if (step.kind == JobStep::Kind::kApproach) {
      core.OnLegEnded(LegEnd::kDone, 0, Reason());
      step = core.NextJobStep(t);
    }
    ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
    core.OnJobProgress(index);
    core.OnPoseTimeout();
    ASSERT_EQ(core.RobotState().state, "PAUSED");
    core.OnJobProgress(index);
    core.OnLegEnded(LegEnd::kCanceled, index, Reason("CANCELED", "stopped"));
    for (const double until = t + 40; t < until; t += 1) {
      core.OnPose(PoseAt(x, y));
      core.OnTick(t);
    }
    ASSERT_EQ(core.RobotState().state, "MOWING");
  }
}

}  // namespace

// The end of a lane is left out while its follower still stops: where that one was counts for nothing on the next.
TEST(LogicMowing, TheEndOfALegCountsOnlyForThePathItWasOn) {
  TestCore core = StoppedAt({LongLane(2), LongLane(3)}, 36, 10, 2);
  LostTwiceUnderWay(core, 10, 2, 37);
  const auto events = core.TakeEvents();
  const Event* left = Find(events, "PIECE_LEFT_OUT");
  ASSERT_TRUE(left);
  EXPECT_EQ(left->details["last"], 40);
  EXPECT_EQ(core.RobotState().current_path, 1);
  EXPECT_EQ(core.RobotState().current_path_index, 0);
  // After the long stand the drive is told first.
  ASSERT_EQ(core.NextJobStep(1000).kind, JobStep::Kind::kNone);
  const JobStep next = core.NextJobStep(1000 + kDriveOnNotice);
  ASSERT_EQ(next.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(next.goal.x, 1);
  EXPECT_DOUBLE_EQ(next.goal.y, 3);
}

// On the way home from before its place the lane it stands on is the one ahead of it.
TEST(LogicMowing, HomeFromBeforeItsPlaceTheLaneAheadIsTheOneItStandsOn) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 3.55, 2);
  OnFromBefore(core);
  core.OnJobProgress(11);
  core.OnPose(PoseAt(3.8, 2));
  ASSERT_FALSE(core.DriveOnPoses().empty());
  EXPECT_NEAR(core.DriveOnPoses().front().x, 3.9, 1e-6);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  ASSERT_NE(core.RobotState().state, "MOWING");
  ASSERT_FALSE(core.DriveOnPoses().empty());
  EXPECT_NEAR(core.DriveOnPoses().front().x, 3.9, 1e-6);
}

TEST(LogicMowing, TakenOffTheWayAlongItsPathItAsksForTheWayAgain) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 10, 3.5, 5);
  EXPECT_DOUBLE_EQ(Refused(core), 3.5);
  ASSERT_DOUBLE_EQ(core.NextJobStep(0).goal.x, 1.5);
  core.OnPose(PoseAt(1.5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  // The position is another one before the leg along the path begins: no blade there, no path from far.
  core.OnPose(PoseAt(8, 5));
  const JobStep again = core.NextJobStep(0);
  ASSERT_EQ(again.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(again.goal.x, 3.5);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, AMapThatChangesOnAnotherWayDropsIt) {
  TestCore core = StoppedAt({LongLane(2, 81), LongLane(3)}, 10, 3.5, 5);
  EXPECT_DOUBLE_EQ(Refused(core), 3.5);
  EXPECT_DOUBLE_EQ(Refused(core), 1.5);
  ASSERT_DOUBLE_EQ(core.NextJobStep(0).goal.x, 5.5);
  std::vector<JobArea> areas = Garden();
  for (JobArea& area : areas) area.shape += 1;
  core.OnMowMap(areas, Reason());
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  core.OnPose(PoseAt(5.5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
}

// The position was lost twice there: the way by the start would lead past it again.
TEST(LogicMowing, AfterAPieceLeftOutNoWayLeadsOverIt) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Ready(config);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Outline(2, 81), LongLane(3)}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  core.OnPose(PoseAt(3.25, 2.6));
  EXPECT_DOUBLE_EQ(Refused(core), 5.5);
  EXPECT_DOUBLE_EQ(core.NextJobStep(t).goal.x, 7.5);
}

// Nor once the job stands behind that piece: back by 2 m at most, but never over its end.
TEST(LogicMowing, PastAPieceLeftOutNoWayLeadsBackOverItsEnd) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Ready(config);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Outline(2, 81), LongLane(3)}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  ASSERT_EQ(core.RobotState().left_out.size(), 1u);
  ASSERT_EQ(core.RobotState().left_out[0].last, 18);
  // On from its end at x = 5.5 to x = 6.5, then off the path.
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(5.5, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(22);
  core.OnLegEnded(LegEnd::kFailed, 22, Reason("INVALID", "The follower refused the path"));
  core.OnPose(PoseAt(3.25, 2.6));
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_DOUBLE_EQ(Refused(core), 6.5);
  EXPECT_GE(core.NextJobStep(t).goal.x, 5.5);
}

TEST(LogicMowing, OnAStripNoOtherWayIsSought) {
  JobPath back = LongLane(2, 81);
  back.reverse = true;
  TestCore core = StoppedAt({Outline(2, 81), back}, 20, 6, 5);
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicMowing, OnlyNoWayAfterASkipGoesOnAlongThePathLeft) {
  // Any other refusal of the planner and a failure of the follower pause.
  TestCore failed = SkippedOnTheOutline();
  failed.OnLegEnded(LegEnd::kFailed, 0, kRefused);
  EXPECT_EQ(failed.RobotState().state, "PAUSED");
  // A planner that gives no answer is asked again.
  TestCore silent = SkippedOnTheOutline();
  silent.OnLegEnded(LegEnd::kFailed, 0, Reason("PLANNER_TIMEOUT", "no answer"));
  EXPECT_EQ(silent.RobotState().state, "MOWING");
  EXPECT_EQ(silent.NextJobStep(0).kind, JobStep::Kind::kApproach);
  // Without a skip there is no path left: moved in a pause, the refused way back pauses.
  TestCore paused = Following();
  paused.OnAction("mowing.pause");
  paused.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  paused.OnPose(PoseAt(2, 4));
  paused.OnAction("mowing.continue");
  ASSERT_EQ(paused.NextJobStep(0).kind, JobStep::Kind::kApproach);
  paused.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(paused.RobotState().state, "PAUSED");
  // The last path of a plan skipped: the next area has another plan.
  TestCore last = Ready();
  last.OnPose(PoseAt(0, 2));
  last.OnAction(kStart);
  last.NextJobStep(0);
  last.OnJobPlanned({Row(2, 13, kSegmentPerimeter)}, "fp");
  ASSERT_EQ(last.NextJobStep(0).kind, JobStep::Kind::kFollow);
  last.OnAction("mowing.skip_path");
  last.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  ASSERT_EQ(last.NextJobStep(0).kind, JobStep::Kind::kPlan);
  last.OnPose(PoseAt(1, 2));
  last.OnJobPlanned({Row(6, 5, kSegmentLane)}, "fp");
  ASSERT_EQ(last.NextJobStep(0).kind, JobStep::Kind::kApproach);
  last.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(last.RobotState().state, "PAUSED");
}

TEST(LogicMowing, APieceOfThePathLeftStopsLikeAnyLeg) {
  TestCore core = SkippedOnTheOutline();
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_TRUE(core.TakeStopRequest());
  core.OnPose(PoseAt(2, 2));
  core.OnLegEnded(LegEnd::kCanceled, 4, Reason("CANCELED", ""));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  // Continued: asked again, then on from the pose it got to.
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(step.start_index, 4u);
  EXPECT_EQ(step.path.poses.size(), 9u);
  // A piece the follower fails on pauses with its reason.
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kFailed, 5, Reason("TIMEOUT", "stuck"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(Find(core.TakeEvents(), "STATE")->details["reason"], "TIMEOUT");
  EXPECT_FALSE(core.BladeWanted());

  // A second skip stops the piece and skips the lane, the last path of the plan.
  TestCore twice = SkippedOnTheOutline();
  twice.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  ASSERT_EQ(twice.NextJobStep(0).kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(twice.OnAction("mowing.skip_path"), ActionResult::kDone);
  EXPECT_TRUE(twice.TakeDriveCancel());
  twice.OnLegEnded(LegEnd::kCanceled, 3, Reason("CANCELED", ""));
  EXPECT_EQ(twice.NextJobStep(0).kind, JobStep::Kind::kPlan);

  // Mowing ended during a piece: the drive is canceled.
  TestCore ended = SkippedOnTheOutline();
  ended.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  ASSERT_EQ(ended.NextJobStep(0).kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(ended.OnAction("mowing.abort"), ActionResult::kDone);
  EXPECT_TRUE(ended.TakeDriveCancel());
  EXPECT_FALSE(ended.Mowing());
}

TEST(LogicMowing, APieceOfThePathLeftIsItsNextStretchAndWhatFitsIntoTwoMetres) {
  const JobPath lane = Row(8, 5, kSegmentLane);
  // From the first pose and along y: four stretches of 0.5 m.
  TestCore first =
      SkippedAt({Through({{0, 2}, {0, 2.5}, {0, 3}, {0, 3.5}, {0, 4}, {0, 4.5}, {0, 5}}, kSegmentPerimeter), lane}, 0);
  first.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  JobStep step = first.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(step.start_index, 0u);
  ASSERT_EQ(step.path.poses.size(), 5u);
  EXPECT_EQ(step.path.poses.back().y, 4.0);
  // A stretch longer than that is driven whole, with nothing after it.
  TestCore longer = SkippedAt({Through({{0, 2}, {1, 2}, {4, 2}, {4.5, 2}, {5, 2}}, kSegmentPerimeter), lane}, 1);
  longer.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  step = longer.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(step.start_index, 1u);
  EXPECT_EQ(step.path.poses.size(), 3u);
  // One pose before its end the path left still has a stretch.
  TestCore last = SkippedAt({Row(2, 13, kSegmentPerimeter), lane}, 11);
  last.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  step = last.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kSkippedPath);
  EXPECT_EQ(step.start_index, 11u);
  EXPECT_EQ(step.path.poses.size(), 13u);
}

TEST(LogicMowing, ThePathLeftCountsOnlyOnTheWayToThePathRightAfterIt) {
  TestCore core = SkippedAt({Row(2, 13, kSegmentPerimeter), Row(6, 5, kSegmentLane), Row(10, 5, kSegmentLane)}, 2);
  // The planner finds the way to the lane, which is mowed to its end.
  core.OnPose(PoseAt(0, 6));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // Back where the outline was left, the way to the second lane is refused.
  core.OnPose(PoseAt(1, 2));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(Find(core.TakeEvents(), "STATE")->details["reason"], "APPROACH_FAILED");
}

TEST(LogicMowing, ALegEndWithNoLegDrivingChangesNothing) {
  TestCore core = Ready();
  core.OnPose(PoseAt(0, 2));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.TakeEvents();
  // Waiting for the plan: a late end of the follower is none of the job's.
  core.OnLegEnded(LegEnd::kFailed, 0, Reason("TIMEOUT", "stuck"));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_TRUE(core.TakeEvents().empty());
}

namespace {

// mowing.start with these areas in order.
json Tasks(std::initializer_list<const char*> ids, bool restart = false) {
  json tasks = json::array();
  for (const char* id : ids) tasks.push_back(json::object({{"area_id", id}}));
  json params = {{"tasks", tasks}};
  if (restart) params["restart"] = true;
  return params;
}

}  // namespace

TEST(LogicTasks, AListThatDoesNotFitIsRefusedAndNeverMowsAllAreas) {
  TestCore core = Ready();
  const json one = json::array({json::object({{"area_id", "back"}})});
  const std::vector<std::pair<json, std::string>> cases = {
      {json{{"tasks", json::array()}}, "tasks"},
      {Tasks({"back", "back"}), "tasks"},
      {Tasks({"gone"}), "tasks"},
      {json{{"tasks", "back"}}, "tasks"},
      {json{{"tasks", json::array({"back"})}}, "tasks"},
      {json{{"tasks", json::array({json::object()})}}, "tasks"},
      {json{{"tasks", json::array({json::object({{"area_id", 3}})})}}, "tasks"},
      {json{{"tasks", json::array({json::object({{"area_id", "back"}, {"angle", 30}})})}}, "tasks"},
      {json{{"restart", 1}}, "restart"},
      {json{{"areas", json::array({"back"})}}, "areas"},
      {json{{"areas", json::array({"back"})}, {"tasks", one}}, "areas"},
  };
  for (const auto& [params, field] : cases) {
    const CommandOutcome outcome = core.Command("mowing.start", params);
    EXPECT_FALSE(outcome.invalid.empty()) << params.dump();
    EXPECT_EQ(outcome.invalid_field, field) << params.dump();
    EXPECT_FALSE(outcome.accepted);
  }
  EXPECT_FALSE(core.Mowing());
  EXPECT_TRUE(core.TakeEvents().empty());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
}

TEST(LogicTasks, WithoutAMapTheStartIsRefusedForTheMap) {
  TestCore core = Ready();
  core.OnMowMap({}, Reason("MAP_UNREADABLE", "Cannot mow on the map: map/json is not readable"));
  core.TakeEvents();
  const CommandOutcome outcome = core.Command("mowing.start", Tasks({"gone"}));
  EXPECT_TRUE(outcome.invalid.empty());
  EXPECT_FALSE(outcome.accepted);
  EXPECT_EQ(outcome.why.code, "MAP_UNREADABLE");
  EXPECT_TRUE(Find(core.TakeEvents(), "MOWING_REFUSED"));
}

TEST(LogicTasks, AListWithoutAnActiveAreaIsRefused) {
  TestCore core = Ready();
  const CommandOutcome outcome = core.Command("mowing.start", Tasks({"bed"}));
  EXPECT_TRUE(outcome.invalid.empty());
  EXPECT_FALSE(outcome.accepted);
  EXPECT_EQ(outcome.why.code, "NO_MOWING_AREA");
  EXPECT_EQ(outcome.why.message, "No area of tasks is active");
  EXPECT_FALSE(core.Mowing());
}

TEST(LogicTasks, MowsTheListInItsOrderAndCompletesAfterIt) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back", "front"})).accepted);
  JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "back");
  // current_area is the index in the map, task_index the place in the list.
  EXPECT_EQ(core.RobotState().current_area, 2);
  EXPECT_EQ(core.RobotState().task_index, 0);
  EXPECT_EQ(core.RobotState().task_count, 2);
  auto saved = ParseCheckpoint(*core.TakeCheckpoint());
  ASSERT_TRUE(saved);
  EXPECT_EQ(saved->tasks, (std::vector<std::string>{"back", "front"}));
  EXPECT_FALSE(saved->job_id.empty());
  EXPECT_EQ(core.RobotState().job_id, saved->job_id);
  core.OnJobPlanned({}, "fp");
  step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "front");
  EXPECT_EQ(core.RobotState().current_area, 0);
  EXPECT_EQ(core.RobotState().task_index, 1);
  core.TakeEvents();
  core.OnJobPlanned({}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.Mowing());
  EXPECT_EQ(Types(core.TakeEvents()), (std::vector<std::string>{"JOB_COMPLETE", "STATE"}));
  EXPECT_EQ(core.RobotState().task_index, -1);
  EXPECT_EQ(core.RobotState().task_count, -1);
  EXPECT_EQ(core.RobotState().job_id, "");
  saved = ParseCheckpoint(*core.TakeCheckpoint());
  EXPECT_TRUE(saved->tasks.empty());
}

TEST(LogicTasks, TheSameListGoesOnAnotherOneOrRestartBeginsANewJob) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back"})).accepted);
  const std::string job = core.TakeEvents()[0].details["job_id"];
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(2);
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  // The same list: the same job from the same place.
  core.OnPose(PoseAt(2, 2));
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back"})).accepted);
  auto events = core.TakeEvents();
  ASSERT_EQ(Types(events), (std::vector<std::string>{"STATE"}));
  EXPECT_EQ(events[0].details["job_id"], job);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  EXPECT_EQ(core.NextJobStep(0).start_index, 2u);
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  // Another list drops the open job with JOB_RESET and begins a new one.
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"front"})).accepted);
  events = core.TakeEvents();
  ASSERT_EQ(Types(events), (std::vector<std::string>{"JOB_RESET", "STATE"}));
  EXPECT_EQ(events[0].details["job_id"], job);
  const std::string second = events[1].details["job_id"];
  EXPECT_NE(second, job);
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "front");
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  // restart begins anew with the same list.
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"front"}, true)).accepted);
  events = core.TakeEvents();
  ASSERT_EQ(Types(events), (std::vector<std::string>{"JOB_RESET", "STATE"}));
  EXPECT_EQ(events[0].details["job_id"], second);
  EXPECT_NE(events[1].details["job_id"], second);
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  // Without tasks every active area: another list than front alone.
  ASSERT_TRUE(core.Command("mowing.start", json::object()).accepted);
  EXPECT_EQ(Types(core.TakeEvents()), (std::vector<std::string>{"JOB_RESET", "STATE"}));
}

TEST(LogicTasks, TheListOfAllActiveAreasGoesOnWithAJobOverAllAreas) {
  TestCore core = Following();
  EXPECT_EQ(core.RobotState().task_index, 0);
  EXPECT_EQ(core.RobotState().task_count, 2);
  core.OnJobProgress(2);
  core.Command("mowing.abort", json::object());
  const std::string job = core.TakeEvents()[0].details["job_id"];
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"front", "back"})).accepted);
  auto events = core.TakeEvents();
  ASSERT_EQ(Types(events), (std::vector<std::string>{"STATE"}));
  EXPECT_EQ(events[0].details["job_id"], job);
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  // Another order is another list.
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back", "front"})).accepted);
  events = core.TakeEvents();
  ASSERT_EQ(Types(events), (std::vector<std::string>{"JOB_RESET", "STATE"}));
  EXPECT_EQ(events[0].details["job_id"], job);
}

TEST(LogicTasks, AListOfAllActiveAreasStaysThatListWhenTheMapGrows) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"front", "back"})).accepted);
  EXPECT_EQ(ParseCheckpoint(*core.TakeCheckpoint())->tasks, (std::vector<std::string>{"front", "back"}));
  core.OnMowMap({{"front", "Front", true}, {"bed", "Bed", false}, {"back", "Back", true}, {"side", "Side", true}},
                Reason());
  EXPECT_EQ(core.RobotState().task_count, 2);
  // Without tasks every active area: another list now.
  core.Command("mowing.abort", json::object());
  core.TakeEvents();
  ASSERT_TRUE(core.Command("mowing.start", json::object()).accepted);
  EXPECT_TRUE(Find(core.TakeEvents(), "JOB_RESET"));
  EXPECT_EQ(core.RobotState().task_count, 3);
}

TEST(LogicTasks, SkipAreaGoesOnInTheList) {
  TestCore core = Ready();
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back", "front"})).accepted);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  ASSERT_TRUE(core.Command("mowing.skip_area", json{{"area", 2}}).accepted);
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason("CANCELED", ""));
  const auto events = core.TakeEvents();
  const Event* skipped = Find(events, "AREA_SKIPPED");
  ASSERT_TRUE(skipped);
  EXPECT_EQ(skipped->details["area_id"], "back");
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "front");
  EXPECT_EQ(core.RobotState().task_index, 1);
  core.Command("mowing.skip_area", json::object());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.Mowing());
  EXPECT_TRUE(Find(core.TakeEvents(), "JOB_COMPLETE"));
}

TEST(LogicTasks, ARestoredJobGoesOnInItsList) {
  JobProgress saved;
  saved.job_id = "J";
  saved.area = 0;
  saved.area_id = "front";
  saved.path = 1;
  saved.index = 3;
  saved.fingerprint = "fp";
  saved.tasks = {"back", "front"};
  saved.task = 1;
  TestCore core = Ready();
  core.RestoreJob(saved);
  EXPECT_TRUE(Enabled(core, "mowing.reset_job"));
  core.OnPose(PoseAt(2.5, 2));
  ASSERT_TRUE(core.Command("mowing.start", Tasks({"back", "front"})).accepted);
  EXPECT_EQ(core.TakeEvents()[0].details["job_id"], "J");
  const JobStep plan = core.NextJobStep(0);
  ASSERT_EQ(plan.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(plan.area_id, "front");
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 3u);
  EXPECT_EQ(core.RobotState().task_index, 1);
}

// A spin-up that ended with mowing is not taken into the next start: the blade waits for its path again.
TEST(LogicMowing, ASpinUpLeftBehindDoesNotTurnTheBladeOnTheNextStart) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.mower_spinup_rpm = 2000;
  config.mower_spinup_timeout = 10;
  TestCore core = Ready(config);
  core.OnAction(kStart);
  core.NextJobStep(0);
  JobPath path = Lane(1);
  path.poses[0].kind = kSegmentLane;
  core.OnJobPlanned({path, path}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  ASSERT_TRUE(core.BladeWanted());
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  if (core.Docking()) core.OnAction("docking.abort");
  ASSERT_FALSE(core.Mowing());
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_TRUE(core.Mowing());
  EXPECT_FALSE(core.BladeWanted());
}

// A pause ends with mowing: the next start mows at once.
TEST(LogicMowing, APauseDoesNotCarryOverToTheNextStart) {
  TestCore core = Following();
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  ASSERT_FALSE(core.Mowing());
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
}

// A skip still waiting for its leg to stop ends with mowing: the next start skips nothing.
TEST(LogicMowing, ASkipLeftOpenDoesNotCarryOverToTheNextStart) {
  TestCore core = Following();
  ASSERT_EQ(core.OnAction("mowing.skip_area"), ActionResult::kDone);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  ASSERT_FALSE(core.Mowing());
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(1)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", "done"));
  EXPECT_FALSE(Find(core.TakeEvents(), "AREA_SKIPPED"));
  EXPECT_EQ(core.RobotState().current_area, 0);
  EXPECT_EQ(core.RobotState().current_path, 1);
}

// The path a skip left belongs to its run: after a new start an approach without a way pauses as usual.
TEST(LogicMowing, ThePathASkipLeftDoesNotCarryOverToTheNextStart) {
  TestCore core = Ready();
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  ASSERT_EQ(core.OnAction("mowing.skip_path"), ActionResult::kDone);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  ASSERT_FALSE(core.Mowing());
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), Lane(5)}, "fp");
  ASSERT_EQ(core.RobotState().current_path, 1);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kNoWay, 0, kRefused);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

// A pause by hand while it waits for GPS: continue is offered from then on, and that is told.
TEST(LogicMowing, APauseByHandInAGpsPauseTellsThatContinueIsOffered) {
  TestCore core = Following();
  core.OnLegEnded(LegEnd::kGps, 2, Reason("POSITION_ACCURACY", "Position accuracy 0.30 m"));
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(Enabled(core, "mowing.continue"));
  core.TakeActionsChanged();
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  EXPECT_TRUE(Enabled(core, "mowing.continue"));
  EXPECT_TRUE(core.TakeActionsChanged());
}

// A pause by hand with a good position stays as it is: the wait for GPS changes no actions.
TEST(LogicMowing, AManualPauseWithAGoodPositionChangesNoActions) {
  TestCore core = Following();
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.TakeActionsChanged();
  for (double t = 0; t <= 30; t += 1) core.OnTick(t);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.TakeActionsChanged());
}

namespace {

ObstacleSample InTheWay(const char* kind = "OBJECT", bool in_view = true, double ahead = 0.7) {
  return {true, {{7, kind, true, in_view, ahead, 2, 0.0, 0.0, 0.0, 0.0}}};
}

const ObstacleSample kFree{true, {}};

}  // namespace

TEST(LogicObstacles, AThingInTheWayPausesWithTheBladeOffAndItGoesOnOnceSeenFree) {
  TestCore core = Following();
  core.SetObstacleMode(2, 2);
  EXPECT_TRUE(core.GateWanted());
  EXPECT_TRUE(core.GateGo());
  core.OnJobProgress(2);
  core.OnObstacleStatus(InTheWay("ANIMAL"), 100);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_FALSE(core.GateGo());
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_TRUE(core.TakeStopRequest());
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].details["state"], "PAUSED");
  EXPECT_EQ(events[0].details["reason"], "OBSTACLE");
  EXPECT_EQ(events[0].details["kind"], "ANIMAL");
  EXPECT_EQ(events[0].details["resume"], "auto");
  EXPECT_EQ(core.RobotState().pause_reason, "OBSTACLE");
  EXPECT_EQ(core.RobotState().pause_kind, "ANIMAL");
  const auto notes = core.TakeObstacleNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].track_id, 7u);
  EXPECT_EQ(notes[0].action, "stopped");
  core.OnLegEnded(LegEnd::kCanceled, 3, Reason("CANCELED", ""));
  // No leg starts during the hold, also not after the tick.
  core.OnTick(101);
  EXPECT_EQ(core.NextJobStep(101).kind, JobStep::Kind::kNone);
  for (double t = 100.1; t < 110.05; t += 0.1) core.OnObstacleStatus(kFree, t);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnObstacleStatus(kFree, 110.2);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_TRUE(core.GateGo());
  core.OnPose(PoseAt(2.5, 2));
  const JobStep step = core.NextJobStep(110.2);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 3u);
}

TEST(LogicObstacles, ShowOnlyNotesAndNoPlatformProofMeansShow) {
  TestCore core = Following();
  core.SetObstacleMode(1, 2);
  // Mowing follows the gate for the blade at the edge too; no obstacle closes it.
  EXPECT_TRUE(core.GateWanted());
  core.OnObstacleStatus(InTheWay(), 0);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  const auto notes = core.TakeObstacleNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].action, "would_stop");
  core.SetObstacleMode(2, 1);
  core.OnObstacleStatus(InTheWay(), 0.1);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_TRUE(core.GateGo());
}

TEST(LogicObstacles, ContinueGoesPastWhatNoSensorSeesOnly) {
  TestCore core = Following();
  core.SetObstacleMode(2, 2);
  core.OnObstacleStatus(InTheWay("OBJECT", true), 0);
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_TRUE(Enabled(core, "mowing.pause"));
  EXPECT_TRUE(Enabled(core, "mowing.continue"));
  core.TakeEvents();
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kRejected);
  const auto refused = core.TakeEvents();
  ASSERT_EQ(refused.size(), 1u);
  EXPECT_EQ(refused[0].type, "MOWING_REFUSED");
  EXPECT_EQ(refused[0].details["reason"], "OBSTACLE");
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  // Right at the nose, under the view: the user looked and lets it go on.
  core.OnObstacleStatus(InTheWay("OBJECT", false, 0.1), 0.1);
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  core.OnObstacleStatus(InTheWay("OBJECT", false, 0.1), 0.2);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicObstacles, ManualPauseAndObstacleTakeTurns) {
  TestCore core = Following();
  core.SetObstacleMode(2, 2);
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnObstacleStatus(InTheWay(), 0);
  core.TakeEvents();
  // The user wanted the pause: robot_state names it, not the obstacle.
  EXPECT_EQ(core.RobotState().pause_reason, "MANUAL");
  EXPECT_EQ(core.RobotState().pause_kind, "");
  for (double t = 0.1; t < 10.3; t += 0.1) core.OnObstacleStatus(kFree, t);
  // The obstacle is gone, the pause of the user stays.
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_TRUE(core.TakeEvents().empty());
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.RobotState().pause_reason, "");
}

namespace {

// An object 0.1 m round at (x, y) in the stop zone, and a core avoiding objects with the blade on.
ObstacleSample ObjectAt(double x, double y, uint32_t id = 7, const char* kind = "OBJECT") {
  return {true, {{id, kind, true, true, 0.7, 2, x, y, 0.1, 0.05}}};
}

TestCore Avoiding() {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.SetObstacleMode(3, 3);
  core.OnJobProgress(1);
  return core;
}

// Holds the mower at the object from t on until it stood for the avoid wait; the leg ends canceled at pose 1.
void StandBefore(TestCore& core, double t, const ObstacleSample& sample) {
  core.OnObstacleStatus(sample, t);
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason("CANCELED", ""));
  for (double s = t + 0.1; s < t + 3.0 - 1e-6; s += 0.1) {
    core.OnObstacleStatus(sample, s);
    EXPECT_EQ(core.NextJobStep(s).kind, JobStep::Kind::kNone);
  }
  core.OnObstacleStatus(sample, t + 3.0);
}

CutAnswer Pieces(std::vector<JobPiece> pieces) {
  CutAnswer answer;
  answer.ok = true;
  answer.pieces = std::move(pieces);
  return answer;
}

}  // namespace

// A piece left out on the first lane, the plan cut by an object beside it on the second one: the piece is mowed
// again without the body coming within the circle, the stretch beyond it after an approach with the blade off.
TEST(LogicAvoid, APieceMowedAgainKeepsTheBodyOutOfTheCirclesKept) {
  LogicConfig config;
  config.gps_wait_time = 10;
  TestCore core = Ready(config);
  core.SetBodyWidth(0.4);
  core.SetObstacleMode(3, 3);
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({LongLane(2), LongLane(2.3)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  double t = 100;
  LoseAt(core, 8, &t);
  core.NextJobStep(t);
  LoseAt(core, 9, &t);
  ASSERT_EQ(core.RobotState().left_out.size(), 1u);
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(5.5, 2));
  core.OnTick(t);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  // On the second lane an object stands at x = 4.5 next to the piece.
  core.OnPose(PoseAt(1, 2.3));
  ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(4.0, 2.3));
  core.OnJobProgress(12);
  StandBefore(core, 200, ObjectAt(4.5, 2.3));
  ASSERT_EQ(core.NextJobStep(203).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 16, 40}}));
  ASSERT_EQ(core.Circles().size(), 1u);
  const AvoidCircle circle = core.Circles()[0];
  ASSERT_EQ(core.NextJobStep(203.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  ASSERT_EQ(core.NextJobStep(210).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(11, 2.3));
  core.OnLegEnded(LegEnd::kDone, 40, Reason());
  ASSERT_GE(core.RobotState().retry_index, 0);
  const auto clear = [&circle](const JobPose& pose) {
    return std::hypot(pose.x - circle.x, pose.y - circle.y) >= circle.r + 0.2;
  };
  // Up to the circle.
  ASSERT_EQ(core.NextJobStep(220).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(3.25, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const JobStep before = core.NextJobStep(221);
  ASSERT_EQ(before.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(before.start_index, 9u);
  ASSERT_LT(before.path.poses.size(), 19u);
  for (size_t i = before.start_index; i < before.path.poses.size(); ++i) EXPECT_TRUE(clear(before.path.poses[i])) << i;
  EXPECT_FALSE(clear(LongLane(2).poses[before.path.poses.size()]));
  core.OnLegEnded(LegEnd::kDone, before.path.poses.size() - 1, Reason());
  // Past it after an approach with the blade off, to the end of the piece.
  const JobStep around = core.NextJobStep(230);
  ASSERT_EQ(around.kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(around.area_id.empty());
  EXPECT_TRUE(clear(around.goal));
  core.OnPose(PoseAt(around.goal.x, around.goal.y));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const JobStep after = core.NextJobStep(240);
  ASSERT_EQ(after.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(after.path.poses.size(), 19u);
  for (size_t i = after.start_index; i < after.path.poses.size(); ++i) EXPECT_TRUE(clear(after.path.poses[i])) << i;
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kDone, 18, Reason());
  const auto events = core.TakeEvents();
  EXPECT_TRUE(Find(events, "PIECE_MOWED"));
}

TEST(LogicAvoid, AnObjectThatStandsIsDrivenAroundWithTheBladeOn) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  core.TakeEvents();
  core.TakeObstacleNotes();
  const JobStep cut = core.NextJobStep(103.0);
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  ASSERT_EQ(cut.circles.size(), 1u);
  EXPECT_NEAR(cut.circles[0].r, 0.5, 1e-9);
  EXPECT_EQ(cut.paths.size(), 2u);
  EXPECT_EQ(cut.start_index, 1u);
  EXPECT_FALSE(cut.area_id.empty());
  // Nothing else while the planner cuts.
  EXPECT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kNone);
  // Pose 1 of the first path is left out (0.5 m).
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.Circles().size(), 1u);
  const auto notes = core.TakeObstacleNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].action, "avoided");
  EXPECT_EQ(notes[0].track_id, 7u);
  EXPECT_NEAR(notes[0].keep_out_r, 0.5, 1e-9);
  EXPECT_NEAR(notes[0].left_out, 0.5, 1e-9);
  EXPECT_FALSE(notes[0].area_id.empty());
  // The object in its circle holds no more.
  core.OnObstacleStatus(ObjectAt(2.0, 2.0), 103.1);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  const JobStep detour = core.NextJobStep(103.1);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_DOUBLE_EQ(detour.goal.x, 2.0);
  EXPECT_EQ(detour.area_id, cut.area_id);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_TRUE(core.FollowerActive());
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  const JobStep piece = core.NextJobStep(110);
  ASSERT_EQ(piece.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(piece.start_index, 2u);
  EXPECT_EQ(piece.path.poses.size(), 5u);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_EQ(core.RobotState().current_path, 1);
  // The next piece follows on without poses left out: no detour.
  EXPECT_EQ(core.NextJobStep(120).kind, JobStep::Kind::kFollow);
}

TEST(LogicAvoid, APieceEndsBeforeItsPathAndTheNextOneComesAfterADetour) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 1, 3}, {1, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  const JobStep first = core.NextJobStep(104);
  ASSERT_EQ(first.kind, JobStep::Kind::kFollow);
  // The piece ends at pose 3.
  EXPECT_EQ(first.path.poses.size(), 4u);
  core.OnLegEnded(LegEnd::kDone, 3, Reason("DONE", ""));
  EXPECT_EQ(core.RobotState().current_path, 0);
  const JobStep detour = core.NextJobStep(110);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_EQ(core.RobotState().current_path, 1);
  EXPECT_DOUBLE_EQ(detour.goal.x, 2.0);
}

TEST(LogicAvoid, WithoutAWayWithTheBladeOnTheDetourGoesWithoutIt) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 1, 3}, {1, 2, 4}}));
  JobStep detour = core.NextJobStep(103.1);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_FALSE(detour.area_id.empty());
  EXPECT_TRUE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  EXPECT_FALSE(core.BladeWanted());
  detour = core.NextJobStep(103.2);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_TRUE(detour.area_id.empty());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.Circles().size(), 1u);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(103.3).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 3, Reason("DONE", ""));
  // The next one is asked for with the blade on again.
  EXPECT_EQ(core.RobotState().pause_reason, "");
  detour = core.NextJobStep(103.4);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_FALSE(detour.area_id.empty());
}

TEST(LogicAvoid, ADetourWhoseWayTakesLongGoesWithoutTheBlade) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  EXPECT_TRUE(core.BladeWanted());
  core.OnWayLate();
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  EXPECT_EQ(core.NextJobStep(110).kind, JobStep::Kind::kFollow);
}

TEST(LogicAvoid, ALateNoWayForTheDetourAsksForOneWithoutTheBlade) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnWayLate();
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  EXPECT_EQ(core.Circles().size(), 1u);
  const JobStep detour = core.NextJobStep(110);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_TRUE(detour.area_id.empty());
}

TEST(LogicAvoid, APersonOrAnimalIsWaitedFor) {
  for (const char* kind : {"PERSON", "ANIMAL"}) {
    TestCore core = Avoiding();
    StandBefore(core, 100, ObjectAt(2.0, 2.0, 7, kind));
    for (double t = 103; t < 400; t += 10) {
      core.OnObstacleStatus(ObjectAt(2.0, 2.0, 7, kind), t);
      EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone) << kind;
    }
    EXPECT_EQ(core.RobotState().state, "PAUSED");
  }
}

TEST(LogicAvoid, WhatChangedWhileThePlannerCutIsNotDrivenAround) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  // A person steps into the stop zone while the planner cuts.
  ObstacleSample both = ObjectAt(2.0, 2.0);
  both.tracks.push_back(ObjectAt(2.0, 2.5, 8, "PERSON").tracks[0]);
  core.OnObstacleStatus(both, 103.05);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kNone);
  // Once the person is gone the object alone is asked for again.
  core.OnObstacleStatus(ObjectAt(2.0, 2.0), 103.2);
  EXPECT_EQ(core.NextJobStep(103.2).kind, JobStep::Kind::kCut);
}

TEST(LogicAvoid, WithoutAWayOrACutOfThePlannerItWaitsLikeStop) {
  CutAnswer missing;
  missing.code = "PLANNER_MISSING";
  for (const CutAnswer& answer : {missing, Pieces({})}) {
    TestCore core = Avoiding();
    StandBefore(core, 100, ObjectAt(2.0, 2.0));
    ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
    core.OnCutAnswer(answer);
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    EXPECT_TRUE(core.Circles().empty());
    // Not asked again in this hold.
    core.OnObstacleStatus(ObjectAt(2.0, 2.0), 110);
    EXPECT_EQ(core.NextJobStep(110).kind, JobStep::Kind::kNone);
    EXPECT_FALSE(core.BladeWanted());
  }
}

TEST(LogicAvoid, ASearchLimitIsAskedOnceMore) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  CutAnswer limit;
  limit.code = "SEARCH_LIMIT";
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(limit);
  ASSERT_EQ(core.NextJobStep(103.5).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(limit);
  EXPECT_EQ(core.NextJobStep(104).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicAvoid, ACircleSeenFreeCutsThePlanAnewAndWithoutCirclesItIsMowedAsItIs) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  // Its place seen free while the piece is mowed.
  ASSERT_EQ(core.NextJobStep(104).kind, JobStep::Kind::kFollow);
  core.OnObstacleStatus(ObjectAt(2.0, 2.0), 104.1);
  core.OnObstacleStatus(kFree, 105);
  EXPECT_TRUE(core.Circles().empty());
  core.TakeObstacleNotes();
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // No circle left: the second path whole, from its start.
  const JobStep next = core.NextJobStep(106);
  ASSERT_EQ(next.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(next.start_index, 0u);
  EXPECT_EQ(next.path.poses.size(), 5u);
}

TEST(LogicAvoid, NothingOfThePlanLeftEndsTheArea) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(104).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // The second path lies behind the circle: left out, the job goes on with the next area or ends.
  const JobStep next = core.NextJobStep(110);
  EXPECT_NE(next.kind, JobStep::Kind::kFollow);
}

TEST(LogicAvoid, ACutAnewThatLeavesNothingSkipsTheRestOfTheAreaWithAReason) {
  TestCore core = Avoiding();
  ObstacleSample two = ObjectAt(2.0, 2.0);
  two.tracks.push_back(ObjectAt(2.0, 2.6, 8).tracks[0]);
  StandBefore(core, 100, two);
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(104).kind, JobStep::Kind::kFollow);
  // The first one ends in view, the second stays: the plan is cut anew by its circle alone.
  core.OnObstacleStatus(two, 104.1);
  core.OnObstacleStatus(ObjectAt(2.0, 2.6, 8), 105);
  ASSERT_EQ(core.Circles().size(), 1u);
  core.TakeObstacleNotes();
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  const JobStep cut = core.NextJobStep(106);
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  EXPECT_EQ(cut.circles.size(), 1u);
  core.TakeEvents();
  core.OnCutAnswer(Pieces({}));
  const auto events = core.TakeEvents();
  const Event* skipped = Find(events, "AREA_SKIPPED");
  ASSERT_TRUE(skipped);
  EXPECT_EQ(skipped->details["reason"], "OBSTACLES_COVER_REST");
  EXPECT_EQ(skipped->details["severity"], "warning");
  EXPECT_GT(skipped->details["left_out"].get<double>(), 0.0);
  EXPECT_NE(core.NextJobStep(107).kind, JobStep::Kind::kFollow);
}

TEST(LogicAvoid, ADetourThePlannerRefusesForItsGoalIsNoFaultEither) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, NoWay());
  ASSERT_EQ(core.NextJobStep(103.2).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kFailed, 0, NoWay());
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

// The other places lie within the piece of the cut the job is in, then at the start of the next one; the mower never
// goes on along the stretch the cut left out for the object.
TEST(LogicAvoid, WithoutAWayToItsPlaceTheJobKeepsToThePiecesOfTheCut) {
  for (const bool on_the_gap : {false, true}) {
    LogicConfig config;
    config.mow_with_blade = true;
    TestCore core = Ready(config);
    core.SetBodyWidth(0.4);
    core.SetObstacleMode(3, 3);
    ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
    core.OnJobPlanned({LongLane(2, 81), LongLane(3, 81)}, "fp");
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
    core.OnPose(PoseAt(4, 2));
    core.OnJobProgress(12);
    StandBefore(core, 100, ObjectAt(4.5, 2));
    ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
    core.OnCutAnswer(Pieces({{0, 20, 40}, {1, 0, 80}}));
    ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
    core.OnPose(PoseAt(6, 2));
    core.OnLegEnded(LegEnd::kDone, 0, Reason());
    ASSERT_EQ(core.NextJobStep(110).kind, JobStep::Kind::kFollow);
    const size_t index = on_the_gap ? 20 : 30;
    core.OnJobProgress(index);
    core.OnLegEnded(LegEnd::kFailed, index, Reason("INVALID", "The follower refused the path"));
    core.OnPose(on_the_gap ? PoseAt(5.3, 2) : PoseAt(9, 5));
    ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
    core.TakeEvents();
    if (on_the_gap) {
      EXPECT_DOUBLE_EQ(Refused(core), 6);
      EXPECT_DOUBLE_EQ(Refused(core), 8);
      continue;
    }
    for (const double x : {8.5, 6.5, 10.5}) EXPECT_DOUBLE_EQ(Refused(core), x);
    const JobStep next = core.NextJobStep(120);
    ASSERT_EQ(next.kind, JobStep::Kind::kApproach);
    EXPECT_DOUBLE_EQ(next.goal.x, 1);
    EXPECT_DOUBLE_EQ(next.goal.y, 3);
    core.OnPose(PoseAt(1, 3));
    core.OnLegEnded(LegEnd::kDone, 0, Reason());
    const auto events = core.TakeEvents();
    const Event* left = Find(events, "PIECE_LEFT_OUT");
    ASSERT_TRUE(left);
    EXPECT_EQ(left->details["first"], 30);
    EXPECT_EQ(left->details["last"], 40);
    const JobStep on = core.NextJobStep(120.1);
    ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
    EXPECT_EQ(on.start_index, 0u);
    EXPECT_EQ(core.RobotState().current_path, 1);
  }
}

TEST(LogicAvoid, ADetourWithoutAWayStopsAtTheObjectUntilItGoes) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 2, 4}}));
  ASSERT_EQ(core.NextJobStep(103.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  // Nor one over the drivable areas with the blade off.
  ASSERT_EQ(core.NextJobStep(103.2).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  // No piece is left out silently: the circles go, and the object holds the mower again.
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_EQ(core.RobotState().current_path, 0);
  const JobStep next = core.NextJobStep(104);
  EXPECT_NE(next.kind, JobStep::Kind::kDetour);
  core.OnObstacleStatus(ObjectAt(2.0, 2.0), 104.1);
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  for (double t = 104.2; t < 110; t += 0.1) {
    core.OnObstacleStatus(ObjectAt(2.0, 2.0), t);
    EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone) << t;
  }
}

// Held on the first of two lanes joined by a turn, 0.2 m apart, by an object at that turn: the detour leads to the
// second lane, so near that the pose the mower got to on the first one is within reach as well.
TestCore AtTheTurn() {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.SetObstacleMode(3, 3);
  JobPath both = LongLane(2, 17);
  JobPath back = LongLane(2.2, 17);
  std::reverse(back.poses.begin(), back.poses.end());
  both.poses.insert(both.poses.end(), back.poses.begin(), back.poses.end());
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({both}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(4.0, 2));
  core.OnJobProgress(12);
  StandBefore(core, 100, ObjectAt(4.8, 2.1));
  EXPECT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 21, 33}}));
  const JobStep detour = core.NextJobStep(103.1);
  EXPECT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_NEAR(detour.goal.y, 2.2, 1e-9);
  return core;
}

// What a cut leaves out is never driven after all, the blade on, towards what it goes around.
TEST(LogicAvoid, AfterACutItGoesOnBehindWhatIsLeftOutEvenWithoutTheDetour) {
  // Paused as the detour ends.
  TestCore paused = AtTheTurn();
  paused.OnPose(PoseAt(4.0, 2.2));
  ASSERT_EQ(paused.OnAction("mowing.pause"), ActionResult::kDone);
  paused.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(paused.OnAction("mowing.continue"), ActionResult::kDone);
  JobStep on = paused.NextJobStep(104);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 21u);
  // No way for the detour, neither with the blade nor without.
  TestCore barred = AtTheTurn();
  barred.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  ASSERT_EQ(barred.NextJobStep(103.2).kind, JobStep::Kind::kDetour);
  barred.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  EXPECT_TRUE(barred.Circles().empty());
  on = barred.NextJobStep(104);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 21u);
}

TEST(LogicAvoid, AHoldOnTheWayToALaneIsWaitedFor) {
  TestCore core = Avoiding();
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  core.OnPose(PoseAt(-3, -3));
  ASSERT_EQ(core.NextJobStep(99).kind, JobStep::Kind::kApproach);
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  for (double t = 103; t < 106; t += 0.1) {
    core.OnObstacleStatus(ObjectAt(2.0, 2.0), t);
    EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone) << t;
  }
}

TEST(LogicAvoid, CirclesCountWithinMowingOnly) {
  TestCore core = Avoiding();
  StandBefore(core, 100, ObjectAt(2.0, 2.0));
  ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  ASSERT_EQ(core.Circles().size(), 1u);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  EXPECT_TRUE(core.Circles().empty());
}

TEST(LogicAvoid, PiecesThatDoNotFitThePlanCountAsNoCut) {
  for (const auto& pieces : std::vector<std::vector<JobPiece>>{
           {{0, 3, 5}}, {{0, 0, 4}}, {{0, 3, 4}, {0, 4, 4}}, {{1, 0, 4}, {0, 2, 4}}, {{2, 0, 4}}, {{0, 2, 3}}}) {
    TestCore core = Avoiding();
    StandBefore(core, 100, ObjectAt(2.0, 2.0));
    ASSERT_EQ(core.NextJobStep(103).kind, JobStep::Kind::kCut);
    core.OnCutAnswer(Pieces(pieces));
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    EXPECT_TRUE(core.Circles().empty());
  }
}

namespace {

HardwareSnapshot HealthyAt(double t, bool dock_contact = false) {
  HardwareSnapshot hw = Healthy();
  hw.dock_contact = dock_contact;
  hw.time_s = t;
  return hw;
}

HardwareSnapshot BumpedAt(double t, int reason = kEmergencyCollision) {
  HardwareSnapshot hw = HealthyAt(t);
  hw.emergency = true;
  hw.emergency_reason = kEmergencyLatch | reason;
  return hw;
}

// 0.5 m of good poses along +x up to (x, 2).
void DriveTo(TestCore& core, double x) {
  for (double at = x - 0.5; at < x + 1e-9; at += 0.02) core.OnPose(PoseAt(at, 2));
}

// Mowing on the first lane at (2, 2) with the body of the Tron, the last report of the hardware 0.1 s before t.
TestCore OnTheLane(double t = 50.0) {
  TestCore core = Following();
  core.SetTurningRadius(0.623);
  core.SetBodyWidth(0.47);
  DriveTo(core, 2.0);
  core.OnJobProgress(2);
  core.OnHardwareStatus(HealthyAt(t - 0.1));
  core.TakeEvents();
  core.TakeNotices();
  return core;
}

// The bumper stops the mower at t; the circle is there 1 s later.
void Bump(TestCore& core, double t) {
  core.OnHardwareStatus(BumpedAt(t));
  core.OnLegEnded(LegEnd::kEmergency, 2, Reason("EMERGENCY", ""));
  core.OnTick(t + 1.0);
}

// Released at t, and the user lets it go on.
void Continue(TestCore& core, double t) {
  core.OnHardwareStatus(HealthyAt(t));
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
}

}  // namespace

TEST(LogicBump, AHitOnALaneLeavesACircleThePlanIsCutByAfterContinue) {
  TestCore core = OnTheLane();
  core.OnHardwareStatus(BumpedAt(50.0));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnLegEnded(LegEnd::kEmergency, 2, Reason("EMERGENCY", ""));
  core.TakeEvents();
  core.OnTick(50.9);
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_EQ(Find(core.TakeEvents(), "OBSTACLE_BUMPED"), nullptr);
  core.OnTick(51.0);
  const auto events = core.TakeEvents();
  const Event* bumped = Find(events, "OBSTACLE_BUMPED");
  ASSERT_NE(bumped, nullptr);
  EXPECT_NEAR(bumped->details.at("keep_out_x").get<double>(), 2.938, 1e-9);
  EXPECT_NEAR(bumped->details.at("keep_out_y").get<double>(), 2.0, 1e-9);
  EXPECT_NEAR(bumped->details.at("keep_out_r").get<double>(), 0.535, 1e-9);
  ASSERT_EQ(core.Circles().size(), 1u);
  core.OnTick(52.0);
  EXPECT_EQ(Find(core.TakeEvents(), "OBSTACLE_BUMPED"), nullptr);
  // Released: nothing by itself; continue cuts the plan by the circle and drives around it.
  core.OnHardwareStatus(HealthyAt(60.0));
  EXPECT_EQ(core.NextJobStep(60).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep cut = core.NextJobStep(61);
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  ASSERT_EQ(cut.circles.size(), 1u);
  EXPECT_NEAR(cut.circles[0].pass_r, 0.235, 1e-9);
  EXPECT_EQ(cut.start_index, 2u);
  // The rest of the lane lies in and behind the circle: the next path is what is left.
  core.OnCutAnswer(Pieces({{1, 0, 4}}));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  const JobStep detour = core.NextJobStep(61.1);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_DOUBLE_EQ(detour.goal.x, 1.0);
  EXPECT_EQ(core.Circles().size(), 1u);
}

TEST(LogicBump, BothSidesOfTheBumperAreOneHit) {
  // The board of the NX60i reports a hit straight ahead with COLLISION_MULTIPLE alone.
  TestCore core = OnTheLane();
  core.OnHardwareStatus(BumpedAt(50.0, kEmergencyCollisionMultiple));
  core.OnLegEnded(LegEnd::kEmergency, 2, Reason("EMERGENCY", ""));
  // The side that stays pressed longer is no second hit, whose circle would come later.
  core.OnHardwareStatus(BumpedAt(50.3, kEmergencyCollision));
  core.OnTick(51.0);
  EXPECT_EQ(core.Circles().size(), 1u);
}

TEST(LogicBump, TheStatusMayComeAfterTheDriveWasStopped) {
  // The follower told of the emergency first.
  TestCore core = OnTheLane();
  core.OnLegEnded(LegEnd::kEmergency, 2, Reason("EMERGENCY", ""));
  ASSERT_EQ(core.RobotState().state, "PAUSED");
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnTick(51.0);
  EXPECT_EQ(core.Circles().size(), 1u);
  // Half a second after the mower drove last it is no hit of a drive any more.
  core = OnTheLane();
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  core.OnHardwareStatus(BumpedAt(50.5));
  core.OnTick(51.5);
  EXPECT_TRUE(core.Circles().empty());
}

TEST(LogicBump, NoCircleWhereTheMowerDidNotDriveByItself) {
  // Standing in IDLE.
  TestCore core = Ready();
  core.SetTurningRadius(0.623);
  core.SetBodyWidth(0.47);
  DriveTo(core, 2.0);
  core.OnHardwareStatus(HealthyAt(49.9));
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnTick(51.0);
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_EQ(Find(core.TakeEvents(), "OBSTACLE_BUMPED"), nullptr);
  // The first report after a start: latched before.
  LogicConfig config;
  TestCore fresh{config};
  fresh.SetTurningRadius(0.623);
  fresh.SetBodyWidth(0.47);
  DriveTo(fresh, 2.0);
  fresh.OnHardwareStatus(BumpedAt(50.0));
  fresh.OnTick(51.0);
  EXPECT_TRUE(fresh.Circles().empty());
  // The bumper stays pressed, or another reason comes beside it: one hit.
  core = OnTheLane();
  Bump(core, 50.0);
  auto more = BumpedAt(52.0);
  more.emergency_reason |= kEmergencyLift;
  core.OnHardwareStatus(more);
  core.OnTick(53.0);
  EXPECT_EQ(core.Circles().size(), 1u);
}

TEST(LogicBump, WithoutAGoodPoseOrForwardsNoCircleAndALineTellsWhy) {
  // The position too coarse at the hit.
  TestCore core = OnTheLane();
  core.OnPose(PoseAt(2.0, 2, 0.5f));
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnTick(51.0);
  EXPECT_TRUE(core.Circles().empty());
  auto lines = core.TakeNotices();
  EXPECT_TRUE(std::any_of(lines.begin(), lines.end(),
                          [](const std::string& line) { return line.find("bumper") != std::string::npos; }));
  // A jump of the position ends the trail.
  core = OnTheLane();
  core.OnPositionJump(2.0, 2.0, 0.4, false);
  core.OnPose(PoseAt(2.0, 2));
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnTick(51.0);
  EXPECT_TRUE(core.Circles().empty());
  // Turned on the spot since it drove.
  core = OnTheLane();
  auto turned = PoseAt(2.0, 2);
  turned.heading = 1.0;
  core.OnPose(turned);
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnTick(51.0);
  EXPECT_TRUE(core.Circles().empty());
}

TEST(LogicBump, TheCirclesStayAfterTheSessionAndGoOnTheStation) {
  TestCore core = OnTheLane();
  Bump(core, 50.0);
  ASSERT_EQ(core.Circles().size(), 1u);
  core.OnHardwareStatus(HealthyAt(60.0));
  EXPECT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  EXPECT_EQ(core.RobotState().state, "IDLE");
  core.OnTick(4000.0);
  EXPECT_EQ(core.Circles().size(), 1u);
  core.TakeNotices();
  core.OnHardwareStatus(HealthyAt(4001.0, true));
  EXPECT_TRUE(core.Circles().empty());
  const auto lines = core.TakeNotices();
  EXPECT_TRUE(std::any_of(lines.begin(), lines.end(),
                          [](const std::string& line) { return line.find("bumper") != std::string::npos; }));
}

TEST(LogicBump, WithoutACutOrAWayAroundTheCirclesGoAndTheMowerWaitsForTheUser) {
  const auto no_way_around = [](TestCore& core) {
    EXPECT_TRUE(core.Circles().empty());
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    EXPECT_EQ(core.RobotState().pause_reason, "NO_WAY_AROUND");
    EXPECT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
    return core.NextJobStep(70);
  };
  // The planner cannot cut the plan.
  TestCore core = OnTheLane();
  Bump(core, 50.0);
  Continue(core, 60.0);
  ASSERT_EQ(core.NextJobStep(61).kind, JobStep::Kind::kCut);
  CutAnswer failed;
  failed.code = "NO_WAY";
  core.OnCutAnswer(failed);
  // Continue mows the plan as it is.
  JobStep step = no_way_around(core);
  EXPECT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(step.start_index, 2u);
  EXPECT_EQ(step.path.poses.size(), 5u);
  // No way around the circle to the next piece.
  core = OnTheLane();
  Bump(core, 50.0);
  Continue(core, 60.0);
  ASSERT_EQ(core.NextJobStep(61).kind, JobStep::Kind::kCut);
  // The rest of the lane lies in and behind the circle: the next path is what is left.
  core.OnCutAnswer(Pieces({{1, 0, 4}}));
  ASSERT_EQ(core.RobotState().state, "MOWING");
  ASSERT_EQ(core.Circles().size(), 1u);
  ASSERT_EQ(core.NextJobStep(61.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  ASSERT_EQ(core.NextJobStep(61.2).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  // Continue asks for the way to the piece again, without the circle.
  step = no_way_around(core);
  EXPECT_EQ(step.kind, JobStep::Kind::kApproach);
  EXPECT_DOUBLE_EQ(step.goal.x, 1.0);
}

// The bumper at the turn between two lanes: after the pause for want of a way around it the mower goes on behind it.
TEST(LogicBump, WithoutAWayAroundItNeverGoesOnBeforeWhatWasHit) {
  TestCore core = Ready();
  core.SetTurningRadius(0.623);
  core.SetBodyWidth(0.47);
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  JobPath both = LongLane(2, 9);
  JobPath back = LongLane(2.2, 9);
  std::reverse(back.poses.begin(), back.poses.end());
  both.poses.insert(both.poses.end(), back.poses.begin(), back.poses.end());
  core.OnJobPlanned({both}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  DriveTo(core, 2.0);
  core.OnJobProgress(4);
  core.OnHardwareStatus(HealthyAt(49.9));
  core.OnHardwareStatus(BumpedAt(50.0));
  core.OnLegEnded(LegEnd::kEmergency, 4, Reason("EMERGENCY", ""));
  core.OnTick(51.0);
  ASSERT_EQ(core.Circles().size(), 1u);
  Continue(core, 60.0);
  ASSERT_EQ(core.NextJobStep(61).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 13, 17}}));
  for (const double t : {61.1, 61.2}) {
    ASSERT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kDetour);
    core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  }
  ASSERT_EQ(core.RobotState().pause_reason, "NO_WAY_AROUND");
  ASSERT_EQ(core.OnAction("mowing.continue"), ActionResult::kDone);
  const JobStep on = core.NextJobStep(70);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 13u);
}

TEST(LogicBump, AnApproachWithoutAWayForgetsTheCircles) {
  TestCore core = OnTheLane();
  Bump(core, 50.0);
  Continue(core, 60.0);
  ASSERT_EQ(core.NextJobStep(61).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 2, 4}, {1, 0, 4}}));
  ASSERT_EQ(core.NextJobStep(61.1).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(62).kind, JobStep::Kind::kFollow);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  // The next path starts 1 m back: an approach, past the circle kept.
  ASSERT_EQ(core.NextJobStep(63).kind, JobStep::Kind::kApproach);
  ASSERT_EQ(core.Circles().size(), 1u);
  // 1 m from where the emergency was released a drive-on is allowed again, the circle keeps it off what was hit.
  core.OnPose(PoseAt(1.0, 4.0));
  ASSERT_TRUE(core.DriveOnAllowed());
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("NO_WAY", "no way"));
  EXPECT_TRUE(core.Circles().empty());
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "NO_WAY_AROUND");
  // Without the circle nothing does: the lock stands anew from here.
  EXPECT_FALSE(core.DriveOnAllowed());
}

namespace {

// Following the first lane, stuck at its third pose (x 2): the follower ended the path with code.
TestCore StuckAt(LogicConfig config = LogicConfig{}, const std::string& code = "WHEELS_SLIPPING",
                 std::function<void(TestCore&)> before = {}) {
  config.mow_with_blade = true;
  TestCore core = Following(config);
  if (before) before(core);
  core.OnPose(PoseAt(2, 2));
  core.OnJobProgress(2);
  core.OnLegEnded(LegEnd::kFailed, 2, Reason(code, "the wheels drove 1.00 m while the mower got nowhere for 10.0 s"));
  return core;
}

// The follower's ways to get unstuck 0.3 m (WaysOut with stuck_m): back, the arc to the left, to the right.
StuckWaysAnswer Ways(std::vector<EscapeWay> ways = {{-0.3, 0}, {0.3, 2}, {0.3, -2}}) {
  StuckWaysAnswer answer;
  answer.ok = true;
  answer.ways = std::move(ways);
  return answer;
}

// The question for the ways at now_s, asked for kBackSettle before unless a test asked earlier (the pose settles
// first), answered with answer.
JobStep AskWays(TestCore& core, double now_s = 0, const StuckWaysAnswer& answer = Ways()) {
  core.NextJobStep(now_s - kBackSettle);
  const JobStep ask = core.NextJobStep(now_s);
  EXPECT_EQ(ask.kind, JobStep::Kind::kStuckWays);
  core.OnStuckWays(answer);
  return ask;
}

// The leg backwards at now_s after the way back came.
JobStep TakeBack(TestCore& core, double now_s = 0, const StuckWaysAnswer& answer = Ways()) {
  AskWays(core, now_s, answer);
  const JobStep step = core.NextJobStep(now_s);
  EXPECT_EQ(step.kind, JobStep::Kind::kBack);
  return step;
}

}  // namespace

TEST(LogicMowing, StuckBeforeItsPlaceItGoesOnFromWhereItGotTo) {
  TestCore core = StoppedAt({Outline(2, 81), LongLane(3)}, 20, 3.55, 2);
  EXPECT_EQ(OnFromBefore(core).start_index, 10u);
  core.OnPose(PoseAt(4, 2));
  core.OnJobProgress(12);
  core.OnLegEnded(LegEnd::kFailed, 12, Reason("WHEELS_SLIPPING", "the wheels drove"));
  TakeBack(core, 10);
  core.OnPose(PoseAt(3.7, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason());
  const JobStep on = core.NextJobStep(20);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 12u);
  EXPECT_EQ(core.RobotState().current_path_index, 20);
}

TEST(LogicMowing, TheWayBackIsLaidFromWhereThePoseSettled) {
  // Wheels that slip run the pose ahead of the GPS (the simulation, 07.12.: by 0.36 m): stuck at x 2 by the estimate,
  // the localization sets it back to 1.64 right after. The ways are asked for from there, the leg goes 0.3 m back
  // from there, not from the estimate.
  TestCore core = StuckAt();
  EXPECT_EQ(core.NextJobStep(10.0).kind, JobStep::Kind::kNone);
  core.OnPose(PoseAt(1.64, 2));
  EXPECT_EQ(core.NextJobStep(10.0 + kBackSettle - 0.1).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_FALSE(core.BladeWanted());
  const JobStep ask = core.NextJobStep(10.0 + kBackSettle);
  ASSERT_EQ(ask.kind, JobStep::Kind::kStuckWays);
  EXPECT_NEAR(ask.goal.x, 1.64, 1e-9);
  EXPECT_NEAR(ask.goal.heading, 0.0, 1e-9);
  // Asked once, nothing while the answer is on its way.
  EXPECT_EQ(core.NextJobStep(10.0 + kBackSettle + 1).kind, JobStep::Kind::kNone);
  core.OnStuckWays(Ways());
  const JobStep back = core.NextJobStep(10.0 + kBackSettle + 1);
  ASSERT_EQ(back.kind, JobStep::Kind::kBack);
  EXPECT_NEAR(back.path.poses.front().x, 1.64, 1e-9);
  EXPECT_NEAR(back.path.poses.back().x, 1.34, 1e-9);
}

TEST(LogicMowing, AStuckPathBacksOutStraightWithTheBladeOffThenGoesOn) {
  TestCore core = StuckAt();
  EXPECT_EQ(core.RobotState().state, "MOWING");
  // STUCK once the way is known.
  EXPECT_FALSE(Find(core.TakeEvents(), "STUCK"));
  // The blade is off backwards, also before the leg goes out.
  EXPECT_FALSE(core.BladeWanted());
  const JobStep back = TakeBack(core);
  const auto events = core.TakeEvents();
  const Event* stuck = Find(events, "STUCK");
  ASSERT_TRUE(stuck);
  EXPECT_EQ(stuck->details["reason"], "WHEELS_SLIPPING");
  EXPECT_EQ(stuck->details["escape_way"], "back");
  EXPECT_EQ(stuck->details["try"], 1);
  EXPECT_EQ(stuck->details["tries"], 2);
  EXPECT_EQ(stuck->details["severity"], "info");
  EXPECT_EQ(stuck->details["resume"], "auto");
  EXPECT_FALSE(Find(events, "STATE"));
  ASSERT_GE(back.path.poses.size(), 4u);
  EXPECT_NEAR(back.path.poses.front().x, 2.0, 1e-9);
  EXPECT_NEAR(back.path.poses.back().x, 1.7, 1e-9);
  for (const JobPose& pose : back.path.poses) {
    EXPECT_NEAR(pose.y, 2.0, 1e-9);
    EXPECT_NEAR(pose.heading, 0.0, 1e-9);
  }
  for (size_t i = 1; i < back.path.poses.size(); ++i) {
    EXPECT_LE(back.path.poses[i - 1].x - back.path.poses[i].x, kBackSpacing + 1e-9);
  }
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  core.OnPose(PoseAt(1.7, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  // On along the lane from the pose it got to, the blade on again.
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 2u);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicMowing, AfterBackingOutThePathGoesOnFromBesideTheMower) {
  // Stuck 0.4 m past the pose it got to, backed out to 0.1 m past it: never back to that pose over the areas.
  LogicConfig config;
  config.approach_distance = 0.05;
  TestCore core = Following(config);
  core.OnPose(PoseAt(2.4, 2));
  core.OnJobProgress(2);
  core.OnLegEnded(LegEnd::kFailed, 2, Reason("WHEELS_SLIPPING", "the wheels drove"));
  TakeBack(core);
  core.OnPose(PoseAt(2.1, 2.01));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  const JobStep on = core.NextJobStep(0);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 2u);
  EXPECT_NEAR(on.path.poses[2].x, 2.1, 1e-9);
  EXPECT_NEAR(on.path.poses[2].y, 2.0, 1e-9);
  EXPECT_NEAR(on.path.poses[3].x, 2.5, 1e-9);
  // Only right after backing out: a pause and continue drives to the pose it got to as before.
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
}

TEST(LogicMowing, AStuckPathWithoutTurningWheelsBacksOutAsWell) {
  TestCore core = StuckAt(LogicConfig{}, "TIMEOUT");
  TakeBack(core);
  EXPECT_EQ(Find(core.TakeEvents(), "STUCK")->details["reason"], "TIMEOUT");
}

TEST(LogicMowing, WithoutRoomBehindTheFirstTryTakesTheFreerArcTheBladeOff) {
  TestCore core = StuckAt();
  // The follower found no room behind (a hard edge), the arc to the right freer than the one to the left.
  AskWays(core, 0, Ways({{0.3, -2}, {0.3, 2}}));
  const auto events = core.TakeEvents();
  const Event* stuck = Find(events, "STUCK");
  ASSERT_TRUE(stuck);
  EXPECT_EQ(stuck->details["escape_way"], "right");
  EXPECT_EQ(stuck->details["try"], 1);
  EXPECT_FALSE(core.BladeWanted());
  const JobStep arc = core.NextJobStep(0);
  ASSERT_EQ(arc.kind, JobStep::Kind::kEscape);
  EXPECT_NEAR(arc.path.poses.front().x, 2.0, 1e-9);
  EXPECT_LT(arc.path.poses.back().heading, -0.5);
  EXPECT_LT(arc.path.poses.back().y, 2.0);
  EXPECT_GT(arc.path.poses.back().x, 2.0);
  EXPECT_FALSE(core.BladeWanted());
  const JobPose& end = arc.path.poses.back();
  PoseSnapshot there = PoseAt(end.x, end.y);
  there.heading = end.heading;
  core.OnPose(there);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  // Back to the path with an approach, the blade off, though within approach_distance of it; no second STUCK and
  // never REVERSING_WITHOUT_SIGHT.
  const JobStep approach = core.NextJobStep(0);
  ASSERT_EQ(approach.kind, JobStep::Kind::kApproach);
  EXPECT_NEAR(approach.goal.x, 2.0, 1e-9);
  EXPECT_FALSE(core.BladeWanted());
  const auto after = core.TakeEvents();
  EXPECT_FALSE(Find(after, "STUCK"));
  EXPECT_FALSE(Find(after, "REVERSING_WITHOUT_SIGHT"));
  // A pause on the way keeps the approach due.
  core.OnLegEnded(LegEnd::kCanceled, 0, Reason("CANCELED", ""));
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnPose(PoseAt(2.0, 2.0));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
}

// Along the path to its place the mower would get stuck there again.
TEST(LogicMowing, AfterGettingFreeAheadNoWayLeadsOverWhereItGotStuck) {
  TestCore core = Ready();
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Outline(2, 81), LongLane(3)}, "fp");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(6, 2));
  core.OnLegEnded(LegEnd::kFailed, 20, Reason("WHEELS_SLIPPING", "The wheels turn, the mower does not"));
  AskWays(core, 0, Ways({{0.3, -2}}));
  const JobStep arc = core.NextJobStep(0);
  ASSERT_EQ(arc.kind, JobStep::Kind::kEscape);
  const JobPose& end = arc.path.poses.back();
  PoseSnapshot there = PoseAt(end.x, end.y);
  there.heading = end.heading;
  core.OnPose(there);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  EXPECT_DOUBLE_EQ(Refused(core), 6);
  EXPECT_DOUBLE_EQ(core.NextJobStep(0).goal.x, 8);
}

TEST(LogicMowing, TheSecondTryTakesTheFreerArcElseBack) {
  for (const bool arcs : {true, false}) {
    TestCore core = StuckAt();
    TakeBack(core);
    core.OnPose(PoseAt(1.7, 2));
    core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
    core.TakeEvents();
    core.OnPose(PoseAt(2.05, 2));
    core.OnLegEnded(LegEnd::kFailed, 2, Reason("WHEELS_SLIPPING", "the wheels drove"));
    AskWays(core, 0, arcs ? Ways({{-0.3, 0}, {0.3, 2}, {0.3, -2}}) : Ways({{-0.3, 0}}));
    const auto stuck_events = core.TakeEvents();
    const Event* stuck = Find(stuck_events, "STUCK");
    ASSERT_TRUE(stuck);
    EXPECT_EQ(stuck->details["try"], 2);
    EXPECT_EQ(stuck->details["escape_way"], arcs ? "left" : "back");
    EXPECT_EQ(core.NextJobStep(0).kind, arcs ? JobStep::Kind::kEscape : JobStep::Kind::kBack);
    EXPECT_FALSE(core.BladeWanted());
  }
}

TEST(LogicMowing, NoRoomToGetFreePausesForTheUser) {
  for (const bool ok : {true, false}) {
    TestCore core = StuckAt();
    StuckWaysAnswer answer = Ways({});
    answer.ok = ok;
    answer.message = ok ? "" : "no answer from the follower in 5 s";
    AskWays(core, 0, answer);
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    const auto events = core.TakeEvents();
    EXPECT_FALSE(Find(events, "STUCK"));
    const Event* state = Find(events, "STATE");
    ASSERT_TRUE(state);
    EXPECT_EQ(state->details["reason"], "WHEELS_SLIPPING");
    EXPECT_EQ(state->details["escape_result"], "none");
    EXPECT_EQ(state->details["resume"], "user");
    const std::string text = ok ? "no room to get free" : "no ways to get free (no answer";
    EXPECT_NE(state->details["message"].get<std::string>().find(text), std::string::npos);
    EXPECT_FALSE(core.BladeWanted());
    EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  }
}

TEST(LogicMowing, WaysLongerThanTheDistanceOrNoNumberAreNotTaken) {
  TestCore core = StuckAt();
  AskWays(core, 0, Ways({{-0.6, 0}, {std::nan(""), 0}, {0.3, std::nan("")}, {0.3, 2}}));
  EXPECT_EQ(Find(core.TakeEvents(), "STUCK")->details["escape_way"], "left");
  // An answer that comes again or late changes nothing.
  core.OnStuckWays(Ways());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
}

TEST(LogicMowing, GettingFreeOnAnArcThatFailsPauses) {
  TestCore core = StuckAt();
  AskWays(core, 0, Ways({{0.3, 2}}));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
  core.TakeEvents();
  // Part of the way along the arc.
  core.OnPose(PoseAt(2.1, 2.02));
  core.OnLegEnded(LegEnd::kFailed, 0, Reason("WHEELS_SLIPPING", "the wheels drove"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto state_events = core.TakeEvents();
  const Event* state = Find(state_events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["reason"], "WHEELS_SLIPPING");
  EXPECT_EQ(state->details["escape_way"], "left");
  EXPECT_EQ(state->details["escape_result"], "failed");
  // Continued by the user: back onto the path by an approach, the blade off, though it is near.
  core.OnAction("mowing.continue");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, StuckAgainAtThePlaceAfterTheTriesPauses) {
  TestCore core = StuckAt();
  for (int done = 1; done <= 2; ++done) {
    // Back both times: the second try has no arc.
    TakeBack(core, 0, done == 1 ? Ways() : Ways({{-0.3, 0}}));
    EXPECT_EQ(Find(core.TakeEvents(), "STUCK")->details["try"], done);
    core.OnPose(PoseAt(1.7, 2));
    core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
    core.TakeEvents();
    core.OnPose(PoseAt(2.05, 2));
    core.OnLegEnded(LegEnd::kFailed, 2, Reason("WHEELS_SLIPPING", "the wheels drove"));
  }
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  const Event* state = Find(events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["reason"], "WHEELS_SLIPPING");
  EXPECT_EQ(state->details["backed_out"], 2);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  // Continued by the user: stuck there again, it gets free again from the first try.
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kFailed, 2, Reason("WHEELS_SLIPPING", "the wheels drove"));
  AskWays(core);
  EXPECT_EQ(Find(core.TakeEvents(), "STUCK")->details["try"], 1);
}

TEST(LogicMowing, StuckAtAnotherPlaceHasItsOwnTries) {
  TestCore core = StuckAt();
  TakeBack(core);
  core.OnPose(PoseAt(1.7, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.TakeEvents();
  // More than kStuckPlace further on the same lane.
  core.OnPose(PoseAt(3.1, 2));
  core.OnLegEnded(LegEnd::kFailed, 4, Reason("WHEELS_SLIPPING", "the wheels drove"));
  AskWays(core);
  const auto stuck_events = core.TakeEvents();
  const Event* stuck = Find(stuck_events, "STUCK");
  EXPECT_EQ(stuck->details["try"], 1);
  EXPECT_EQ(stuck->details["escape_way"], "back");
}

TEST(LogicMowing, BackingOutThatDoesNotMovePausesAtOnce) {
  TestCore core = StuckAt();
  TakeBack(core);
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kFailed, 0, Reason("TIMEOUT", "the mower does not move: it stood 2.0 s while driven"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  const Event* state = Find(events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["reason"], "WHEELS_SLIPPING");
  EXPECT_EQ(state->details["back"], "TIMEOUT");
  EXPECT_NE(state->details["message"].get<std::string>().find("backing out did not free it"), std::string::npos);
  // Continued by the user: on from where it stands, not backwards again.
  core.OnAction("mowing.continue");
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kBack);
}

TEST(LogicMowing, NoBackingOutWithoutTriesOrForOtherEnds) {
  LogicConfig config;
  config.stuck.tries = 0;
  TestCore off = StuckAt(config);
  EXPECT_EQ(off.RobotState().state, "PAUSED");
  EXPECT_FALSE(Find(off.TakeEvents(), "STUCK"));
  TestCore slide = StuckAt(LogicConfig{}, "TURN_SLIDE");
  EXPECT_EQ(slide.RobotState().state, "PAUSED");
}

TEST(LogicMowing, AnotherPauseWhileBackingOutEndsIt) {
  TestCore core = StuckAt();
  TakeBack(core);
  core.OnAction("mowing.pause");
  core.OnLegEnded(LegEnd::kCanceled, 0, Reason("CANCELED", "canceled"));
  core.OnAction("mowing.continue");
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kBack);
}

TEST(LogicMowing, APauseWhileTheWaysAreAskedForDropsTheirAnswer) {
  TestCore core = StuckAt();
  core.NextJobStep(-kBackSettle);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kStuckWays);
  core.OnAction("mowing.pause");
  core.OnStuckWays(Ways());
  core.OnAction("mowing.continue");
  const JobStep next = core.NextJobStep(0);
  EXPECT_NE(next.kind, JobStep::Kind::kBack);
  EXPECT_NE(next.kind, JobStep::Kind::kEscape);
}

TEST(LogicMowing, AfterAnArcBackToThePathByAnApproachAlsoWhenThePlanIsCut) {
  // obstacle_mode avoid: a hit after the arc leaves a circle, the plan is cut on continue. The way back to the path
  // is an approach with the blade off, not a detour around the circle with it.
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  core.SetTurningRadius(0.623);
  core.SetBodyWidth(0.47);
  DriveTo(core, 2.0);
  core.OnJobProgress(2);
  core.OnHardwareStatus(HealthyAt(49.9));
  core.OnLegEnded(LegEnd::kFailed, 2, Reason("WHEELS_SLIPPING", "the wheels drove"));
  AskWays(core, 50, Ways({{0.3, -2}}));
  const JobStep arc = core.NextJobStep(50);
  ASSERT_EQ(arc.kind, JobStep::Kind::kEscape);
  PoseSnapshot there = PoseAt(arc.path.poses.back().x, arc.path.poses.back().y);
  there.heading = arc.path.poses.back().heading;
  core.OnPose(there);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  // The bumper on the approach back to the path.
  ASSERT_EQ(core.NextJobStep(50.5).kind, JobStep::Kind::kApproach);
  core.OnHardwareStatus(HealthyAt(50.9));
  Bump(core, 51.0);
  ASSERT_EQ(core.Circles().size(), 1u);
  Continue(core, 60.0);
  ASSERT_EQ(core.NextJobStep(61).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{1, 0, 4}}));
  const JobStep back = core.NextJobStep(61.1);
  EXPECT_EQ(back.kind, JobStep::Kind::kApproach);
  EXPECT_TRUE(back.area_id.empty());
  EXPECT_FALSE(core.BladeWanted());
}

namespace {

ObstacleSample Rear(bool sight, const std::string& reason = "") {
  return {true, {}, sight, reason, sight ? "" : "rear"};
}

void Watched(TestCore& core) {
  core.SetObstacleWatch("rear");
  core.SetObstacleMode(2, 3);
}

}  // namespace

TEST(LogicMowing, BackingOutWaitsForTheWatchThenGoesWithAWarning) {
  TestCore core = StuckAt(LogicConfig{}, "WHEELS_SLIPPING", Watched);
  EXPECT_TRUE(core.WatchWanted());
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.BladeWanted());
  // The way back is known after the pose settled; the watch is waited for up to obstacle_watch_wait from the stop.
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 3.0);
  ASSERT_EQ(core.NextJobStep(3.0).kind, JobStep::Kind::kStuckWays);
  core.OnStuckWays(Ways());
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 5.9);
  EXPECT_EQ(core.NextJobStep(5.9).kind, JobStep::Kind::kNone);
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 6.0);
  ASSERT_EQ(core.NextJobStep(6.0).kind, JobStep::Kind::kBack);
  const auto events = core.TakeEvents();
  const Event* sight = Find(events, "REVERSING_WITHOUT_SIGHT");
  ASSERT_TRUE(sight);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(sight->details["reason"], "TOO_DARK");
  EXPECT_EQ(sight->details["source"], "rear");
  // Back on the lane the watch is not wanted any more.
  core.OnPose(PoseAt(1.7, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  ASSERT_EQ(core.NextJobStep(6.5).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(core.WatchWanted());
}

// G7: wheels and blade stop for a jump, then the mower goes on by itself.
TEST(LogicMowing, AJumpOfThePositionHoldsTheMowerUntilItAgreesForAWhile) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.gps_wait_time = 10;
  TestCore core = Following(config);
  core.OnJobProgress(2);
  EXPECT_TRUE(core.BladeWanted());
  core.TakeStopRequest();
  core.OnPositionJump(1.0, 2.0, 1.0, true);
  EXPECT_TRUE(core.TakeStopRequest());
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().pause_reason, "POSITION_ACCURACY");
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", ""));
  core.OnPose(PoseAt(1, 2));
  core.OnTick(1);
  core.OnTick(9);
  // Another jump: the wait begins anew.
  core.OnPositionJump(1.5, 2.0, 0.5, true);
  core.OnPose(PoseAt(1.5, 2));
  core.OnTick(10);
  core.OnTick(19);
  EXPECT_NE(core.RobotState().pause_reason, "");
  EXPECT_EQ(core.NextJobStep(19).kind, JobStep::Kind::kNone);
  core.OnTick(20.1);
  EXPECT_EQ(core.RobotState().pause_reason, "");
  EXPECT_EQ(core.NextJobStep(20.2).kind, JobStep::Kind::kFollow);
}

// Held by an object as well: once it is gone the mower waits until the position agrees for a while.
TEST(LogicMowing, AJumpWhileAnObjectHoldsTheMowerCountsToo) {
  const auto on_at = [](bool jump) {
    TestCore core = Avoiding();
    core.SetGpsSettings(LogicConfig().max_position_accuracy, 20, LogicConfig().gps_timeout);
    StandBefore(core, 100, ObjectAt(2.0, 2.0, 7, "PERSON"));
    EXPECT_EQ(core.RobotState().state, "PAUSED");
    if (jump) core.OnPositionJump(1.0, 2.0, 1.0, true);
    for (double t = 101; t < 200; t += 0.5) {
      core.OnPose(PoseAt(1, 2));
      core.OnObstacleStatus({true, {}}, t);
      core.OnTick(t);
      if (core.RobotState().state == "MOWING") return t;
    }
    return 0.0;
  };
  const double without = on_at(false);
  EXPECT_GT(without, 100);
  EXPECT_GE(on_at(true), 121);
  EXPECT_LT(without, 121);
}

TEST(LogicMowing, AJumpInAPauseOfTheUserAddsNoOther) {
  TestCore core = Following();
  ASSERT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  const std::string reason = core.RobotState().pause_reason;
  core.OnPositionJump(1.0, 2.0, 1.0, true);
  EXPECT_EQ(core.RobotState().pause_reason, reason);
}

namespace {

auto Blade(int rpm) {
  auto hw = Healthy();
  hw.blade.ok = true;
  hw.blade.rpm = static_cast<int16_t>(rpm);
  hw.blade_may_turn = rpm != 0;
  return hw;
}

// Mowing the second lane pose on, the blade at speed.
TestCore OnTheLaneWithTheBlade(void (*before)(TestCore&) = nullptr) {
  LogicConfig config;
  config.mow_with_blade = true;
  config.mower_spinup_rpm = 2000;
  TestCore core = Ready(config);
  if (before) before(core);
  core.OnAction(kStart);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  JobPath lane = Lane(1);
  lane.poses[0].kind = kSegmentLane;
  core.OnJobPlanned({lane, lane}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  core.OnHardwareStatus(Blade(2600));
  EXPECT_EQ(core.NextJobStep(0.5).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(1);
  core.OnTick(1.0);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_TRUE(core.GateOn());
  EXPECT_FALSE(core.GateBack());
  core.TakeEvents();
  return core;
}

}  // namespace

// The follower asks before it goes straight back to the place of a turn that slid.
TEST(LogicTurnBack, TheBladeStandsBeforeTheMowerGoesBackAndIsAtSpeedBeforeItGoesOn) {
  TestCore core = OnTheLaneWithTheBlade();
  core.OnTurnBack(true);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.GateOn());
  for (double t = 1.1; t < 5.0; t += 0.1) {
    core.OnTick(t);
    EXPECT_FALSE(core.GateBack()) << t;
  }
  core.OnHardwareStatus(Blade(0));
  EXPECT_TRUE(core.GateBack());
  EXPECT_FALSE(core.GateOn());
  // Back at the place: the blade on, the path goes on with it at speed.
  core.OnTurnBack(false);
  EXPECT_FALSE(core.GateBack());
  EXPECT_FALSE(core.GateOn());
  EXPECT_TRUE(core.BladeWanted());
  core.OnTick(5.1);
  core.OnHardwareStatus(Blade(900));
  core.OnTick(5.2);
  EXPECT_FALSE(core.GateOn());
  core.OnHardwareStatus(Blade(2600));
  core.OnTick(5.3);
  EXPECT_TRUE(core.GateOn());
  EXPECT_EQ(core.RobotState().pause_reason, "");
}

TEST(LogicTurnBack, TheWatchLooksFirstAndAnObjectBehindHolds) {
  TestCore core = OnTheLaneWithTheBlade(Watched);
  EXPECT_FALSE(core.WatchWanted());
  core.OnTurnBack(true);
  EXPECT_TRUE(core.WatchWanted());
  core.OnHardwareStatus(Blade(0));
  core.OnTick(1.0);
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 3.5);
  core.OnTick(3.5);
  EXPECT_FALSE(core.GateBack());
  core.OnObstacleStatus(Rear(true), 3.6);
  core.OnTick(3.6);
  EXPECT_TRUE(core.GateBack());
  EXPECT_TRUE(core.GateGo());
  const ObstacleSample behind{true, {{7, "OBJECT", true, true, -1.4, 0, 1.0, 2.0, 0.1, 0.02, 0.8, 2}}, true, "", ""};
  core.OnObstacleStatus(behind, 3.7);
  EXPECT_FALSE(core.GateGo());
}

TEST(LogicTurnBack, WithoutSightBehindItGoesAfterTheWaitAndABladeThatTurnsOnPauses) {
  TestCore core = OnTheLaneWithTheBlade(Watched);
  core.OnTurnBack(true);
  core.OnHardwareStatus(Blade(0));
  const double wait = LogicConfig{}.obstacle.watch_wait;
  for (double t = 1.0; t <= 1.1 + wait; t += 0.1) {
    core.OnObstacleStatus(Rear(false, "TOO_DARK"), t);
    core.OnTick(t);
    EXPECT_TRUE(t > 0.9 + wait || !core.GateBack()) << t;
  }
  EXPECT_TRUE(core.GateBack());
  TestCore stays = OnTheLaneWithTheBlade();
  stays.OnTurnBack(true);
  stays.OnTick(1.0);
  stays.OnTick(1.0 + kTurnBackWait);
  EXPECT_EQ(stays.RobotState().pause_reason, "");
  stays.OnTick(1.1 + kTurnBackWait);
  EXPECT_FALSE(stays.GateBack());
  EXPECT_EQ(stays.RobotState().pause_reason, "TURN_SLIDE");
}

TEST(LogicTurnBack, TheEndOfTheLegEndsIt) {
  TestCore core = OnTheLaneWithTheBlade();
  core.OnTurnBack(true);
  core.OnTick(1.1);
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_FALSE(core.TurningBack());
  EXPECT_TRUE(core.GateOn());
  // Nothing drives: nothing to go back from.
  core.OnTurnBack(true);
  EXPECT_FALSE(core.TurningBack());
}

TEST(LogicMowing, AnArcAheadDoesNotWaitForTheWatchBehind) {
  TestCore core = StuckAt(LogicConfig{}, "WHEELS_SLIPPING", Watched);
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  ASSERT_EQ(core.NextJobStep(3.0).kind, JobStep::Kind::kStuckWays);
  core.OnStuckWays(Ways({{0.3, 2}}));
  EXPECT_EQ(core.NextJobStep(3.0).kind, JobStep::Kind::kEscape);
  EXPECT_FALSE(Find(core.TakeEvents(), "REVERSING_WITHOUT_SIGHT"));
}

TEST(LogicMowing, BackingOutGoesAtOnceWhileTheWatchSees) {
  TestCore core = StuckAt(LogicConfig{}, "WHEELS_SLIPPING", Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  TakeBack(core, 3.0);
  EXPECT_FALSE(Find(core.TakeEvents(), "REVERSING_WITHOUT_SIGHT"));
  // Sight behind the mower does not switch the blade on.
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, AnObjectBehindHoldsBackingOutUntilItIsSeenFree) {
  TestCore core = StuckAt(LogicConfig{}, "WHEELS_SLIPPING", Watched);
  // An object behind the back; while mowing forwards it would not count.
  const ObstacleSample behind{true, {{7, "OBJECT", true, true, -1.4, 0, 1.0, 2.0, 0.1, 0.02, 0.8, 2}}, true, "", ""};
  core.OnObstacleStatus(behind, 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.BladeWanted());
  for (double t = 1.1; t < 11.25; t += 0.1) core.OnObstacleStatus(Rear(true), t);
  // Seen free: the leg backwards from where the mower stands, the blade still off.
  TakeBack(core, 11.3);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicMowing, AnObjectAheadDoesNotHoldBackingOut) {
  TestCore core = StuckAt(LogicConfig{}, "WHEELS_SLIPPING", Watched);
  const ObstacleSample ahead{true, {{7, "OBJECT", true, true, 0.2, 2, 2.6, 2.0, 0.1, 0.02, -0.8, 0}}, true, "", ""};
  core.OnObstacleStatus(ahead, 1.0);
  TakeBack(core, 3.0);
}

namespace {

// The follower refused the turn at the start of a way: OUTSIDE with the ways out it found.
Reason Outside(std::vector<EscapeWay> ways) {
  Reason why("OUTSIDE", "the body has no room to turn on the spot here");
  why.ways = std::move(ways);
  return why;
}

// Following the first lane at its third pose (x 2, facing east), the follower refused the turn at the start: OUTSIDE
// with a way out straight ahead (above 0) or behind, none for 0.
TestCore RefusedTurn(double escape, std::function<void(TestCore&)> before = {}, LegEnd end = LegEnd::kFailed) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Following(config);
  if (before) before(core);
  core.OnPose(PoseAt(2, 2));
  core.OnJobProgress(2);
  core.OnLegEnded(end, 2, Outside(escape != 0 ? std::vector<EscapeWay>{{escape, 0}} : std::vector<EscapeWay>{}));
  return core;
}

JobStep TakeEscape(TestCore& core, double now_s = 0) {
  const JobStep step = core.NextJobStep(now_s);
  EXPECT_EQ(step.kind, JobStep::Kind::kEscape);
  return step;
}

void Escaped(TestCore& core, double x) {
  core.OnPose(PoseAt(x, 2));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
}

const Event* Paused(const std::vector<Event>& events, const std::string& result) {
  const Event* state = Find(events, "STATE");
  EXPECT_TRUE(state);
  if (!state) return nullptr;
  EXPECT_EQ(state->details["state"], "PAUSED");
  EXPECT_EQ(state->details["reason"], "OUTSIDE");
  EXPECT_EQ(state->details["escape_result"], result);
  return state;
}

}  // namespace

TEST(LogicEscape, ARefusedTurnGetsFreeStraightAheadWithTheBladeOffThenApproachesAgain) {
  TestCore core = RefusedTurn(0.25);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_FALSE(Find(core.TakeEvents(), "STATE"));
  EXPECT_FALSE(core.BladeWanted());
  const JobStep step = TakeEscape(core);
  ASSERT_GE(step.path.poses.size(), 3u);
  EXPECT_NEAR(step.path.poses.front().x, 2.0, 1e-9);
  EXPECT_NEAR(step.path.poses.back().x, 2.25, 1e-9);
  for (const JobPose& pose : step.path.poses) {
    EXPECT_NEAR(pose.y, 2.0, 1e-9);
    EXPECT_NEAR(pose.heading, 0.0, 1e-9);
  }
  for (size_t i = 1; i < step.path.poses.size(); ++i) {
    EXPECT_LE(step.path.poses[i].x - step.path.poses[i - 1].x, kBackSpacing + 1e-9);
  }
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.WatchWanted());
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kNone);
  Escaped(core, 2.25);
  const auto events = core.TakeEvents();
  const Event* stuck = Find(events, "STUCK");
  ASSERT_TRUE(stuck);
  EXPECT_EQ(stuck->details["reason"], "OUTSIDE");
  EXPECT_DOUBLE_EQ(stuck->details["escape"].get<double>(), 0.25);
  EXPECT_EQ(stuck->details["escape_result"], "freed");
  EXPECT_EQ(stuck->details["try"], 1);
  EXPECT_EQ(stuck->details["tries"], 1);
  EXPECT_EQ(stuck->details["severity"], "info");
  EXPECT_EQ(stuck->details["resume"], "auto");
  // The same path again from where the mower stands now, the blade off until it is back on a pose to mow.
  const JobStep again = core.NextJobStep(0);
  EXPECT_TRUE(again.kind == JobStep::Kind::kApproach || again.kind == JobStep::Kind::kFollow);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicEscape, AnApproachThatCannotTurnGetsFreeAsWell) {
  LogicConfig config;
  TestCore core = Following(config);
  core.OnPose(PoseAt(2, 2));
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.OnLegEnded(LegEnd::kFailed, 0, Outside({{0.1, 0}}));
  TakeEscape(core);
}

namespace {

// The planner refused the start of an approach (START_OUTSIDE) and the follower found the body out of its room there,
// with these ways to get free.
Reason StartRefused(std::vector<EscapeWay> ways) {
  Reason why("APPROACH_FAILED", "Transit planning failed: the start (2.00, 2.00): the body is 0.09 m inside an "
                                "obstacle or past an edge of the map");
  why.ways = std::move(ways);
  return why;
}

// At x 2 on the first lane, facing east, the approach to the rest of the job asked for.
TestCore Approaching() {
  LogicConfig config;
  TestCore core = Following(config);
  core.OnPose(PoseAt(2, 2));
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  core.TakeEvents();
  return core;
}

}  // namespace

TEST(LogicEscape, AStartThePlannerRefusesGetsFreeThenAsksForTheWayAgain) {
  TestCore core = Approaching();
  core.OnLegEnded(LegEnd::kNoWay, 0, StartRefused({{0.15, -2}, {-0.25, 0}}));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_FALSE(Find(core.TakeEvents(), "STATE"));
  EXPECT_FALSE(core.BladeWanted());
  // On the arc to the right, the first of the ways: backwards needs a watch that sees.
  const JobStep step = TakeEscape(core);
  ASSERT_GE(step.path.poses.size(), 3u);
  EXPECT_NEAR(step.path.poses.front().x, 2.0, 1e-9);
  EXPECT_NEAR(step.path.poses.back().heading, -0.3, 1e-9);
  EXPECT_LT(step.path.poses.back().y, 2.0);
  EXPECT_FALSE(core.BladeWanted());
  core.OnPose(PoseAt(step.path.poses.back().x, step.path.poses.back().y));
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  const auto events = core.TakeEvents();
  const Event* stuck = Find(events, "STUCK");
  ASSERT_TRUE(stuck);
  EXPECT_EQ(stuck->details["reason"], "OUTSIDE");
  EXPECT_EQ(stuck->details["escape_way"], "right");
  EXPECT_DOUBLE_EQ(stuck->details["escape"].get<double>(), 0.15);
  EXPECT_EQ(stuck->details["escape_try"], 1);
  EXPECT_EQ(stuck->details["escape_result"], "freed");
  EXPECT_NE(stuck->details["message"].get<std::string>().find("0.09 m inside an obstacle"), std::string::npos);
  // The planner is asked again from where the mower stands now.
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  EXPECT_EQ(core.RobotState().state, "MOWING");
}

TEST(LogicEscape, AStartRefusedWithoutAWayPausesAsBefore) {
  TestCore core = Approaching();
  core.OnLegEnded(LegEnd::kNoWay, 0, StartRefused({}));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  const Event* state = Find(events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["reason"], "APPROACH_FAILED");
  EXPECT_FALSE(state->details.contains("escape_result"));
}

TEST(LogicEscape, AStartStillRefusedAfterThreeTriesPausesWithGettingFreeDidNotHelp) {
  TestCore core = Approaching();
  double x = 2.0;
  for (int i = 1; i <= 3; i++) {
    core.OnLegEnded(LegEnd::kNoWay, 0, StartRefused({{0.2, 0}}));
    TakeEscape(core);
    x += 0.2;
    Escaped(core, x);
    const auto freed = core.TakeEvents();
    const Event* stuck = Find(freed, "STUCK");
    ASSERT_TRUE(stuck);
    EXPECT_EQ(stuck->details["escape_try"], i);
    ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kApproach);
  }
  core.OnLegEnded(LegEnd::kNoWay, 0, StartRefused({{0.2, 0}}));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  const Event* state = Paused(events, "failed");
  ASSERT_TRUE(state);
  EXPECT_NE(state->details["message"].get<std::string>().find("getting free did not help"), std::string::npos);
}

TEST(LogicEscape, BackwardsOnlyWhileTheWatchSees) {
  TestCore core = RefusedTurn(-0.2, Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  EXPECT_TRUE(core.WatchWanted());
  const JobStep step = TakeEscape(core, 1.0);
  EXPECT_NEAR(step.path.poses.front().x, 2.0, 1e-9);
  EXPECT_NEAR(step.path.poses.back().x, 1.8, 1e-9);
  EXPECT_FALSE(core.BladeWanted());
  Escaped(core, 1.8);
  EXPECT_DOUBLE_EQ(Find(core.TakeEvents(), "STUCK")->details["escape"].get<double>(), -0.2);
  EXPECT_FALSE(core.WatchWanted());
}

TEST(LogicEscape, NeverBackwardsWithoutAWatch) {
  TestCore core = RefusedTurn(-0.2);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  Paused(events, "none");
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
}

TEST(LogicEscape, BackwardsWaitsForSightThenPausesWithoutGoing) {
  TestCore core = RefusedTurn(-0.2, Watched);
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  core.OnObstacleStatus(Rear(false, "TOO_DARK"), 6.0);
  EXPECT_EQ(core.NextJobStep(6.0).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "REVERSING_WITHOUT_SIGHT"));
  Paused(events, "none");
}

TEST(LogicEscape, NoneFoundPausesAsBefore) {
  TestCore core = RefusedTurn(0);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  const Event* state = Paused(events, "none");
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->details.contains("escape"));
}

TEST(LogicEscape, UpToThreeTriesAPlaceThenGettingFreeDidNotHelp) {
  TestCore core = RefusedTurn(0.25);
  TakeEscape(core);
  Escaped(core, 2.25);
  EXPECT_EQ(Find(core.TakeEvents(), "STUCK")->details["escape_try"], 1);
  for (const double x : {2.45, 2.65}) {
    core.NextJobStep(0);
    core.OnLegEnded(LegEnd::kFailed, 2, Outside({{0.2, 0}}));
    EXPECT_EQ(core.RobotState().state, "MOWING");
    const JobStep step = TakeEscape(core);
    ASSERT_FALSE(step.path.poses.empty());
    EXPECT_NEAR(step.path.poses.back().x, x, 1e-9);
    Escaped(core, x);
    const auto freed = core.TakeEvents();
    const Event* stuck = Find(freed, "STUCK");
    ASSERT_TRUE(stuck);
    EXPECT_EQ(stuck->details["escape_try"], x < 2.5 ? 2 : 3);
    EXPECT_EQ(stuck->details["escape_way"], "ahead");
  }
  core.NextJobStep(0);
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{0.2, 0}}));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  const Event* state = Paused(events, "failed");
  ASSERT_TRUE(state);
  EXPECT_NE(state->details["message"].get<std::string>().find("getting free did not help"), std::string::npos);
  // Continued by the user: the place has its tries again.
  core.OnAction("mowing.continue");
  core.NextJobStep(0);
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{0.2, 0}}));
  TakeEscape(core);
}

TEST(LogicEscape, NeverToAPointTwiceAndOnAnArcWhereStraightGoesBack) {
  TestCore core = RefusedTurn(0.25, Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  TakeEscape(core, 1.0);
  Escaped(core, 2.25);
  core.TakeEvents();
  core.NextJobStep(1.0);
  // Back to where it got stuck first, or 0.4 m on an arc to the left.
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{-0.25, 0}, {0.4, 2}}));
  const JobStep step = TakeEscape(core, 1.0);
  ASSERT_GE(step.path.poses.size(), 5u);
  const JobPose& end = step.path.poses.back();
  EXPECT_NEAR(end.x, 2.25 + std::sin(0.8) / 2, 1e-9);
  EXPECT_NEAR(end.y, 2 + (1 - std::cos(0.8)) / 2, 1e-9);
  EXPECT_NEAR(end.heading, 0.8, 1e-9);
  for (size_t i = 1; i < step.path.poses.size(); ++i) {
    const JobPose& a = step.path.poses[i - 1];
    const JobPose& b = step.path.poses[i];
    EXPECT_LE(std::hypot(b.x - a.x, b.y - a.y), kBackSpacing + 1e-9);
    EXPECT_GT(b.heading, a.heading);
  }
  EXPECT_FALSE(core.BladeWanted());
  auto there = PoseAt(end.x, end.y);
  there.heading = end.heading;
  core.OnPose(there);
  core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", "done"));
  const auto freed = core.TakeEvents();
  const Event* stuck = Find(freed, "STUCK");
  ASSERT_TRUE(stuck);
  EXPECT_EQ(stuck->details["escape_way"], "left");
  EXPECT_EQ(stuck->details["escape_try"], 2);
  EXPECT_DOUBLE_EQ(stuck->details["escape"].get<double>(), 0.4);
  EXPECT_EQ(stuck->details["escape_result"], "freed");
}

TEST(LogicEscape, NoNewPointLeftDidNotHelp) {
  TestCore core = RefusedTurn(0.25, Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  TakeEscape(core, 1.0);
  Escaped(core, 2.25);
  core.TakeEvents();
  core.NextJobStep(1.0);
  // Only the way back, ahead of which it was before: 2.0 again.
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{-0.25, 0}}));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  Paused(core.TakeEvents(), "failed");
}

TEST(LogicEscape, BackwardsWithoutAWatchTakesTheNextWay) {
  TestCore core = Following();
  core.OnPose(PoseAt(2, 2));
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{-0.1, 0}, {0.3, -2}}));
  const JobStep step = TakeEscape(core);
  ASSERT_FALSE(step.path.poses.empty());
  EXPECT_NEAR(step.path.poses.back().heading, -0.6, 1e-9);
  EXPECT_LT(step.path.poses.back().y, 2.0);
  EXPECT_GT(step.path.poses.back().x, 2.0);
}

TEST(LogicEscape, TheRestOfAnArcFromWhereTheMowerIs) {
  const std::vector<DockPose> way = WayOutPoses({1, 1, 0}, {0.4, 2});
  ASSERT_GE(way.size(), 5u);
  double left = 0;
  // Halfway: on from the middle, 0.2 m to go.
  const DockPose& middle = way[way.size() / 2];
  const std::vector<DockPose> rest = RestOfWay(way, middle.x, middle.y + 0.01, &left);
  EXPECT_NEAR(left, 0.2, 0.01);
  EXPECT_NEAR(rest.front().x, middle.x, 0.01);
  EXPECT_NEAR(rest.back().heading, 0.8, 1e-9);
  // At the end: nothing left.
  RestOfWay(way, way.back().x, way.back().y, &left);
  EXPECT_NEAR(left, 0.0, 1e-9);
  // Straight back: the poses keep facing the way the mower faces.
  for (const DockPose& p : WayOutPoses({1, 1, M_PI / 2}, {-0.3, 0})) EXPECT_NEAR(p.heading, M_PI / 2, 1e-9);
}

TEST(LogicEscape, AnotherPlaceHasItsOwnWayOut) {
  TestCore core = RefusedTurn(0.25);
  TakeEscape(core);
  Escaped(core, 2.25);
  core.NextJobStep(0);
  core.OnPose(PoseAt(3.5, 2));
  core.OnLegEnded(LegEnd::kFailed, 4, Outside({{0.2, 0}}));
  TakeEscape(core);
}

TEST(LogicEscape, ALegThatFailsPausesForTheTurn) {
  TestCore core = RefusedTurn(0.25);
  TakeEscape(core);
  core.TakeEvents();
  core.OnLegEnded(LegEnd::kFailed, 0, Reason("TIMEOUT", "the mower does not move"));
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "STUCK"));
  Paused(events, "failed");
  core.OnAction("mowing.continue");
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
}

TEST(LogicEscape, AnotherPauseEndsIt) {
  TestCore core = RefusedTurn(0.25);
  TakeEscape(core);
  core.OnAction("mowing.pause");
  core.OnLegEnded(LegEnd::kCanceled, 0, Reason("CANCELED", "canceled"));
  core.OnAction("mowing.continue");
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
}

TEST(LogicEscape, AnObjectAheadHoldsItForwardsNotBackwards) {
  const ObstacleSample ahead{true, {{7, "OBJECT", true, true, 0.2, 2, 2.6, 2.0, 0.1, 0.02, -0.8, 0}}, true, "", ""};
  TestCore forward = RefusedTurn(0.25, Watched);
  forward.OnObstacleStatus(ahead, 1.0);
  EXPECT_EQ(forward.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  TestCore backward = RefusedTurn(-0.2, Watched);
  backward.OnObstacleStatus(ahead, 1.0);
  TakeEscape(backward, 1.0);
}

TEST(LogicEscape, NotWithoutAGoodPose) {
  TestCore core = Following();
  auto bad = PoseAt(2, 2);
  bad.position_accuracy = 1.0;
  core.OnPose(bad);
  core.OnLegEnded(LegEnd::kFailed, 2, Outside({{0.25, 0}}));
  EXPECT_NE(core.NextJobStep(0).kind, JobStep::Kind::kEscape);
}

namespace {

// The lane back along y = 2 from x 3 to x 1, the mower facing east all along: a path backwards of a strip. As lane
// poses, the kind a plan with the blade on backwards would give them.
JobPath LaneBack() {
  JobPath path;
  path.reverse = true;
  for (int i = 0; i < 5; ++i) {
    JobPose pose;
    pose.x = 3 - 0.5 * i;
    pose.y = 2;
    pose.kind = kSegmentLane;
    path.poses.push_back(pose);
  }
  return path;
}

// A strip: the lane in, the same lane backwards out, the next lane. The first lane is driven, the mower stands at its
// end with the blade running; the path backwards is due.
TestCore AtTheEndOfTheStrip(std::function<void(TestCore&)> before = {}) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  if (before) before(core);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(1), LaneBack(), Lane(1)}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnPose(PoseAt(3, 2));
  core.OnJobProgress(4);
  EXPECT_TRUE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  core.TakeEvents();
  core.TakeDriveCancel();
  core.TakeStopRequest();
  return core;
}

}  // namespace

// What the app tells the user goes by the same as the path itself.
TEST(LogicStrip, TheStateTellsWhetherThePathBackwardsIsWatched) {
  EXPECT_EQ(AtTheEndOfTheStrip().RobotState().rear_watch, "none");
  TestCore core = AtTheEndOfTheStrip(Watched);
  EXPECT_EQ(core.RobotState().rear_watch, "watching");
  EXPECT_EQ(core.NextJobStep(0.5).kind, JobStep::Kind::kNone);
  core.OnObstacleStatus(Rear(false, "NOT_SET_UP"), 1.0);
  EXPECT_EQ(core.RobotState().rear_watch, "none");
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kFollow);
}

TEST(LogicStrip, WithoutWatchSensorsThePathBackwardsGoesAtOnceWithTheBladeOff) {
  TestCore core = AtTheEndOfTheStrip();
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.WatchWanted());
  const JobStep step = core.NextJobStep(1.0);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(step.path.reverse);
  EXPECT_EQ(step.start_index, 0u);
  // Nothing to announce without sight behind: the warning sound belongs to mowers that see there.
  EXPECT_FALSE(Find(core.TakeEvents(), "BACKWARDS_START"));
  // Lane poses backwards switch no blade on, neither on the way nor at the end.
  core.OnJobProgress(2);
  EXPECT_FALSE(core.BladeWanted());
  core.OnPose(PoseAt(1, 2));
  core.OnLegEnded(LegEnd::kDone, 4, Reason("DONE", ""));
  EXPECT_FALSE(core.BladeWanted());
  // The next lane forwards mows again.
  const JobStep next = core.NextJobStep(2.0);
  ASSERT_EQ(next.kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(next.path.reverse);
  core.OnJobProgress(1);
  EXPECT_TRUE(core.BladeWanted());
}

// Backing out of a stuck path and getting free backwards wait for the blade to stand as a path backwards does.
TEST(LogicMowing, EveryWayBackwardsWaitsForTheBladeToStand) {
  HardwareSnapshot turns = Blade(0);
  turns.blade_may_turn = true;
  for (const bool stuck : {false, true}) {
    TestCore core = stuck ? StuckAt() : RefusedTurn(-0.2, Watched);
    core.OnHardwareStatus(turns);
    EXPECT_FALSE(core.BladeWanted());
    if (stuck) AskWays(core, 1.0);
    for (double t = 1; t < 5; t += 0.5) {
      if (!stuck) core.OnObstacleStatus(Rear(true), t);
      EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone) << stuck << " " << t;
    }
    EXPECT_EQ(core.RobotState().state, "MOWING");
    core.OnHardwareStatus(Blade(0));
    EXPECT_EQ(core.NextJobStep(5.0).kind, stuck ? JobStep::Kind::kBack : JobStep::Kind::kEscape);
  }
}

// Off is not still: it runs down first, with watch sensors as without.
TEST(LogicStrip, ThePathBackwardsWaitsForTheBladeToStand) {
  const auto runs = [](bool turns) {
    HardwareSnapshot hw = Blade(0);
    hw.blade_may_turn = turns;
    return hw;
  };
  for (const bool watched : {false, true}) {
    TestCore core = watched ? AtTheEndOfTheStrip(Watched) : AtTheEndOfTheStrip();
    core.OnHardwareStatus(runs(true));
    EXPECT_FALSE(core.BladeWanted());
    for (double t = 1; t < 5; t += 0.5) EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone) << t;
    EXPECT_FALSE(Find(core.TakeEvents(), "BACKWARDS_START"));
    core.OnHardwareStatus(runs(false));
    // The look behind begins with the blade still.
    if (watched) core.OnObstacleStatus(Rear(true), 5.0);
    EXPECT_EQ(core.NextJobStep(5.0).kind, watched ? JobStep::Kind::kNone : JobStep::Kind::kFollow);
    if (watched) {
      core.OnObstacleStatus(Rear(true), 5.0 + kBackLook);
      EXPECT_EQ(core.NextJobStep(5.0 + kBackLook).kind, JobStep::Kind::kFollow);
    }
  }
  // One that never stands: the job waits for the user.
  TestCore core = AtTheEndOfTheStrip();
  core.OnHardwareStatus(runs(true));
  EXPECT_EQ(core.NextJobStep(1).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.NextJobStep(1 + kTurnBackWait).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  EXPECT_EQ(core.NextJobStep(1.1 + kTurnBackWait).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

TEST(LogicStrip, WithWatchSensorsThePathBackwardsWaitsUntilTheySawForAWhile) {
  TestCore core = AtTheEndOfTheStrip(Watched);
  EXPECT_TRUE(core.WatchWanted());
  const double wait = LogicConfig{}.obstacle.watch_wait;
  // No sight: it waits, tells it once after obstacle_watch_wait and never goes without.
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(Find(core.TakeEvents(), "WAITING_FOR_SIGHT"));
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 1.5 + wait);
  EXPECT_EQ(core.NextJobStep(1.5 + wait).kind, JobStep::Kind::kNone);
  const auto events = core.TakeEvents();
  const Event* told = Find(events, "WAITING_FOR_SIGHT");
  ASSERT_NE(told, nullptr);
  EXPECT_EQ(told->details.at("reason"), "NO_SIGNAL");
  EXPECT_EQ(told->details.at("source"), "rear");
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 100.0);
  EXPECT_EQ(core.NextJobStep(100.0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(Find(core.TakeEvents(), "WAITING_FOR_SIGHT"));
  EXPECT_EQ(core.RobotState().pause_reason, "");
  // Sight: kBackLook s of it first.
  core.OnObstacleStatus(Rear(true), 101.0);
  EXPECT_EQ(core.NextJobStep(101.0).kind, JobStep::Kind::kNone);
  core.OnObstacleStatus(Rear(true), 101.0 + kBackLook - 0.1);
  EXPECT_EQ(core.NextJobStep(101.0 + kBackLook - 0.1).kind, JobStep::Kind::kNone);
  core.OnObstacleStatus(Rear(true), 101.0 + kBackLook);
  const JobStep step = core.NextJobStep(101.0 + kBackLook);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(step.path.reverse);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicStrip, TheBeginBackwardsIsAnnouncedOnceAndTheMowerGoesAfterTheFixedTimeAlone) {
  TestCore core = AtTheEndOfTheStrip(Watched);
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 0.5);
  EXPECT_EQ(core.NextJobStep(0.5).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(Find(core.TakeEvents(), "BACKWARDS_START"));
  // The sensors begin to see: announced with the time until the start.
  core.OnObstacleStatus(Rear(true), 1.0);
  EXPECT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kNone);
  auto events = core.TakeEvents();
  const Event* announced = Find(events, "BACKWARDS_START");
  ASSERT_NE(announced, nullptr);
  EXPECT_EQ(announced->details.at("seconds"), static_cast<int>(kBackLook));
  EXPECT_EQ(announced->details.at("severity"), "info");
  // A blink of the sight starts the time again but announces nothing more.
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 1.5);
  EXPECT_EQ(core.NextJobStep(1.5).kind, JobStep::Kind::kNone);
  core.OnObstacleStatus(Rear(true), 1.6);
  EXPECT_EQ(core.NextJobStep(1.6).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(Find(core.TakeEvents(), "BACKWARDS_START"));
  // The start comes from the time alone: the logic has no way to hear whether a sound played.
  core.OnObstacleStatus(Rear(true), 1.6 + kBackLook);
  const JobStep step = core.NextJobStep(1.6 + kBackLook);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(step.path.reverse);
  EXPECT_FALSE(Find(core.TakeEvents(), "BACKWARDS_START"));
}

// Sight that came for a moment only and is back much later: announced again.
TEST(LogicStrip, TheBeginBackwardsIsAnnouncedAgainAfterALongWait) {
  TestCore core = AtTheEndOfTheStrip(Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  core.NextJobStep(1.0);
  EXPECT_TRUE(Find(core.TakeEvents(), "BACKWARDS_START"));
  for (const double t : {1.5, 1.6 + LogicConfig{}.obstacle.watch_wait}) {
    core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), t);
    EXPECT_EQ(core.NextJobStep(t).kind, JobStep::Kind::kNone);
  }
  EXPECT_TRUE(Find(core.TakeEvents(), "WAITING_FOR_SIGHT"));
  core.OnObstacleStatus(Rear(true), 50.0);
  EXPECT_EQ(core.NextJobStep(50.0).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(Find(core.TakeEvents(), "BACKWARDS_START"));
}

TEST(LogicStrip, NoStatusOnThePathBackwardsStopsTheMowerOnceItIsStale) {
  TestCore core = AtTheEndOfTheStrip(Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  core.NextJobStep(1.0);
  core.OnObstacleStatus(Rear(true), 1.0 + kBackLook);
  ASSERT_EQ(core.NextJobStep(1.0 + kBackLook).kind, JobStep::Kind::kFollow);
  const double stale = 1.0 + kBackLook + LogicConfig{}.obstacle.stale;
  EXPECT_FALSE(core.ObstacleGoesStale(stale - 0.01));
  ASSERT_TRUE(core.ObstacleGoesStale(stale + 0.01));
  core.AgeObstacles(stale + 0.01);
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel.has_value());
  EXPECT_EQ(cancel->code, "STOPPED");
  EXPECT_TRUE(core.TakeStopRequest());
}

TEST(LogicStrip, SightLostOnThePathBackwardsStopsTheMowerUntilItIsBack) {
  TestCore core = AtTheEndOfTheStrip(Watched);
  core.OnObstacleStatus(Rear(true), 1.0);
  core.NextJobStep(1.0);
  core.OnObstacleStatus(Rear(true), 1.0 + kBackLook);
  ASSERT_EQ(core.NextJobStep(1.0 + kBackLook).kind, JobStep::Kind::kFollow);
  core.OnObstacleStatus(Rear(true), 3.9);
  core.OnTick(4.0);
  EXPECT_FALSE(core.TakeDriveCancel().has_value());
  core.OnPose(PoseAt(2, 2));
  core.OnJobProgress(2);
  // At once, not with the next tick.
  core.OnObstacleStatus(Rear(false, "NO_SIGNAL"), 4.5);
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel.has_value());
  EXPECT_EQ(cancel->code, "STOPPED");
  EXPECT_NE(cancel->message.find("see no more"), std::string::npos);
  EXPECT_TRUE(core.TakeStopRequest());
  // Once, not with every tick while the follower stops.
  core.OnTick(4.6);
  EXPECT_FALSE(core.TakeDriveCancel().has_value());
  core.OnLegEnded(LegEnd::kCanceled, 2, Reason("CANCELED", "canceled"));
  EXPECT_EQ(core.RobotState().pause_reason, "");
  EXPECT_EQ(core.NextJobStep(5.0).kind, JobStep::Kind::kNone);
  // Seen again for kBackLook s: on from the pose it got to, announced again.
  core.TakeEvents();
  core.OnObstacleStatus(Rear(true), 6.0);
  EXPECT_EQ(core.NextJobStep(6.0).kind, JobStep::Kind::kNone);
  EXPECT_TRUE(Find(core.TakeEvents(), "BACKWARDS_START"));
  core.OnObstacleStatus(Rear(true), 6.0 + kBackLook);
  const JobStep step = core.NextJobStep(6.0 + kBackLook);
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(step.path.reverse);
  EXPECT_EQ(step.start_index, 2u);
}

TEST(LogicStrip, ThePositionLostAgainOnAStripLeavesNothingOutAndWaits) {
  TestCore core = AtTheEndOfTheStrip();
  double t = 1.0;
  for (int loss = 0; loss < kLostLeavesOut; ++loss) {
    const JobStep step = core.NextJobStep(t);
    ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
    EXPECT_TRUE(step.path.reverse);
    core.OnPose(PoseAt(2.5, 2));
    core.OnJobProgress(1);
    core.OnLegEnded(LegEnd::kGps, 1, Reason("POSE_LOST", "No recent pose"));
    EXPECT_FALSE(Find(core.TakeEvents(), "PIECE_LEFT_OUT"));
    EXPECT_EQ(core.RobotState().pause_reason, "POSE_LOST");
    core.OnTick(t);
    core.OnTick(t + 10);
    t += 20;
  }
  EXPECT_TRUE(core.RobotState().left_out.empty());
  // On backwards from where it stood, not forwards along a piece later.
  const JobStep on = core.NextJobStep(t);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_TRUE(on.path.reverse);
  EXPECT_EQ(on.start_index, 1u);
}

TEST(LogicStrip, AnObjectBehindHoldsThePathBackwardsAndOneAheadDoesNot) {
  const ObstacleSample ahead{true, {{7, "OBJECT", true, true, 0.2, 2, 2.6, 2.0, 0.1, 0.02, -0.8, 0}}, true, "", ""};
  const ObstacleSample behind{true, {{7, "OBJECT", true, true, -1.4, 0, 1.0, 2.0, 0.1, 0.02, 0.8, 2}}, true, "", ""};
  TestCore free = AtTheEndOfTheStrip(Watched);
  free.OnObstacleStatus(ahead, 1.0);
  free.NextJobStep(1.0);
  free.OnObstacleStatus(ahead, 1.0 + kBackLook);
  EXPECT_EQ(free.NextJobStep(1.0 + kBackLook).kind, JobStep::Kind::kFollow);
  TestCore held = AtTheEndOfTheStrip(Watched);
  held.OnObstacleStatus(behind, 1.0);
  held.NextJobStep(1.0);
  held.OnObstacleStatus(behind, 1.0 + kBackLook);
  EXPECT_EQ(held.NextJobStep(1.0 + kBackLook).kind, JobStep::Kind::kNone);
  EXPECT_NE(held.RobotState().pause_reason, "");
}

TEST(LogicStrip, StuckOnThePathBackwardsWaitsForTheUser) {
  for (const char* code : {"TIMEOUT", "WHEELS_SLIPPING", "OUTSIDE"}) {
    TestCore core = AtTheEndOfTheStrip();
    ASSERT_EQ(core.NextJobStep(1.0).kind, JobStep::Kind::kFollow);
    core.OnPose(PoseAt(2, 2));
    core.OnJobProgress(2);
    Reason why(code, "stuck");
    if (why.code == "OUTSIDE") why.ways = {{-0.2, 0}};
    core.OnLegEnded(LegEnd::kFailed, 2, why);
    EXPECT_EQ(core.RobotState().pause_reason, code);
    const JobStep step = core.NextJobStep(10.0);
    EXPECT_EQ(step.kind, JobStep::Kind::kNone) << code;
  }
}

TEST(LogicStrip, APlanThatMayNotGoBackwardsLeavesTheAreaOut) {
  EXPECT_TRUE(PlannerSkipsArea("BACKWARDS_REFUSED"));
  TestCore core = Ready();
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanFailed(Reason("BACKWARDS_REFUSED", "The plan drives backwards on an area that is not a strip"));
  const auto events = core.TakeEvents();
  const Event* skipped = Find(events, "AREA_SKIPPED");
  ASSERT_NE(skipped, nullptr);
  EXPECT_EQ(skipped->details.at("reason"), "BACKWARDS_REFUSED");
  EXPECT_EQ(core.RobotState().pause_reason, "");
}

namespace {

// Along the lane at y 2 with the blade on, 0.3 m inside of the lower edge of the garden.
TestCore AlongTheEdge() {
  TestCore core = OnTheLaneWithTheBlade();
  core.OnDrivableAreas({{{0, 1.7}, {10, 1.7}, {10, 8}, {0, 8}}}, {});
  return core;
}

}  // namespace

// The follower ends the path at 0.5 m outside only; the blade goes off before and the mower steers back by itself.
TEST(LogicEdge, OutsideTheBladeGoesOffAndThePathGoesOn) {
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 1.7 - 0.24));
  EXPECT_TRUE(core.BladeWanted());
  core.OnPose(PoseAt(1.5, 1.7 - 0.26));
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
  EXPECT_EQ(core.RobotState().state, "MOWING");
  // Not yet far enough back.
  core.OnHardwareStatus(Blade(0));
  core.OnPose(PoseAt(1.6, 1.7 - 0.15));
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
}

TEST(LogicEdge, BackInsideItStandsUntilTheBladeStoppedAndIsAtSpeedAgain) {
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 1.7 - 0.3));
  core.OnPose(PoseAt(1.6, 1.7 - 0.05));
  // Running down: no on for the board yet.
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_FALSE(core.GateGo());
  core.OnTick(2.0);
  EXPECT_FALSE(core.GateGo());
  core.OnHardwareStatus(Blade(0));
  core.OnPose(PoseAt(1.6, 1.7 - 0.05));
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_FALSE(core.GateGo());
  core.OnTick(3.0);
  EXPECT_FALSE(core.GateGo());
  core.OnHardwareStatus(Blade(2600));
  core.OnTick(4.0);
  EXPECT_TRUE(core.GateGo());
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().pause_reason, "");
}

TEST(LogicEdge, ABladeThatDoesNotStopPauses) {
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 1.7 - 0.3));
  core.OnPose(PoseAt(1.6, 1.7));
  core.OnTick(2.0);
  core.OnTick(2.0 + kTurnBackWait - 0.1);
  EXPECT_EQ(core.RobotState().pause_reason, "");
  core.OnTick(2.1 + kTurnBackWait);
  EXPECT_EQ(core.RobotState().pause_reason, "BLADE_SPINUP_FAILED");
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicEdge, ATurnThatWaitsForAFixHasTheBladeOffUntilItGoesOn) {
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 2.0));
  ASSERT_TRUE(core.BladeWanted());
  core.OnTurnWaits(true);
  EXPECT_TRUE(core.TurnWaits());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
  // Stopped, and still no fix.
  core.OnHardwareStatus(Blade(0));
  core.OnPose(PoseAt(1.5, 2.0));
  EXPECT_FALSE(core.BladeWanted());
  // The turn goes on once the blade is at speed again.
  core.OnTurnWaits(false);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_FALSE(core.GateGo());
  core.OnTick(3.0);
  core.OnHardwareStatus(Blade(2600));
  core.OnTick(4.0);
  EXPECT_TRUE(core.GateGo());
  // The end of the path ends the wait.
  core.OnTurnWaits(true);
  core.OnLegEnded(LegEnd::kFailed, 1, Reason("TIMEOUT", "no fresh fix"));
  EXPECT_FALSE(core.TurnWaits());
}

// The fix a turn waited for shows that it slid: back to its place with the blade off, and only there up to speed.
TEST(LogicEdge, ATurnThatSlidGoesBackBeforeTheBladeIsOnAgain) {
  const auto goes_back = [](TestCore* core) {
    core->OnTick(2.0);
    core->OnTick(2.0 + kBackSettle);
    EXPECT_TRUE(core->GateGo());
    EXPECT_TRUE(core->GateBack());
    EXPECT_FALSE(core->BladeWanted());
    for (double t = 4.5; t < 3.0 + kTurnBackWait; t += 0.5) core->OnTick(t);
    EXPECT_TRUE(core->GateBack());
    EXPECT_EQ(core->RobotState().pause_reason, "");
    core->OnTurnBack(false);
    EXPECT_TRUE(core->BladeWanted());
    EXPECT_FALSE(core->GateOn());
    core->OnHardwareStatus(Blade(2600));
    core->OnTick(4.0 + kTurnBackWait);
    EXPECT_TRUE(core->GateOn());
    EXPECT_TRUE(core->GateGo());
  };
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 2.0));
  core.OnTurnWaits(true);
  core.OnHardwareStatus(Blade(0));
  // One feedback tells both.
  core.OnTurnBack(true);
  core.OnTurnWaits(false);
  goes_back(&core);
  // The blade was to get up to speed again as the slide showed.
  TestCore late = AlongTheEdge();
  late.OnPose(PoseAt(1.5, 2.0));
  late.OnTurnWaits(true);
  late.OnHardwareStatus(Blade(0));
  late.OnTurnWaits(false);
  EXPECT_FALSE(late.GateGo());
  late.OnTurnBack(true);
  goes_back(&late);
  // The blade still turns: it holds the way back, not the mower at an edge.
  TestCore turns = AlongTheEdge();
  turns.OnPose(PoseAt(1.5, 2.0));
  turns.OnTurnWaits(true);
  turns.OnTurnBack(true);
  turns.OnTurnWaits(false);
  turns.OnTick(2.0);
  EXPECT_FALSE(turns.GateBack());
  EXPECT_TRUE(turns.GateGo());
  for (double t = 2.5; t < 3.0 + kTurnBackWait; t += 0.5) turns.OnTick(t);
  EXPECT_EQ(turns.RobotState().pause_reason, "TURN_SLIDE");
}

TEST(LogicEdge, OverWhatIsNotMowedTheBladeGoesOff) {
  // The way below the lawn at y 1.7, and a bed not to mow on it from x 5 on.
  const Ring way = {{0, 0}, {10, 0}, {10, 1.7}, {0, 1.7}};
  const Ring bed = {{5, 1.7}, {6, 1.7}, {6, 3}, {5, 3}};
  const Ring lawn = {{0, 1.7}, {10, 1.7}, {10, 8}, {0, 8}};
  const auto beside = [&]() {
    TestCore core = OnTheLaneWithTheBlade();
    core.OnDrivableAreas({lawn, way, bed}, {});
    core.OnBladeAreas({lawn}, {way}, {bed});
    core.SetBlade(0.23, 0.0);
    return core;
  };
  TestCore core = beside();
  core.OnPose(PoseAt(1.5, 1.7 - 0.09));
  EXPECT_TRUE(core.BladeWanted());
  core.OnPose(PoseAt(1.5, 1.7 - 0.11));
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
  core.OnHardwareStatus(Blade(0));
  core.OnPose(PoseAt(1.5, 1.7 - 0.01));
  EXPECT_FALSE(core.BladeWanted());
  // Back over the lawn: up to speed first.
  core.OnPose(PoseAt(1.5, 1.71));
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_FALSE(core.GateGo());
  // The blade counts, not base_link: the bed begins 0.23 m earlier for it, and at the edge the tail is over the way.
  TestCore bedside = beside();
  bedside.OnPose(PoseAt(5.0 - 0.14, 2.0));
  EXPECT_TRUE(bedside.BladeWanted());
  bedside.OnPose(PoseAt(5.0 - 0.12, 2.0));
  EXPECT_FALSE(bedside.BladeWanted());
  TestCore turned = beside();
  auto up = PoseAt(1.5, 1.7 - 0.2);
  up.heading = M_PI / 2;
  turned.OnPose(up);
  EXPECT_TRUE(turned.BladeWanted());
}

// Paused on the lane at y 2 with the edge above it, so the mower stands 0.3 m outside, and continued.
TestCore ContinuedOutside() {
  TestCore core = OnTheLaneWithTheBlade();
  core.OnDrivableAreas({{{0, 2.3}, {10, 2.3}, {10, 8}, {0, 8}}}, {});
  core.OnPose(PoseAt(1.1, 2.0));
  core.OnAction("mowing.pause");
  core.OnLegEnded(LegEnd::kCanceled, 1, Reason());
  core.OnAction("mowing.continue");
  return core;
}

TEST(LogicEdge, APathFromOutsideStartsWithoutTheBlade) {
  TestCore core = ContinuedOutside();
  core.OnHardwareStatus(Blade(0));
  core.OnPose(PoseAt(1.1, 2.0));
  // No wait for a blade that may not run here.
  EXPECT_EQ(core.NextJobStep(5.0).kind, JobStep::Kind::kFollow);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
}

TEST(LogicEdge, ABladeThatDoesNotStopPausesWithoutAPathToo) {
  TestCore core = ContinuedOutside();
  core.OnPose(PoseAt(1.1, 2.3));
  core.OnTick(5.0);
  EXPECT_EQ(core.NextJobStep(5.0).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.BladeWanted());
  core.OnTick(5.1 + kTurnBackWait);
  EXPECT_EQ(core.RobotState().pause_reason, "BLADE_SPINUP_FAILED");
}

TEST(LogicEdge, APauseAtTheEdgeKeepsTheBladeOff) {
  TestCore core = AlongTheEdge();
  core.OnPose(PoseAt(1.5, 1.7 - 0.3));
  core.OnHardwareStatus(Blade(0));
  core.OnAction("mowing.pause");
  core.OnPose(PoseAt(1.6, 1.7));
  EXPECT_FALSE(core.BladeWanted());
}

// The blade that labours in dense grass slows the mower (BladeLoad), with any obstacle_mode.
TEST(LogicBladeLoad, DenseGrassSlowsTheMowerWhileTheBladeRuns) {
  TestCore core = OnTheLaneWithTheBlade();
  auto run = [&core, t = 1.0](int rpm, double seconds) mutable {
    for (const double end = t + seconds; t < end;) {
      auto hw = Blade(rpm);
      hw.time_s = t += 0.1;
      core.OnHardwareStatus(hw);
    }
  };
  run(2900, 20);
  EXPECT_FALSE(core.GateSlow());
  run(2200, 2);
  EXPECT_TRUE(core.GateSlow());
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_TRUE(core.GateGo());
  run(2900, 5);
  EXPECT_FALSE(core.GateSlow());
  // Off for a pause it slows nothing, and running down is no load.
  run(2200, 2);
  core.OnAction("mowing.pause");
  run(1200, 2);
  EXPECT_FALSE(core.GateSlow());
}

namespace {

// An object 0.1 m round at (x, y), seen beyond the stop zone.
ObstacleSample Beyond(double x, double y, uint32_t id = 7, const char* kind = "OBJECT") {
  ObstacleSample sample = ObjectAt(x, y, id, kind);
  sample.tracks[0].zone = 0;
  return sample;
}

// Mowing two lanes of 15 m along y = 2 and y = 2.3 with obstacle_mode avoid, the body 0.4 m wide.
TestCore OnTheWay(const std::vector<JobPath>& plan = {LongLane(2, 61), LongLane(2.3, 61)}) {
  LogicConfig config;
  config.mow_with_blade = true;
  TestCore core = Ready(config);
  core.SetBodyWidth(0.4);
  core.SetTurningRadius(0.5);
  core.SetObstacleMode(3, 3);
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned(plan, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  return core;
}

// The mower at pose index of the lane at y at t, the sensors with sample; the step beside the leg, which there is
// exactly where AheadDue says so.
JobStep DriveTo(TestCore& core, int index, double t, const ObstacleSample& sample, double y = 2, bool cut_free = true) {
  core.OnPose(PoseAt(1 + 0.25 * index, y));
  core.OnJobProgress(static_cast<size_t>(index));
  core.OnObstacleStatus(sample, t);
  const bool due = core.AheadDue(t, cut_free);
  const JobStep step = core.NextAheadStep(t, cut_free);
  EXPECT_EQ(due, step.kind != JobStep::Kind::kNone) << t;
  return step;
}

JobPose At(double x, double y, double heading) {
  JobPose pose;
  pose.x = x;
  pose.y = y;
  pose.heading = heading;
  return pose;
}

// A way to the left around what lies in the middle of the question.
AheadWayAnswer WayFor(const JobStep& ask) {
  const JobPose from = ask.from.value_or(JobPose());
  const double middle = (from.x + ask.goal.x) / 2;
  AheadWayAnswer answer;
  answer.id = ask.id;
  answer.ok = true;
  answer.way = {from, At(middle - 0.75, from.y + 0.75, 0.7), At(middle, from.y + 0.9, 0),
                At(middle + 0.75, from.y + 0.75, -0.7), ask.goal};
  return answer;
}

// The object at (6, 2) seen from pose 4 on at t = 100, the way asked for and answered.
JobStep Asked(TestCore& core, const ObstacleSample& sample = Beyond(6, 2)) {
  const JobStep ask = DriveTo(core, 8, 100, sample);
  EXPECT_EQ(ask.kind, JobStep::Kind::kAheadWay);
  if (ask.kind == JobStep::Kind::kAheadWay) core.OnAheadWay(WayFor(ask));
  return ask;
}

// The object stands on until 103 s, the mower at pose 10 then.
JobStep Taken(TestCore& core) {
  Asked(core);
  for (double t = 100.1; t < 102.95; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 9, t, Beyond(6, 2)).kind, JobStep::Kind::kNone) << t;
  }
  return DriveTo(core, 10, 103.05, Beyond(6, 2));
}

}  // namespace

// No wait before an object that stands: the way around it is planned on the way there.
TEST(LogicAhead, AnObjectSeenEarlyIsDrivenAroundWithoutAStop) {
  TestCore core = OnTheWay();
  EXPECT_EQ(DriveTo(core, 4, 99, ObstacleSample{true, {}}).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.GateSlow());
  core.TakeObstacleNotes();
  const JobStep ask = Asked(core);
  // From well before the object to well behind it, wider than its circle, in the area mowed.
  EXPECT_NEAR(ask.from->x, 4.5, 1e-9);
  EXPECT_NEAR(ask.goal.x, 7.5, 1e-9);
  EXPECT_FALSE(ask.area_id.empty());
  ASSERT_EQ(ask.circles.size(), 1u);
  EXPECT_NEAR(ask.circles[0].r, 0.6, 1e-9);
  // Slow until nothing is in the way any more, the leg goes on.
  EXPECT_TRUE(core.GateSlow());
  EXPECT_TRUE(core.GateGo());
  EXPECT_TRUE(core.Circles().empty());
  for (double t = 100.1; t < 102.95; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 9, t, Beyond(6, 2)).kind, JobStep::Kind::kNone) << t;
  }
  const JobStep on = DriveTo(core, 10, 103.05, Beyond(6, 2));
  ASSERT_EQ(on.kind, JobStep::Kind::kFollowOn);
  EXPECT_EQ(on.start_index, 10u);
  EXPECT_EQ(on.leave, 14u);
  EXPECT_EQ(on.join, 26u);
  EXPECT_EQ(on.path.poses.size(), 61u);
  // The poses that are those of the path are not there twice.
  ASSERT_EQ(on.way.size(), 3u);
  EXPECT_NEAR(on.way.front().x, 5.25, 1e-9);
  // From now on it is kept out of, as it is and as from the hold.
  ASSERT_EQ(core.Circles().size(), 1u);
  EXPECT_NEAR(core.Circles()[0].r, 0.5, 1e-9);
  const auto notes = core.TakeObstacleNotes();
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_EQ(notes[0].action, "avoided");
  // 3 m of this lane, 2.5 m of the next one.
  EXPECT_NEAR(notes[0].left_out, 5.5, 1e-6);
  EXPECT_FALSE(core.GateSlow());
  EXPECT_TRUE(core.BladeWanted());
  // The rest of the plan is cut while the mower drives on, from where the way joins the path.
  EXPECT_EQ(DriveTo(core, 11, 103.1, Beyond(6, 2), 2, false).kind, JobStep::Kind::kNone);
  const JobStep cut = DriveTo(core, 11, 103.2, Beyond(6, 2));
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  EXPECT_EQ(cut.start_index, 26u);
  ASSERT_TRUE(cut.from);
  EXPECT_NEAR(cut.from->x, 7.5, 1e-9);
  EXPECT_EQ(DriveTo(core, 12, 103.3, Beyond(6, 2)).kind, JobStep::Kind::kNone);
  // On the way the job stands at the pose behind the object, the blade on.
  core.OnJobProgress(14);
  core.OnAroundStage(AroundStage::kOnWay);
  EXPECT_EQ(core.RobotState().current_path_index, 26);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_TRUE(core.FollowerActive());
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 13}, {1, 27, 60}}));
  EXPECT_TRUE(core.BladeWanted());
  core.OnAroundStage(AroundStage::kBehind);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(DriveTo(core, 30, 115, ObstacleSample{true, {}}).kind, JobStep::Kind::kNone);
  EXPECT_EQ(core.RobotState().current_path_index, 30);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  core.OnPose(PoseAt(16, 2));
  core.OnLegEnded(LegEnd::kDone, 60, Reason("DONE", ""));
  // The next lane ends where the planner cut it.
  core.OnPose(PoseAt(1, 2.3));
  const JobStep next = core.NextJobStep(140);
  ASSERT_EQ(next.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(next.path.poses.size(), 14u);
}

// The way to the next piece of a cut is asked for before the piece ends, and taken as soon as it is there.
TEST(LogicAhead, FromPieceToPieceItGoesOnWithoutAStop) {
  TestCore core = OnTheWay();
  Taken(core);
  ASSERT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
  core.OnAroundStage(AroundStage::kBehind);
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 13}, {1, 27, 60}}));
  core.OnPose(PoseAt(16, 2));
  core.OnLegEnded(LegEnd::kDone, 60, Reason("DONE", ""));
  core.OnPose(PoseAt(1, 2.3));
  ASSERT_EQ(core.NextJobStep(140).kind, JobStep::Kind::kFollow);
  const JobStep ask = DriveTo(core, 4, 141, Beyond(6, 2), 2.3);
  ASSERT_EQ(ask.kind, JobStep::Kind::kAheadWay);
  EXPECT_NEAR(ask.from->x, 4.25, 1e-9);
  EXPECT_NEAR(ask.goal.x, 7.75, 1e-9);
  ASSERT_EQ(ask.circles.size(), 1u);
  EXPECT_EQ(DriveTo(core, 5, 141.1, Beyond(6, 2), 2.3).kind, JobStep::Kind::kNone);
  core.OnAheadWay(WayFor(ask));
  const JobStep on = DriveTo(core, 5, 141.2, Beyond(6, 2), 2.3);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollowOn);
  EXPECT_EQ(on.leave, 13u);
  EXPECT_EQ(on.join, 27u);
  EXPECT_EQ(core.Circles().size(), 1u);
  // No other cut for it.
  EXPECT_EQ(DriveTo(core, 6, 141.3, Beyond(6, 2), 2.3).kind, JobStep::Kind::kNone);
}

// Persons and animals are never driven around, nor what nobody knows: the hold alone decides.
TEST(LogicAhead, NothingIsPlannedOrTakenWithAnythingButObjectsAround) {
  for (const char* kind : {"PERSON", "ANIMAL", "UNKNOWN"}) {
    TestCore core = OnTheWay();
    EXPECT_EQ(DriveTo(core, 8, 100, Beyond(6, 2, 7, kind)).kind, JobStep::Kind::kNone) << kind;
    ObstacleSample both = Beyond(6, 2);
    both.tracks.push_back(Beyond(12, 5, 8, kind).tracks[0]);
    EXPECT_EQ(DriveTo(core, 8, 100.1, both).kind, JobStep::Kind::kNone) << kind;
    // It comes once the way is there.
    TestCore later = OnTheWay();
    Asked(later);
    for (double t = 100.1; t < 103.5; t += 0.1) {
      EXPECT_EQ(DriveTo(later, 9, t, t < 102 ? Beyond(6, 2) : both).kind, JobStep::Kind::kNone) << kind << t;
    }
    EXPECT_TRUE(later.Circles().empty());
    // The object turns out to be one.
    TestCore turned = OnTheWay();
    Asked(turned);
    for (double t = 100.1; t < 103.5; t += 0.1) {
      EXPECT_EQ(DriveTo(turned, 9, t, Beyond(6, 2, 7, t < 102 ? "OBJECT" : kind)).kind, JobStep::Kind::kNone) << kind;
    }
    EXPECT_TRUE(turned.Circles().empty());
  }
  // A track that cannot be read.
  TestCore core = OnTheWay();
  Asked(core);
  ObstacleSample odd = Beyond(6, 2);
  odd.tracks.push_back(Beyond(std::nan(""), 5, 8).tracks[0]);
  for (double t = 100.1; t < 103.5; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 9, t, odd).kind, JobStep::Kind::kNone) << t;
  }
}

TEST(LogicAhead, WithoutSightOrBelowAvoidNothingIsPlanned) {
  TestCore core = OnTheWay();
  ObstacleSample blind = Beyond(6, 2);
  blind.sight = false;
  EXPECT_EQ(DriveTo(core, 8, 100, blind).kind, JobStep::Kind::kNone);
  TestCore stop = OnTheWay();
  stop.SetObstacleMode(2, 3);
  EXPECT_EQ(DriveTo(stop, 8, 100, Beyond(6, 2)).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(stop.GateSlow());
  // The status stays away when the way is there.
  TestCore gone = OnTheWay();
  Asked(gone);
  for (double t = 100.1; t < 102.95; t += 0.1) DriveTo(gone, 9, t, Beyond(6, 2));
  gone.OnTick(104.5);
  EXPECT_FALSE(gone.AheadDue(104.5, true));
}

// What moves is not taken: the time counts anew, and the way is asked for again where it is now.
TEST(LogicAhead, AnObjectThatMovesIsAskedForAgain) {
  TestCore core = OnTheWay();
  const JobStep first = DriveTo(core, 6, 100, Beyond(6, 2));
  ASSERT_EQ(first.kind, JobStep::Kind::kAheadWay);
  // Not twice within a second, whatever it does.
  EXPECT_EQ(DriveTo(core, 6, 100.5, Beyond(6.5, 2)).kind, JobStep::Kind::kNone);
  const JobStep second = DriveTo(core, 6, 101.1, Beyond(6.5, 2));
  ASSERT_EQ(second.kind, JobStep::Kind::kAheadWay);
  EXPECT_NE(second.id, first.id);
  // The late answer to the first question counts for nothing.
  core.OnAheadWay(WayFor(first));
  for (double t = 101.2; t < 103.45; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 7, t, Beyond(6.5, 2)).kind, JobStep::Kind::kNone) << t;
  }
  core.OnAheadWay(WayFor(second));
  EXPECT_EQ(DriveTo(core, 7, 103.45, Beyond(6.5, 2)).kind, JobStep::Kind::kNone);
  EXPECT_EQ(DriveTo(core, 7, 103.6, Beyond(6.5, 2)).kind, JobStep::Kind::kFollowOn);
}

// An object that turns out bigger than the way was asked for is never passed on that way.
TEST(LogicAhead, AWayIsTakenOnlyWhileTheObjectLiesWithinTheCircleAskedFor) {
  TestCore core = OnTheWay();
  Asked(core);
  ObstacleSample big = Beyond(6, 2);
  big.tracks[0].radius = 0.15;
  for (double t = 100.1; t < 100.95; t += 0.1) DriveTo(core, 8, t, big);
  // 0.05 m bigger and 0.04 m on: still within. 0.06 m on: asked for again.
  big.tracks[0].x = 6.04;
  EXPECT_EQ(DriveTo(core, 8, 101.1, big).kind, JobStep::Kind::kNone);
  big.tracks[0].x = 6.06;
  EXPECT_EQ(DriveTo(core, 8, 101.2, big).kind, JobStep::Kind::kAheadWay);
}

// Without a way nothing is asked again there: the mower waits before the object as ever, only without a second wait.
TEST(LogicAhead, WithoutAWayItIsLeftToTheHold) {
  TestCore core = OnTheWay();
  const JobStep ask = DriveTo(core, 8, 100, Beyond(6, 2));
  AheadWayAnswer no;
  no.id = ask.id;
  no.code = "NO_WAY";
  core.OnAheadWay(no);
  for (double t = 100.1; t < 104; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 9, t, Beyond(6, 2)).kind, JobStep::Kind::kNone) << t;
  }
  EXPECT_TRUE(core.GateSlow());
  EXPECT_TRUE(core.Circles().empty());
  core.OnObstacleStatus(ObjectAt(6, 2), 104.1);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  core.OnLegEnded(LegEnd::kCanceled, 12, Reason("CANCELED", ""));
  const JobStep cut = core.NextJobStep(104.2);
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  EXPECT_FALSE(cut.from);
}

// The answer of the planner is looked at once more before the mower drives it with the blade on.
TEST(LogicAhead, AWayThatDoesNotFitIsNotDriven) {
  const auto driven = [](const std::function<void(std::vector<JobPose>&)>& change) {
    TestCore core = OnTheWay();
    const JobStep ask = DriveTo(core, 8, 100, Beyond(6, 2));
    AheadWayAnswer answer = WayFor(ask);
    change(answer.way);
    core.OnAheadWay(answer);
    for (double t = 100.1; t < 103.5; t += 0.1) {
      if (DriveTo(core, 9, t, Beyond(6, 2)).kind == JobStep::Kind::kFollowOn) return true;
    }
    return false;
  };
  using Way = std::vector<JobPose>;
  EXPECT_TRUE(driven([](Way&) {}));
  EXPECT_FALSE(driven([](Way& way) { way.clear(); }));
  EXPECT_FALSE(driven([](Way& way) { way.front().x -= 0.2; }));
  EXPECT_FALSE(driven([](Way& way) { way.back().y += 0.2; }));
  EXPECT_FALSE(driven([](Way& way) { way.back().heading = 3.0; }));
  EXPECT_FALSE(driven([](Way& way) { way[2].x = std::nan(""); }));
  EXPECT_FALSE(driven([](Way& way) { way[2].y = std::nan(""); }));
  EXPECT_FALSE(driven([](Way& way) { way[2].heading = std::nan(""); }));
  EXPECT_FALSE(driven([](Way& way) { way[2].y = 2.55; })) << "through the circle";
  EXPECT_FALSE(driven([](Way& way) {
    way[1].heading = way[2].heading = M_PI;
  })) << "backwards";
}

// The circles kept are looked at too, not only the new one.
TEST(LogicAhead, AWayThroughAnObjectPassedBeforeIsNotDriven) {
  for (const double y : {3.2, 2.0}) {
    TestCore core = OnTheWay();
    Taken(core);
    ASSERT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
    core.OnAroundStage(AroundStage::kBehind);
    core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 13}, {1, 27, 60}}));
    ObstacleSample both = Beyond(6, 2);
    both.tracks.push_back(Beyond(12, 2, 8).tracks[0]);
    const JobStep ask = DriveTo(core, 30, 120, both);
    ASSERT_EQ(ask.kind, JobStep::Kind::kAheadWay);
    EXPECT_EQ(ask.circles.size(), 2u);
    AheadWayAnswer answer = WayFor(ask);
    answer.way.front().heading = M_PI;
    answer.way.insert(answer.way.begin() + 1, At(6.1, y, M_PI));
    core.OnAheadWay(answer);
    bool driven = false;
    for (double t = 120.1; t < 123.5; t += 0.1) {
      driven = driven || DriveTo(core, 31, t, both).kind == JobStep::Kind::kFollowOn;
    }
    EXPECT_EQ(driven, y > 3) << y;
  }
}

// Beside the lane: nothing to drive around, the mower goes by with the object kept in mind.
TEST(LogicAhead, AnObjectBesideTheLaneIsPassedWithoutAQuestion) {
  TestCore core = OnTheWay();
  const ObstacleSample beside = Beyond(6, 1.55);
  for (double t = 100; t < 102.95; t += 0.1) {
    EXPECT_EQ(DriveTo(core, 8, t, beside).kind, JobStep::Kind::kNone) << t;
  }
  EXPECT_TRUE(core.GateSlow());
  const JobStep on = DriveTo(core, 9, 103.05, beside);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollowOn);
  EXPECT_TRUE(on.way.empty());
  EXPECT_EQ(on.path.poses.size(), 61u);
  EXPECT_EQ(core.Circles().size(), 1u);
  // Farther beside it is none of its business.
  TestCore far = OnTheWay();
  for (double t = 100; t < 104; t += 0.1) {
    EXPECT_EQ(DriveTo(far, 8, t, Beyond(6, 1.3)).kind, JobStep::Kind::kNone) << t;
  }
  EXPECT_FALSE(far.GateSlow());
}

// Passed by from what was seen far off, and nearer by it lies closer to the lane: held for or planned anew.
TEST(LogicAhead, AnObjectThatLiesCloserThanItLookedIsNotPassed) {
  TestCore core = OnTheWay();
  for (double t = 100; t < 102.95; t += 0.1) DriveTo(core, 8, t, Beyond(6, 1.55));
  ASSERT_EQ(DriveTo(core, 9, 103.05, Beyond(6, 1.55)).kind, JobStep::Kind::kFollowOn);
  TestCore near = OnTheWay();
  for (double t = 100; t < 102.95; t += 0.1) DriveTo(near, 8, t, Beyond(6, 1.55));
  ASSERT_EQ(DriveTo(near, 9, 103.05, Beyond(6, 1.55)).kind, JobStep::Kind::kFollowOn);
  // 0.1 m closer to the lane, beyond the stop zone still: the way around it is asked for.
  JobStep step;
  for (double t = 103.1; t < 104.5 && step.kind != JobStep::Kind::kAheadWay; t += 0.1) {
    step = DriveTo(core, 10, t, Beyond(6, 1.65), 2, false);
  }
  EXPECT_EQ(step.kind, JobStep::Kind::kAheadWay);
  EXPECT_EQ(step.circles.size(), 1u);
  // In the stop zone: held as ever.
  near.OnObstacleStatus(ObjectAt(6, 1.65), 103.2);
  EXPECT_EQ(near.RobotState().state, "PAUSED");
}

// Far off its place settles from image to image: a new path at most once a second, nearby at once.
TEST(LogicAhead, FarOffTheObjectPassedGetsANewPathOnceASecond) {
  for (const int index : {9, 16}) {
    TestCore core = OnTheWay();
    for (double t = 100; t < 102.95; t += 0.1) DriveTo(core, index - 1, t, Beyond(6, 1.55));
    ASSERT_EQ(DriveTo(core, index, 103.05, Beyond(6, 1.55)).kind, JobStep::Kind::kFollowOn);
    double t = 103.1;
    while (t < 105 && DriveTo(core, index, t, Beyond(6.06, 1.55), 2, false).kind != JobStep::Kind::kFollowOn) t += 0.1;
    EXPECT_NEAR(t, index == 9 ? 104.1 : 103.1, 0.06) << index;
    EXPECT_EQ(core.Circles().size(), 1u);
  }
}

// Where the lane turns on the spot the body needs its turning circle, not only its place before and after the turn.
TEST(LogicAhead, AnObjectInTheTurnOfACornerIsDrivenAround) {
  for (const bool corner : {true, false}) {
    JobPath path;
    for (int i = 0; i <= 16; ++i) path.poses.push_back(At(1 + 0.25 * i, 2, 0));
    for (int i = 0; i <= 40; ++i) {
      path.poses.push_back(corner ? At(5, 2 + 0.25 * i, M_PI / 2) : At(5 + 0.25 * i, 2, 0));
    }
    for (JobPose& pose : path.poses) pose.kind = kSegmentLane;
    TestCore core = OnTheWay({path});
    JobStep step;
    for (double t = 100; t < 103.2 && step.kind == JobStep::Kind::kNone; t += 0.1) {
      step = DriveTo(core, 5, t, Beyond(5.48, 1.52));
    }
    EXPECT_EQ(step.kind, corner ? JobStep::Kind::kAheadWay : JobStep::Kind::kFollowOn) << corner;
  }
}

// More circles than the planner takes: the objects hold the mower.
TEST(LogicAhead, NoMoreObjectsThanThePlannerTakes) {
  for (const int count : {15, 16}) {
    TestCore core = OnTheWay();
    ObstacleSample sample{true, {}};
    for (int i = 0; i < count; ++i) sample.tracks.push_back(Beyond(6 + 0.01 * i, 2, 20 + i).tracks[0]);
    EXPECT_EQ(DriveTo(core, 6, 100, sample).kind, count == 15 ? JobStep::Kind::kAheadWay : JobStep::Kind::kNone);
  }
}

TEST(LogicAhead, TooNearItIsLeftToTheHold) {
  // Already where the way would have to begin.
  TestCore core = OnTheWay();
  EXPECT_EQ(DriveTo(core, 15, 100, Beyond(6, 2)).kind, JobStep::Kind::kNone);
  // There when the object stood long enough.
  TestCore late = OnTheWay();
  Asked(late);
  for (double t = 100.1; t < 104; t += 0.1) {
    EXPECT_EQ(DriveTo(late, t < 102 ? 9 : 14, t, Beyond(6, 2)).kind, JobStep::Kind::kNone) << t;
  }
  EXPECT_TRUE(late.Circles().empty());
  // So near that the follower would get it behind where it begins, 4.5 m along the lane.
  for (const double x : {4.3, 4.4}) {
    TestCore close = OnTheWay();
    Asked(close);
    for (double t = 100.1; t < 102.95; t += 0.1) DriveTo(close, 9, t, Beyond(6, 2));
    close.OnPose(PoseAt(x, 2));
    close.OnJobProgress(13);
    close.OnObstacleStatus(Beyond(6, 2), 103.05);
    EXPECT_EQ(close.AheadDue(103.05, true), x < 4.35) << x;
  }
}

// Nothing is asked for or taken once anything else decides about the mower.
TEST(LogicAhead, WhateverStopsTheMowerEndsTheQuestion) {
  const std::vector<std::pair<const char*, std::function<void(TestCore&)>>> causes = {
      {"pause", [](TestCore& core) { core.OnAction("mowing.pause"); }},
      {"emergency",
       [](TestCore& core) {
         HardwareSnapshot hw = Healthy();
         hw.emergency = true;
         core.OnHardwareStatus(hw);
       }},
      {"position", [](TestCore& core) { core.OnPose(PoseAt(3, 2, 0.5f)); }},
      {"skip path", [](TestCore& core) { core.OnAction("mowing.skip_path"); }},
      {"skip area", [](TestCore& core) { core.OnAction("mowing.skip_area"); }},
      {"stop", [](TestCore& core) { core.OnAction("mowing.abort"); }},
      {"turn slid", [](TestCore& core) { core.OnTurnBack(true); }},
      {"outside",
       [](TestCore& core) {
         core.OnDrivableAreas({{{0, 2.3}, {20, 2.3}, {20, 8}, {0, 8}}}, {});
         core.OnPose(PoseAt(3.25, 2));
       }},
  };
  for (const auto& [name, stop] : causes) {
    TestCore core = OnTheWay();
    Asked(core);
    for (double t = 100.1; t < 102.95; t += 0.1) DriveTo(core, 9, t, Beyond(6, 2));
    core.OnObstacleStatus(Beyond(6, 2), 103.05);
    ASSERT_TRUE(core.AheadDue(103.05, true)) << name;
    stop(core);
    EXPECT_FALSE(core.AheadDue(103.06, true)) << name;
    EXPECT_EQ(core.NextAheadStep(103.06, true).kind, JobStep::Kind::kNone) << name;
    EXPECT_TRUE(core.Circles().empty()) << name;
  }
}

// Stopped on the way around, the mower goes on around the object to where the way joined the path, the blade on.
TEST(LogicAhead, StoppedOnTheWayItGoesOnAsADetour) {
  TestCore core = OnTheWay();
  ASSERT_EQ(Taken(core).kind, JobStep::Kind::kFollowOn);
  core.OnAroundStage(AroundStage::kOnWay);
  core.OnPose(PoseAt(5.5, 2.8));
  ObstacleSample person = Beyond(6, 2);
  person.tracks.push_back(ObjectAt(6.5, 2.8, 9, "PERSON").tracks[0]);
  core.OnObstacleStatus(person, 108);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
  EXPECT_FALSE(core.GateGo());
  EXPECT_FALSE(core.BladeWanted());
  core.OnLegEnded(LegEnd::kCanceled, 14, Reason("CANCELED", ""));
  for (double t = 108.1; t < 125; t += 0.1) core.OnObstacleStatus(Beyond(6, 2), t);
  ASSERT_EQ(core.RobotState().state, "MOWING");
  const JobStep detour = core.NextJobStep(126);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_NEAR(detour.goal.x, 7.5, 1e-9);
  EXPECT_FALSE(detour.area_id.empty());
}

// The way keeps more off the object than the lanes do: it was planned for a wider circle.
TEST(LogicAhead, OnTheWayTheObjectHoldsOnceItLiesOutsideTheCircleAskedFor) {
  TestCore core = OnTheWay();
  ASSERT_EQ(Taken(core).kind, JobStep::Kind::kFollowOn);
  core.OnObstacleStatus(ObjectAt(6.08, 2), 103.2);
  EXPECT_EQ(core.RobotState().state, "MOWING");
  core.OnObstacleStatus(ObjectAt(6.12, 2), 103.3);
  EXPECT_EQ(core.RobotState().state, "PAUSED");
}

// What looked like an object from afar and turns out to be an animal holds the mower, circle or not.
TEST(LogicAhead, AnObjectThatTurnsOutToBeAnAnimalHoldsOnTheWay) {
  for (const char* kind : {"OBJECT", "ANIMAL", "PERSON"}) {
    TestCore core = OnTheWay();
    ASSERT_EQ(Taken(core).kind, JobStep::Kind::kFollowOn);
    core.OnAroundStage(AroundStage::kOnWay);
    core.OnPose(PoseAt(5.0, 2.6));
    core.OnObstacleStatus(ObjectAt(6, 2, 7, kind), 106);
    EXPECT_EQ(core.RobotState().state, std::string(kind) == "OBJECT" ? "MOWING" : "PAUSED") << kind;
    EXPECT_EQ(core.BladeWanted(), std::string(kind) == "OBJECT") << kind;
  }
}

// Before the way begins it stops on the lane and goes on along it.
TEST(LogicAhead, StoppedBeforeTheWayItGoesOnAlongTheLane) {
  TestCore core = OnTheWay();
  ASSERT_EQ(Taken(core).kind, JobStep::Kind::kFollowOn);
  ASSERT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 13}}));
  core.OnAction("mowing.pause");
  core.OnLegEnded(LegEnd::kCanceled, 12, Reason("CANCELED", ""));
  core.OnPose(PoseAt(4, 2));
  core.OnAction("mowing.continue");
  const JobStep on = core.NextJobStep(110);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(on.start_index, 12u);
  // Up to where it leaves the lane.
  EXPECT_EQ(on.path.poses.size(), 15u);
}

// A cut that fails or does not begin where it was asked for leaves the pieces the logic cut itself.
TEST(LogicAhead, ACutThatDoesNotFitLeavesThePiecesAsTheyAre) {
  CutAnswer failed;
  failed.code = "SEARCH_LIMIT";
  for (const CutAnswer& answer : {failed, Pieces({}), Pieces({{0, 30, 60}}), Pieces({{0, 20, 60}}),
                                  Pieces({{0, 26, 90}})}) {
    TestCore core = OnTheWay();
    Taken(core);
    ASSERT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
    core.OnCutAnswer(answer);
    EXPECT_EQ(core.Circles().size(), 1u);
    EXPECT_EQ(DriveTo(core, 12, 103.3, Beyond(6, 2)).kind, JobStep::Kind::kNone);
    core.OnAroundStage(AroundStage::kBehind);
    core.OnPose(PoseAt(16, 2));
    core.OnLegEnded(LegEnd::kDone, 60, Reason("DONE", ""));
    core.OnPose(PoseAt(1, 2.3));
    const JobStep next = core.NextJobStep(140);
    ASSERT_EQ(next.kind, JobStep::Kind::kFollow);
    EXPECT_EQ(next.path.poses.size(), 16u);
  }
}

// The cut gives the piece another end than the follower was given: it gets the rest of it on the way.
TEST(LogicAhead, AnotherEndOfThePieceIsFollowedOnTo) {
  TestCore core = OnTheWay();
  Taken(core);
  ASSERT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
  core.OnCutAnswer(Pieces({{0, 26, 50}, {1, 0, 13}}));
  EXPECT_EQ(DriveTo(core, 12, 103.3, Beyond(6, 2)).kind, JobStep::Kind::kNone);
  core.OnAroundStage(AroundStage::kBehind);
  // Not while a turn on the spot slid and the mower drives back to its place, nor until the blade runs again.
  core.OnTurnBack(true);
  EXPECT_EQ(DriveTo(core, 30, 109, ObstacleSample{true, {}}).kind, JobStep::Kind::kNone);
  core.OnTurnBack(false);
  EXPECT_EQ(DriveTo(core, 30, 109.1, ObstacleSample{true, {}}).kind, JobStep::Kind::kNone);
  core.OnHardwareStatus(Blade(0));
  core.OnHardwareStatus(Blade(2900));
  for (double t = 109.2; t < 115; t += 0.5) core.OnTick(t);
  const JobStep on = DriveTo(core, 30, 115, ObstacleSample{true, {}});
  ASSERT_EQ(on.kind, JobStep::Kind::kFollowOn);
  EXPECT_TRUE(on.way.empty());
  EXPECT_EQ(on.path.poses.size(), 51u);
  EXPECT_EQ(on.start_index, 30u);
  EXPECT_EQ(DriveTo(core, 31, 115.1, ObstacleSample{true, {}}).kind, JobStep::Kind::kNone);
}

namespace {

// On the second lane up to pose 15 as the logic cut it, the cut of the planner still on its way.
TestCore OnTheNextLane() {
  TestCore core = OnTheWay();
  Taken(core);
  EXPECT_EQ(DriveTo(core, 11, 103.2, Beyond(6, 2)).kind, JobStep::Kind::kCut);
  core.OnAroundStage(AroundStage::kBehind);
  core.OnPose(PoseAt(16, 2));
  core.OnLegEnded(LegEnd::kDone, 60, Reason("DONE", ""));
  core.OnPose(PoseAt(1, 2.3));
  EXPECT_EQ(core.NextJobStep(140).path.poses.size(), 16u);
  return core;
}

}  // namespace

// A late cut never leads along the lane through the object: without the piece the mower is on it changes nothing there.
TEST(LogicAhead, ACutWithoutThePieceTheMowerIsOnChangesNothingOnIt) {
  TestCore core = OnTheNextLane();
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 30, 60}}));
  for (int i = 1; i < 15; ++i) {
    const JobStep step = DriveTo(core, i, 141 + i, ObstacleSample{true, {}}, 2.3);
    if (step.kind == JobStep::Kind::kFollowOn) {
      EXPECT_FALSE(step.way.empty());
      EXPECT_LE(step.leave, 15u);
    }
  }
  core.OnPose(PoseAt(4.75, 2.3));
  core.OnLegEnded(LegEnd::kDone, 15, Reason("DONE", ""));
  const JobStep detour = core.NextJobStep(160);
  ASSERT_EQ(detour.kind, JobStep::Kind::kDetour);
  EXPECT_NEAR(detour.goal.x, 8.5, 1e-9);
}

// A piece the logic cut without a look at the ways that none leads to: the planner cuts the plan, nothing else is lost.
TEST(LogicAhead, WithoutAWayToAPieceOfItsOwnCutThePlannerCuts) {
  TestCore core = OnTheWay();
  Taken(core);
  core.OnAroundStage(AroundStage::kOnWay);
  core.OnLegEnded(LegEnd::kCanceled, 14, Reason("CANCELED", ""));
  ASSERT_EQ(core.NextJobStep(110).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  ASSERT_EQ(core.NextJobStep(111).kind, JobStep::Kind::kDetour);
  core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  EXPECT_EQ(core.NextJobStep(112).kind, JobStep::Kind::kCut);
  EXPECT_EQ(core.Circles().size(), 1u);
  // None to a piece of the planner's cut either: the objects hold the mower like stop from then on.
  core.OnCutAnswer(Pieces({{0, 30, 60}, {1, 0, 13}}));
  for (int i = 0; i < 2; ++i) {
    ASSERT_EQ(core.NextJobStep(113 + i).kind, JobStep::Kind::kDetour);
    core.OnLegEnded(LegEnd::kNoWay, 0, Reason("TRANSIT_FAILED", "no way"));
  }
  EXPECT_TRUE(core.Circles().empty());
  core.OnPose(PoseAt(8.5, 2));
  JobStep step = core.NextJobStep(116);
  if (step.kind == JobStep::Kind::kApproach) {
    core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
    step = core.NextJobStep(117);
  }
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(DriveTo(core, 31, 118, Beyond(12, 2, 8)).kind, JobStep::Kind::kNone);
  EXPECT_FALSE(core.GateSlow());
}

// The cut comes at the very end of a piece and leaves more of it: none of it is lost.
TEST(LogicAhead, AtItsEndAPieceTheCutMadeLongerGoesOn) {
  TestCore core = OnTheNextLane();
  core.OnPose(PoseAt(4.75, 2.3));
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 20}, {1, 30, 60}}));
  core.OnLegEnded(LegEnd::kDone, 15, Reason("DONE", ""));
  const JobStep rest = core.NextJobStep(160);
  ASSERT_EQ(rest.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(rest.start_index, 15u);
  EXPECT_EQ(rest.path.poses.size(), 21u);
}

// The cut has no piece where the way the mower took meanwhile joins the path: asked for again from there.
TEST(LogicAhead, ACutThatMissesTheWayTakenMeanwhileIsAskedForAgain) {
  TestCore core = OnTheNextLane();
  const ObstacleSample clear{true, {}};
  const JobStep ask = DriveTo(core, 4, 141, clear, 2.3, false);
  ASSERT_EQ(ask.kind, JobStep::Kind::kAheadWay);
  core.OnAheadWay(WayFor(ask));
  const JobStep on = DriveTo(core, 5, 141.2, clear, 2.3, false);
  ASSERT_EQ(on.kind, JobStep::Kind::kFollowOn);
  EXPECT_FALSE(on.way.empty());
  core.OnCutAnswer(Pieces({{0, 26, 60}, {1, 0, 13}, {1, 30, 60}}));
  const JobStep cut = DriveTo(core, 6, 141.3, clear, 2.3);
  ASSERT_EQ(cut.kind, JobStep::Kind::kCut);
  EXPECT_EQ(cut.start_index, on.join);
}

// A follower that does not take the path in place of the other one is not asked again on it.
TEST(LogicAhead, AFollowerThatRefusesIsNotAskedAgainOnThePath) {
  TestCore core = OnTheWay();
  Taken(core);
  core.OnLegEnded(LegEnd::kCanceled, 10, Reason("FOLLOWER_REFUSED", ""));
  EXPECT_EQ(core.RobotState().state, "MOWING");
  const JobStep rest = core.NextJobStep(106);
  ASSERT_EQ(rest.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(rest.path.poses.size(), 15u);
  EXPECT_EQ(DriveTo(core, 11, 107, Beyond(6, 2)).kind, JobStep::Kind::kCut);
  EXPECT_EQ(DriveTo(core, 12, 107.1, Beyond(6, 2)).kind, JobStep::Kind::kNone);
}

// A new plan forgets the way asked for and the places without one.
TEST(LogicAhead, ANewPlanBeginsAnew) {
  TestCore core = OnTheWay();
  const JobStep ask = DriveTo(core, 8, 100, Beyond(6, 2));
  AheadWayAnswer no;
  no.id = ask.id;
  no.code = "NO_WAY";
  core.OnAheadWay(no);
  EXPECT_EQ(DriveTo(core, 8, 101.5, Beyond(6, 2)).kind, JobStep::Kind::kNone);
  auto garden = Garden();
  garden[0].shape = 1;
  core.OnMowMap(garden, Reason());
  core.OnLegEnded(LegEnd::kCanceled, 8, Reason("CANCELED", ""));
  core.OnAction("mowing.continue");
  ASSERT_EQ(core.NextJobStep(110).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({LongLane(2, 61), LongLane(2.3, 61)}, "fp");
  JobStep step = core.NextJobStep(110);
  if (step.kind == JobStep::Kind::kApproach) {
    core.OnLegEnded(LegEnd::kDone, 0, Reason("DONE", ""));
    step = core.NextJobStep(111);
  }
  ASSERT_EQ(step.kind, JobStep::Kind::kFollow);
  EXPECT_EQ(DriveTo(core, 8, 112, Beyond(6, 2)).kind, JobStep::Kind::kAheadWay);
}
