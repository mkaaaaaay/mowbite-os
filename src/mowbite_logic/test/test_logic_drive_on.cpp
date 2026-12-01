#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mowbite_logic/logic_core.h"
#include "logic_test_core.h"

using namespace mowbite_logic;

namespace {

HardwareSnapshot Healthy() {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  return hw;
}

HardwareSnapshot Blocked(int reason = kEmergencyCollision) {
  HardwareSnapshot hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = reason;
  return hw;
}

PoseSnapshot At(double x, double y, float accuracy = 0.02f) {
  PoseSnapshot pose;
  pose.x = x;
  pose.y = y;
  pose.position_accuracy = accuracy;
  pose.orientation_accuracy = 0.01f;
  pose.orientation_valid = true;
  return pose;
}

// In the field at (2, 0.5), the driver reporting and no emergency.
TestCore Running() {
  TestCore core{LogicConfig()};
  core.OnHardwareStatus(Healthy());
  core.OnCapabilities(true);
  core.OnPose(At(2.0, 0.5));
  return core;
}

// As Running, after an emergency released at (2, 0.5).
TestCore Released() {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  core.OnHardwareStatus(Healthy());
  return core;
}

}  // namespace

TEST(DriveOn, AStartAloneLocksNothing) {
  TestCore core{LogicConfig()};
  // Until the driver reports the mower counts as stopped; that is the start, not a stop that hit.
  core.OnHardwareTimeout();
  EXPECT_TRUE(core.Emergency());
  EXPECT_FALSE(core.DriveOnAllowed());
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  core.OnHardwareStatus(Healthy());
  core.OnPose(At(2.0, 0.5));
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, ADriverWithoutTelemetryAtTheStartLocksNothing) {
  TestCore core{LogicConfig()};
  HardwareSnapshot hw = Healthy();
  hw.telemetry_ok = false;
  core.OnHardwareStatus(hw);
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  core.OnHardwareStatus(Healthy());
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, AnEmergencyLocksUntilOneMetreFromWhereItWasReleased) {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  EXPECT_FALSE(core.DriveOnAllowed());
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  // Moved by hand in the emergency: the place is where it ends.
  core.OnPose(At(5.0, 0.5));
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(2.0, 0.5));
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.Emergency());
  EXPECT_FALSE(core.DriveOnAllowed());
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 2.0);
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->second, 0.5);
  core.OnPose(At(2.99, 0.5));
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(2.0, -0.49));
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(2.6, 1.3));
  EXPECT_TRUE(core.DriveOnAllowed());
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  // Free stays free near the place.
  core.OnPose(At(2.0, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, EveryKindOfEmergencyLocks) {
  for (const int reason : {kEmergencyLatch, kEmergencyStop, kEmergencyLift, kEmergencyCollision}) {
    TestCore core = Running();
    core.OnHardwareStatus(Blocked(reason));
    core.OnHardwareStatus(Healthy());
    EXPECT_TRUE(core.DriveOnLockNow().locked) << reason;
    EXPECT_FALSE(core.DriveOnAllowed()) << reason;
  }
}

TEST(DriveOn, AnEmergencyInTheFirstReportOfTheDriverLocks) {
  TestCore core{LogicConfig()};
  core.OnHardwareStatus(Blocked(kEmergencyLatch));
  core.OnPose(At(2.0, 0.5));
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.DriveOnAllowed());
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(3.0, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, TelemetryLostAfterItWasThereLocks) {
  TestCore core = Running();
  core.OnHardwareTimeout();
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(2.0, 1.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, TheRestartHoldLocks) {
  TestCore core{LogicConfig()};
  core.SetRestartHold(true);
  core.OnHardwareStatus(Healthy());
  core.OnPose(At(2.0, 0.5));
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.SetRestartHold(false);
  EXPECT_FALSE(core.Emergency());
  EXPECT_FALSE(core.DriveOnAllowed());
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(1.0, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, WithoutAGoodPositionItStaysLocked) {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  core.OnPose(At(2.0, 0.5, 0.5f));
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  // No place yet, and a way measured with a bad position frees nothing.
  core.OnPose(At(6.0, 0.5, 0.5f));
  EXPECT_FALSE(core.DriveOnAllowed());
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  // The first good position is the place.
  core.OnPose(At(6.0, 0.5));
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 6.0);
  core.OnPose(At(7.5, 0.5, 0.5f));
  EXPECT_FALSE(core.DriveOnAllowed());
  PoseSnapshot no_heading = At(7.5, 0.5);
  no_heading.orientation_valid = false;
  core.OnPose(no_heading);
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(7.0, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, WithoutAnyPositionThePlaceIsTheFirstOneAfter) {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  core.OnPoseTimeout();
  core.OnHardwareStatus(Healthy());
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(4.0, 4.0));
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->second, 4.0);
  EXPECT_FALSE(core.DriveOnAllowed());
}

TEST(DriveOn, ANewEmergencyMovesThePlace) {
  TestCore core = Released();
  core.OnPose(At(2.6, 0.5));
  core.OnHardwareStatus(Blocked(kEmergencyStop));
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnHardwareStatus(Healthy());
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 2.6);
  // One metre from the first place, 0.4 m from the second.
  core.OnPose(At(3.0, 0.5));
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(3.6, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, AJumpOfThePositionMovesThePlaceAndLocksNothing) {
  TestCore core = Running();
  core.OnPositionJump(4.0, 0.5, 2.0, true);
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  EXPECT_TRUE(core.DriveOnAllowed());

  TestCore locked = Released();
  // The estimate moved, not the mower: the metre counts from where it is now.
  locked.OnPositionJump(4.0, 0.5, 2.0, true);
  EXPECT_TRUE(locked.DriveOnLockNow().locked);
  EXPECT_FALSE(locked.DriveOnLockNow().place.has_value());
  // Not from the pose of before the jump.
  locked.OnHardwareStatus(Healthy());
  EXPECT_FALSE(locked.DriveOnLockNow().place.has_value());
  locked.OnPose(At(4.0, 0.5));
  EXPECT_FALSE(locked.DriveOnAllowed());
  ASSERT_TRUE(locked.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(locked.DriveOnLockNow().place->first, 4.0);
  locked.OnPose(At(5.0, 0.5));
  EXPECT_TRUE(locked.DriveOnAllowed());
}

TEST(DriveOn, AnEmergencyReleasedRightAfterAJumpWaitsForTheNextPosition) {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  core.OnPositionJump(4.0, 0.5, 2.0, false);
  core.OnHardwareStatus(Healthy());
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(4.0, 0.5));
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 4.0);
  EXPECT_FALSE(core.DriveOnAllowed());
}

TEST(DriveOn, AnObjectThatHoldsForbidsItOnlyWhileItHolds) {
  TestCore core = Running();
  core.SetObstacleMode(2, 2);
  core.OnObstacleStatus({true, {{1, "OBJECT", true, true, 0.3, 2, 0.0, 0.0, 0.0, 0.0}}}, 0);
  EXPECT_FALSE(core.DriveOnAllowed());
  EXPECT_FALSE(core.DriveOnLockNow().locked);
  for (double t = 0.1; t < 31.0; t += 0.1) core.OnObstacleStatus({true, {}}, t);
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, ALockFromBeforeTheRestartStands) {
  TestCore core{LogicConfig()};
  core.RestoreDriveOnLock(true, 2.0, 0.5);
  core.OnHardwareTimeout();
  core.OnHardwareStatus(Healthy());
  core.OnPose(At(2.5, 0.5));
  EXPECT_FALSE(core.DriveOnAllowed());
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 2.0);
  core.OnPose(At(3.0, 0.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, ALockFromBeforeWithoutAPlaceTakesTheFirstGoodPosition) {
  TestCore core{LogicConfig()};
  core.RestoreDriveOnLock(false, 0.0, 0.0);
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(2.0, 0.5));
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_FALSE(core.DriveOnAllowed());
  core.OnPose(At(2.0, 1.5));
  EXPECT_TRUE(core.DriveOnAllowed());
}

TEST(DriveOn, APlaceFromBeforeThatIsNoNumberCountsAsNone) {
  TestCore core{LogicConfig()};
  core.RestoreDriveOnLock(true, std::numeric_limits<double>::quiet_NaN(), 0.5);
  core.OnHardwareStatus(Healthy());
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnPose(At(2.0, 0.5));
  EXPECT_FALSE(core.DriveOnAllowed());
  TestCore other{LogicConfig()};
  other.RestoreDriveOnLock(true, 0.5, std::numeric_limits<double>::infinity());
  EXPECT_TRUE(other.DriveOnLockNow().locked);
  EXPECT_FALSE(other.DriveOnLockNow().place.has_value());
}

TEST(DriveOn, ARestartHoldDropsThePlaceFromBefore) {
  TestCore core{LogicConfig()};
  core.RestoreDriveOnLock(true, 2.0, 0.5);
  core.SetRestartHold(true);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.OnHardwareStatus(Healthy());
  core.OnPose(At(8.0, 0.5));
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
  core.SetRestartHold(false);
  ASSERT_TRUE(core.DriveOnLockNow().place.has_value());
  EXPECT_DOUBLE_EQ(core.DriveOnLockNow().place->first, 8.0);
  EXPECT_FALSE(core.DriveOnAllowed());
}

TEST(DriveOn, RestoredInAnEmergencyItKeepsNoPlace) {
  TestCore core = Running();
  core.OnHardwareStatus(Blocked());
  core.RestoreDriveOnLock(true, 9.0, 9.0);
  EXPECT_TRUE(core.DriveOnLockNow().locked);
  EXPECT_FALSE(core.DriveOnLockNow().place.has_value());
}

TEST(DriveOnFile, ALockComesBackAsItWasWritten) {
  DriveOnLock lock;
  EXPECT_FALSE(ParseDriveOnLock(DriveOnLockText(lock)).locked);
  lock.locked = true;
  DriveOnLock back = ParseDriveOnLock(DriveOnLockText(lock));
  EXPECT_TRUE(back.locked);
  EXPECT_FALSE(back.place.has_value());
  lock.place = {-12.345678, 0.25};
  back = ParseDriveOnLock(DriveOnLockText(lock));
  EXPECT_TRUE(back.locked);
  ASSERT_TRUE(back.place.has_value());
  EXPECT_DOUBLE_EQ(back.place->first, -12.345678);
  EXPECT_DOUBLE_EQ(back.place->second, 0.25);
}

TEST(DriveOnFile, WhatCannotBeReadLocksWithoutAPlace) {
  for (const char* text : {"", "{", "[]", "null", "{}", "{\"locked\":1}", "{\"locked\":\"false\"}",
                           "{\"x\":1.0,\"y\":2.0}"}) {
    const DriveOnLock lock = ParseDriveOnLock(text);
    EXPECT_TRUE(lock.locked) << text;
    EXPECT_FALSE(lock.place.has_value()) << text;
  }
}

TEST(DriveOnFile, APlaceThatIsNotTwoNumbersIsNone) {
  for (const char* text : {"{\"locked\":true,\"x\":1.0}", "{\"locked\":true,\"x\":\"1\",\"y\":2.0}",
                           "{\"locked\":true,\"x\":null,\"y\":2.0}", "{\"locked\":true,\"x\":1e999,\"y\":2.0}"}) {
    const DriveOnLock lock = ParseDriveOnLock(text);
    EXPECT_TRUE(lock.locked) << text;
    EXPECT_FALSE(lock.place.has_value()) << text;
  }
  // Free is free, whatever else the file holds.
  EXPECT_FALSE(ParseDriveOnLock("{\"locked\":false,\"x\":1.0,\"y\":2.0}").locked);
  EXPECT_FALSE(ParseDriveOnLock("{\"locked\":false,\"x\":1.0,\"y\":2.0}").place.has_value());
}

namespace {

// A lane along y = 2 from x = 1, its poses 0.5 m apart, heading east.
JobPath Lane(int poses = 5) {
  JobPath path;
  for (int i = 0; i < poses; ++i) path.poses.push_back({1.0 + 0.5 * i, 2.0, 0.0, kSegmentLane});
  return path;
}

std::vector<double> Xs(const std::vector<JobPose>& poses) {
  std::vector<double> xs;
  for (const JobPose& pose : poses) xs.push_back(std::round(pose.x * 1000.0) / 1000.0);
  return xs;
}

PoseSnapshot Heading(double x, double y, double heading = 0.0) {
  PoseSnapshot pose = At(x, y);
  pose.heading = heading;
  return pose;
}

// Mowing the lane, 0.6 m along it, with a station on the lawn.
TestCore OnTheLane() {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  TestCore core{config};
  core.OnMapStatus(MapDatum::kMatch, "");
  HardwareSnapshot hw = Healthy();
  hw.blade.ok = hw.left.ok = hw.right.ok = true;
  core.OnHardwareStatus(hw);
  core.OnCapabilities(true);
  core.OnBladeAllowed(true);
  core.OnPose(Heading(1.0, 2.0));
  core.OnMowMap({{"lawn", "Lawn", true, 7}}, Reason());
  core.OnMapDock(DockPose{-1.0, 0.0, M_PI});
  core.OnDrivableAreas({{{-2.0, -3.0}, {6.0, -3.0}, {6.0, 3.0}, {-2.0, 3.0}}}, {});
  EXPECT_EQ(core.OnAction("mowing.start"), ActionResult::kDone);
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  core.OnJobPlanned({Lane(), Lane()}, "fp");
  EXPECT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kFollow);
  core.OnJobProgress(1);
  core.OnPose(Heading(1.6, 2.0));
  return core;
}

}  // namespace

TEST(LaneAhead, TheRestOfTheLaneInStepsFromJustAheadOfTheMower) {
  const std::vector<JobPose> ahead = LaneAhead(Lane(), 1, 1.6, 2.05, 0.1);
  // 0.1 m ahead of where the mower lies on it, then 0.2 m apart at most with every pose of the lane, to its end.
  EXPECT_EQ(Xs(ahead), (std::vector<double>{1.7, 1.9, 2.0, 2.2, 2.4, 2.5, 2.7, 2.9, 3.0}));
  for (const JobPose& pose : ahead) {
    EXPECT_DOUBLE_EQ(pose.y, 2.0);
    EXPECT_DOUBLE_EQ(pose.heading, 0.0);
    EXPECT_EQ(pose.kind, kSegmentLane);
  }
}

TEST(LaneAhead, AtMostTheLengthOfADriveOn) {
  const std::vector<JobPose> ahead = LaneAhead(Lane(21), 1, 1.6, 2.0, 0.0);
  ASSERT_FALSE(ahead.empty());
  EXPECT_LE(ahead.back().x, 1.6 + kDriveOnLengthM + 1e-9);
  EXPECT_GT(ahead.back().x, 1.6 + kDriveOnLengthM - kDriveOnStepM);
  for (size_t i = 1; i < ahead.size(); ++i) EXPECT_LE(ahead[i].x - ahead[i - 1].x, kDriveOnStepM + 1e-9);
}

TEST(LaneAhead, NoneForAMowerBesideTheLaneOrHeadingElsewhere) {
  EXPECT_FALSE(LaneAhead(Lane(), 1, 1.6, 2.0 + kDriveOnAsideM - 0.01, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, 2.0 + kDriveOnAsideM + 0.01, 0.0).empty());
  EXPECT_FALSE(LaneAhead(Lane(), 1, 1.6, 2.0, kDriveOnAngle - 0.01).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, 2.0, kDriveOnAngle + 0.01).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, 2.0, -kDriveOnAngle - 0.01).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, 2.0, M_PI).empty());
}

TEST(LaneAhead, TheMowerIsSoughtNearThePoseItGotTo) {
  // The count of the follower lags: a little farther on the lane still counts.
  EXPECT_EQ(Xs(LaneAhead(Lane(), 1, 2.3, 2.0, 0.0)).front(), 2.4);
  // Before the pose it got to only on the stretch that leads there.
  EXPECT_EQ(Xs(LaneAhead(Lane(), 2, 1.6, 2.0, 0.0)).front(), 1.7);
  EXPECT_TRUE(LaneAhead(Lane(), 3, 1.6, 2.0, 0.0).empty());
  // More than 1 m of the lane past it is another place.
  EXPECT_TRUE(LaneAhead(Lane(21), 1, 4.0, 2.0, 0.0).empty());
}

TEST(LaneAhead, AStretchThatIsNotMowedEndsIt) {
  JobPath path = Lane();
  path.poses[2].kind = kSegmentTransit;
  EXPECT_EQ(Xs(LaneAhead(path, 0, 1.1, 2.0, 0.0)), (std::vector<double>{1.2, 1.4, 1.5, 1.7, 1.9, 2.0}));
  EXPECT_TRUE(LaneAhead(path, 2, 2.2, 2.0, 0.0).empty());
}

TEST(LaneAhead, ATurnOfTheLaneKeepsItsPoses) {
  JobPath path = Lane(3);
  path.poses[1] = {2.0, 2.0, M_PI / 2, kSegmentLane};
  path.poses[2] = {2.0, 2.5, M_PI / 2, kSegmentLane};
  const std::vector<JobPose> ahead = LaneAhead(path, 1, 1.6, 2.0, 0.0);
  ASSERT_EQ(ahead.size(), 6u);
  EXPECT_EQ(Xs(ahead), (std::vector<double>{1.7, 1.9, 2.0, 2.0, 2.0, 2.0}));
  EXPECT_DOUBLE_EQ(ahead[2].heading, M_PI / 2);
  EXPECT_NEAR(ahead[3].y, 2.2, 1e-9);
  EXPECT_NEAR(ahead[3].heading, M_PI / 2, 1e-9);
  EXPECT_NEAR(ahead[5].y, 2.5, 1e-9);
}

TEST(LaneAhead, NoneRightAtItsEndWithoutAPathOrWithoutNumbers) {
  EXPECT_TRUE(LaneAhead(Lane(), 4, 2.95, 2.0, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(1), 0, 1.0, 2.0, 0.0).empty());
  EXPECT_TRUE(LaneAhead(JobPath(), 0, 1.0, 2.0, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(), -1, 1.6, 2.0, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 5, 1.6, 2.0, 0.0).empty());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(LaneAhead(Lane(), 1, nan, 2.0, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, nan, 0.0).empty());
  EXPECT_TRUE(LaneAhead(Lane(), 1, 1.6, 2.0, nan).empty());
  JobPath broken = Lane();
  broken.poses[2].x = nan;
  EXPECT_TRUE(LaneAhead(broken, 1, 1.6, 2.0, 0.0).empty());
}

TEST(LaneAhead, AnAnswerDrivesOnOnlyWhereItWasAskedAndWithinTheLimit) {
  EXPECT_TRUE(DriveOnAnswerFits(0.0, false));
  EXPECT_TRUE(DriveOnAnswerFits(0.0, true));
  EXPECT_TRUE(DriveOnAnswerFits(1.2, true));
  EXPECT_TRUE(DriveOnAnswerFits(kDriveOnAnswerMaxM, true));
  EXPECT_FALSE(DriveOnAnswerFits(0.01, false));
  EXPECT_FALSE(DriveOnAnswerFits(kDriveOnAnswerMaxM + 0.01, true));
  EXPECT_FALSE(DriveOnAnswerFits(-0.01, true));
  EXPECT_FALSE(DriveOnAnswerFits(std::numeric_limits<double>::quiet_NaN(), true));
  EXPECT_FALSE(DriveOnAnswerFits(std::numeric_limits<double>::infinity(), true));
}

TEST(DriveOnPoses, TheLaneAheadGoesWithTheWayHome) {
  TestCore core = OnTheLane();
  EXPECT_EQ(Xs(core.DriveOnPoses()).front(), 1.7);
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  ASSERT_EQ(core.RobotState().state, "DOCKING");
  EXPECT_EQ(Xs(core.DriveOnPoses()), (std::vector<double>{1.7, 1.9, 2.0, 2.2, 2.4, 2.5, 2.7, 2.9, 3.0}));
}

TEST(DriveOnPoses, NoneWhileTheLockStandsOrAnObjectHolds) {
  TestCore core = OnTheLane();
  core.OnHardwareStatus(Blocked());
  EXPECT_TRUE(core.DriveOnPoses().empty());
  HardwareSnapshot hw = Healthy();
  hw.blade.ok = hw.left.ok = hw.right.ok = true;
  core.OnHardwareStatus(hw);
  ASSERT_FALSE(core.Emergency());
  EXPECT_TRUE(core.DriveOnPoses().empty());
  core.OnPose(Heading(2.5, 2.0));
  EXPECT_TRUE(core.DriveOnPoses().empty());
  // 1 m from where it was released.
  core.OnPose(Heading(2.61, 2.0));
  EXPECT_EQ(Xs(core.DriveOnPoses()), (std::vector<double>{2.71, 2.91, 3.0}));
}

TEST(DriveOnPoses, NoneWithoutAGoodPosition) {
  TestCore core = OnTheLane();
  PoseSnapshot pose = Heading(1.6, 2.0);
  pose.position_accuracy = 0.5f;
  core.OnPose(pose);
  EXPECT_TRUE(core.DriveOnPoses().empty());
  pose = Heading(1.6, 2.0);
  pose.orientation_valid = false;
  core.OnPose(pose);
  EXPECT_TRUE(core.DriveOnPoses().empty());
  core.OnPose(Heading(1.6, 2.0));
  EXPECT_FALSE(core.DriveOnPoses().empty());
  core.OnPoseTimeout();
  EXPECT_TRUE(core.DriveOnPoses().empty());
}

TEST(DriveOnPoses, NoneWithoutAPlanOfTheJob) {
  TestCore fresh = Running();
  EXPECT_TRUE(fresh.DriveOnPoses().empty());
  // After a restart the job has its place and no plan yet.
  JobProgress progress;
  progress.job_id = "job";
  progress.area_id = "lawn";
  progress.index = 1;
  progress.fingerprint = "fp";
  TestCore restarted = Running();
  restarted.OnMowMap({{"lawn", "Lawn", true, 7}}, Reason());
  restarted.RestoreJob(progress);
  restarted.OnPose(Heading(1.6, 2.0));
  EXPECT_TRUE(restarted.DriveOnPoses().empty());
}

TEST(DriveOnPoses, NoneOnceTheMapChangedSinceThePlan) {
  // On the way home the plan stays for nothing else: a map of another shape ends its use.
  TestCore core = OnTheLane();
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  core.OnMowMap({{"lawn", "Lawn", true, 7}}, Reason());
  EXPECT_FALSE(core.DriveOnPoses().empty());
  core.OnMowMap({{"lawn", "Lawn", true, 8}}, Reason());
  EXPECT_TRUE(core.DriveOnPoses().empty());
  // The old shape back is no proof of the old map.
  core.OnMowMap({{"lawn", "Lawn", true, 7}}, Reason());
  EXPECT_TRUE(core.DriveOnPoses().empty());

  TestCore gone = OnTheLane();
  ASSERT_EQ(gone.OnAction("mowing.abort"), ActionResult::kDone);
  gone.OnMowMap({}, Reason("MAP_UNREADABLE", "The map is not readable"));
  EXPECT_TRUE(gone.DriveOnPoses().empty());

  TestCore unmowed = OnTheLane();
  ASSERT_EQ(unmowed.OnAction("mowing.abort"), ActionResult::kDone);
  unmowed.OnMowMap({{"lawn", "Lawn", false, 7}}, Reason());
  EXPECT_TRUE(unmowed.DriveOnPoses().empty());

  // While mowing the plan itself goes.
  TestCore mowing = OnTheLane();
  mowing.OnMowMap({{"lawn", "Lawn", true, 8}}, Reason());
  EXPECT_TRUE(mowing.DriveOnPoses().empty());
}

TEST(DriveOnPoses, ANewPlanCountsAgain) {
  TestCore core = OnTheLane();
  ASSERT_EQ(core.OnAction("mowing.abort"), ActionResult::kDone);
  core.OnMowMap({{"lawn", "Lawn", true, 8}}, Reason());
  ASSERT_TRUE(core.DriveOnPoses().empty());
  ASSERT_EQ(core.OnAction("docking.abort"), ActionResult::kDone);
  ASSERT_EQ(core.OnAction("mowing.start"), ActionResult::kDone);
  ASSERT_EQ(core.NextJobStep(0).kind, JobStep::Kind::kPlan);
  EXPECT_TRUE(core.DriveOnPoses().empty());
  core.OnJobPlanned({Lane(), Lane()}, "fp2");
  core.OnPose(Heading(1.6, 2.0));
  EXPECT_FALSE(core.DriveOnPoses().empty());
}
