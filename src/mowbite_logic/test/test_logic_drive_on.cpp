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
