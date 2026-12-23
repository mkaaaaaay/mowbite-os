// Going home by itself from a stand on the lawn nobody attends to (UnattendedPart, G100).
#include <gtest/gtest.h>

#include <string>

#include "logic_test_mower.h"

using namespace mowbite_logic;

namespace {

constexpr double kWait = 15 * kMinute;
constexpr double kLast = 60 * kMinute;

LogicConfig Config(int rain_mode = 0) {
  LogicConfig config = Mower::Config(rain_mode);
  config.mow_with_blade = true;
  return config;
}

// Mows, then stands since now for the blade the driver refused.
Mower Standing(LogicConfig config = Config()) {
  Mower m(config);
  m.Mow(5);
  m.core.OnBladeRefused("Blade motor fault", 0);
  EXPECT_EQ(m.core.RobotState().state, "PAUSED");
  m.fixed = true;
  m.Run(1);
  EXPECT_EQ(m.For(), "unattended");
  m.events.clear();
  return m;
}

// A stand that is announced right now.
Mower Announced() {
  Mower m = Standing();
  m.Run(kWait);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  return m;
}

void StaysFor(Mower& m, double seconds) {
  m.Run(seconds);
  EXPECT_EQ(m.core.RobotState().state, "PAUSED");
  EXPECT_EQ(m.Count("DOCKING"), 0);
}

// The sensors look for seconds, with a thing in the stop zone ahead or without one.
void Sees(Mower& m, bool something, double seconds) {
  ObstacleSample sample{true, {}};
  if (something) sample.tracks = {{1, "OBJECT", true, true, 0.5, 2, 8.6, 3.0, 0.2, 0.05}};
  for (double s = 0; s < seconds; ++s) {
    m.core.OnObstacleStatus(sample, m.t);
    m.Run(1);
  }
}

}  // namespace

TEST(Unattended, AfterFifteenMinutesItAnnouncesAndGoesHomeOnceWithTheBladeOff) {
  Mower m = Standing();
  const auto waiting = *m.core.RobotState().waiting;
  EXPECT_EQ(waiting.until - waiting.since, static_cast<int64_t>(kLast + kUnattendedAnnounceS));
  EXPECT_EQ(waiting.from.value() - waiting.since, static_cast<int64_t>(kWait + kUnattendedAnnounceS));
  StaysFor(m, kWait - 5);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  m.Run(6);
  EXPECT_EQ(m.Of("HOME_START", "paused_reason"), "BLADE_REFUSED");
  EXPECT_EQ(m.Of("HOME_START", "minutes"), 15);
  EXPECT_EQ(m.Of("HOME_START", "seconds"), 30);
  StaysFor(m, kUnattendedAnnounceS - 3);
  EXPECT_FALSE(m.core.BladeWanted());
  m.Run(4);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
  EXPECT_EQ(m.Of("DOCKING", "reason"), "UNATTENDED");
  EXPECT_EQ(m.Of("DOCKING", "paused_reason"), "BLADE_REFUSED");
  EXPECT_EQ(m.Of("DOCKING", "resume"), "user");
  EXPECT_EQ(m.Count("HOME_CANCELED"), 0);
  EXPECT_FALSE(m.core.BladeWanted());
  m.DockNow();
  // The job waits for the user or the next plan, never for a full battery.
  m.Charge();
  m.Run(3 * 60 * kMinute);
  EXPECT_EQ(m.For(), "");
  EXPECT_EQ(m.Count("CONTINUE_START"), 0);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

TEST(Unattended, AFailedTryIsTheOnlyOne) {
  Mower m = Announced();
  m.Run(kUnattendedAnnounceS);
  ASSERT_EQ(m.core.RobotState().state, "DOCKING");
  for (int i = 0; i < 20 && m.core.RobotState().state == "DOCKING"; ++i) {
    if (m.core.TakeDockingLeg()) m.core.OnDockingLegEnded(LegEnd::kFailed, Reason("WHEELS_SLIPPING", "stuck"));
    m.Run(30);
  }
  ASSERT_EQ(m.core.RobotState().state, "IDLE");
  m.Run(2 * kLast);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  EXPECT_EQ(m.For(), "");
}

TEST(Unattended, AnyCommandBeginsTheTimeAnewAndStopsTheAnnouncement) {
  Mower m = Announced();
  m.core.OnTouched();
  EXPECT_EQ(m.Of("HOME_CANCELED", "source"), "rpc");
  StaysFor(m, kWait - 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  m.Run(6);
  EXPECT_EQ(m.Count("HOME_START"), 2);
  // A command that does nothing else counts as well, one that is refused too.
  m.core.Command("docking.test", json::object());
  m.Collect();
  EXPECT_EQ(m.Count("HOME_CANCELED"), 2);
  m.core.OnAppAction();
  StaysFor(m, kWait - 5);
  m.core.OnRestStop();
  StaysFor(m, kWait - 5);
}

TEST(Unattended, NeverAfterAnEmergency) {
  for (const bool announced : {false, true}) {
    Mower m = announced ? Announced() : Standing();
    m.hw.emergency = true;
    m.hw.emergency_reason = kEmergencyLatch | kEmergencyCollision;
    m.Run(5);
    EXPECT_EQ(m.For(), "");
    EXPECT_EQ(m.Count("HOME_CANCELED"), announced ? 1 : 0);
    m.hw.emergency = false;
    m.hw.emergency_reason = 0;
    StaysFor(m, 2 * kLast);
    EXPECT_EQ(m.Count("HOME_START"), announced ? 1 : 0);
  }
}

TEST(Unattended, SomethingInTheWayKeepsItAndStopsTheAnnouncement) {
  Mower m = Standing();
  m.core.SetObstacleMode(2, 2);
  Sees(m, true, 20 * kMinute);
  Sees(m, false, kWait - 5);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  Sees(m, false, kUnattendedAnnounceS - 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  Sees(m, true, 2);
  EXPECT_EQ(m.Of("HOME_CANCELED", "source"), "obstacle");
  Sees(m, false, kWait - 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  EXPECT_EQ(m.Count("DOCKING"), 0);
}

TEST(Unattended, NeverAfterAPauseByHandOrAHold) {
  Mower paused = Standing();
  paused.core.Command("mowing.pause", json::object());
  paused.Run(1);
  EXPECT_EQ(paused.For(), "");
  StaysFor(paused, 2 * kLast);
  Mower held = Standing();
  held.core.SetHold(held.Wall(held.t) + 60);
  held.Run(1);
  EXPECT_EQ(held.For(), "");
  held.core.SetHold(0);
  StaysFor(held, 2 * kLast);
}

TEST(Unattended, NeverOnceSomeoneMovedIt) {
  for (const bool turned : {false, true}) {
    Mower m = Standing();
    PoseSnapshot pose = Mower::PoseAt(turned ? 1.0 : 1.4);
    if (turned) pose.heading = 0.8;
    m.core.OnPose(pose);
    m.Run(1);
    EXPECT_EQ(m.For(), "");
    StaysFor(m, 2 * kLast);
  }
  // The scatter of a standing receiver is no move.
  Mower still = Standing();
  still.core.OnPose(Mower::PoseAt(1.1));
  still.Run(1);
  EXPECT_EQ(still.For(), "unattended");
}

TEST(Unattended, OnlyWithRtkFixedAndUntilAnHourPassed) {
  Mower m = Standing();
  m.fixed = false;
  StaysFor(m, 30 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  m.fixed = true;
  m.Run(kUnattendedRetry + 1);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  Mower late = Standing();
  late.fixed = false;
  StaysFor(late, kLast + 1);
  EXPECT_EQ(late.For(), "");
  late.fixed = true;
  StaysFor(late, kLast);
  EXPECT_EQ(late.Count("HOME_START"), 0);
}

TEST(Unattended, ALostFixOrTheNodeStopsTheAnnouncedDrive) {
  Mower m = Announced();
  m.fixed = false;
  StaysFor(m, kUnattendedAnnounceS + 5);
  EXPECT_EQ(m.Of("HOME_CANCELED", "source"), "refused");
  m.fixed = true;
  m.node_problem = Reason("FOLLOWER_MISSING", "no follower");
  StaysFor(m, 5 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  m.node_problem = Reason();
  m.Run(kUnattendedRetry + kUnattendedAnnounceS + 2);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
}

TEST(Unattended, WithoutAWayHomeItStays) {
  Mower m = Standing();
  m.core.OnDrivableAreas({}, {});
  StaysFor(m, 2 * kLast);
  EXPECT_EQ(m.Count("HOME_START"), 0);
}

TEST(Unattended, ABladeThatStillTurnsKeepsIt) {
  Mower m = Standing();
  m.hw.blade_may_turn = true;
  StaysFor(m, 30 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 0);
}

TEST(Unattended, OnlyForAFaultThatLeavesTheDriveAlone) {
  Mower m(Config());
  m.Mow(5);
  m.fixed = true;
  m.core.OnLegEnded(LegEnd::kFailed, 5, Reason("CROSS_TRACK", "off the path"));
  m.Run(1);
  ASSERT_EQ(m.core.RobotState().state, "PAUSED");
  EXPECT_EQ(m.For(), "");
  StaysFor(m, 2 * kLast);
}

namespace {

// Out of the station, off the contacts, the way out done; before is what changes on it.
template <typename Before>
void LeaveInto(Mower& m, Before before) {
  m.fixed = true;
  ASSERT_TRUE(m.core.Command("mowing.start", json::object()).accepted);
  ASSERT_TRUE(m.core.TakeDockCheck());
  ASSERT_TRUE(m.core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "").empty());
  m.core.OnChargeOff(true, "charging off");
  ASSERT_TRUE(m.core.TakeUndockPath());
  m.Contact(false, 3);
  before();
  m.Report();
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", ""));
}

PoseSnapshot Loose(double x) {
  PoseSnapshot pose = Mower::PoseAt(x);
  pose.position_accuracy = 0.5f;
  return pose;
}

}  // namespace

TEST(Unattended, AStartRefusedBesideTheStationGoesBackAfterAMinute) {
  Mower m(Config(1));
  LeaveInto(m, [&m] {
    m.hw.rain = true;
    m.core.OnPose(Mower::PoseAt(0.5));
  });
  ASSERT_EQ(m.core.RobotState().state, "IDLE");
  m.Run(1);
  EXPECT_EQ(m.For(), "unattended");
  m.core.SetObstacleMode(2, 2);
  Sees(m, true, 5 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  EXPECT_FALSE(m.core.RobotState().starting);
  Sees(m, false, kUnattendedRefused - 5);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  Sees(m, false, 20);
  EXPECT_EQ(m.Of("HOME_START", "paused_reason"), "RAIN");
  EXPECT_TRUE(m.core.RobotState().starting);
  m.Run(kUnattendedAnnounceS + 1);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
}

TEST(Unattended, OffTheStationItWaitsForAGoodPositionAndMows) {
  Mower m(Config());
  LeaveInto(m, [&m] { m.core.OnPose(Loose(-0.2)); });
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_EQ(m.Count("UNDOCKED"), 0);
  m.Run(10);
  EXPECT_EQ(m.Count("UNDOCKED"), 1);
  m.core.OnPoseTimeout();
  m.Run(10);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_FALSE(m.core.BladeWanted());
  EXPECT_FALSE(m.core.TakeUndockPath());
  m.core.OnPose(Mower::PoseAt(-0.2));
  m.Run(2);
  EXPECT_TRUE(m.core.Mowing());
  EXPECT_EQ(m.Count("UNDOCKED"), 1);
  EXPECT_EQ(m.Count("MOWING_REFUSED"), 0);
  EXPECT_EQ(m.Count("UNDOCKING_FAILED"), 0);
}

TEST(Unattended, WithoutAGoodPositionInTimeTheStartIsRefused) {
  Mower m(Config());
  LeaveInto(m, [&m] { m.core.OnPose(Loose(-0.2)); });
  m.Run(kUndockPositionWait - 5);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  m.Run(10);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_EQ(m.Of("MOWING_REFUSED", "reason"), "POSITION_ACCURACY");
  // No way home by such a position; it goes once that is good.
  m.Run(10 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  m.core.OnPose(Mower::PoseAt(-0.2));
  m.Run(kUnattendedRetry + kUnattendedAnnounceS + 2);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
}

TEST(Unattended, TheWaitForAPositionEndsForAStopAnEmergencyAndTheContact) {
  const auto waiting = [] {
    Mower m(Config());
    LeaveInto(m, [&m] { m.core.OnPose(Loose(-0.2)); });
    m.Run(5);
    EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
    return m;
  };
  Mower stopped = waiting();
  ASSERT_TRUE(stopped.core.Command("undocking.abort", json::object()).accepted);
  EXPECT_EQ(stopped.core.RobotState().state, "IDLE");
  stopped.core.OnPose(Mower::PoseAt(-0.2));
  stopped.Run(kMinute);
  EXPECT_FALSE(stopped.core.Mowing());
  Mower lifted = waiting();
  lifted.hw.emergency = true;
  lifted.Run(1);
  lifted.hw.emergency = false;
  lifted.core.OnPose(Mower::PoseAt(-0.2));
  lifted.Run(kMinute);
  EXPECT_FALSE(lifted.core.Mowing());
  Mower back = waiting();
  back.Contact(true, 0);
  back.Run(1);
  EXPECT_EQ(back.core.RobotState().state, "IDLE");
  back.core.OnPose(Mower::PoseAt(kDock.x));
  back.Run(kMinute);
  EXPECT_FALSE(back.core.Mowing());
}

TEST(Unattended, ADockingThatEndedForThePositionIsTriedAgainOnceItIsGood) {
  Mower m(Config());
  m.Mow(5);
  m.fixed = true;
  ASSERT_TRUE(m.core.Command("mowing.abort", json::object()).accepted);
  for (int i = 1; i <= kUnattendedDockings + 1; ++i) {
    ASSERT_EQ(m.core.RobotState().state, "DOCKING") << i;
    m.core.OnPoseTimeout();
    m.Run(2 * kMinute);
    ASSERT_EQ(m.core.RobotState().state, "IDLE") << i;
    ASSERT_EQ(m.Count("DOCKING_FAILED"), i);
    m.Run(5 * kMinute);
    EXPECT_EQ(m.Count("HOME_START"), i - 1);
    m.core.OnPose(Mower::PoseAt(1.0));
    m.Run(kUnattendedRetry + kUnattendedAnnounceS + 2);
  }
  // Not for ever.
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  m.Run(kLast);
  EXPECT_EQ(m.Count("HOME_START"), kUnattendedDockings);
}

TEST(Unattended, OffWithAWaitOfZeroOrWithoutAStation) {
  LogicConfig config = Config();
  config.unattended_wait = 0;
  Mower off(config);
  off.Mow(5);
  off.core.OnBladeRefused("Blade motor fault", 0);
  off.fixed = true;
  off.Run(1);
  EXPECT_EQ(off.For(), "");
  StaysFor(off, 2 * kLast);
  Mower none = Standing();
  none.core.OnMapDock(std::nullopt);
  none.Run(1);
  EXPECT_EQ(none.For(), "");
}

// The battery gets low within the wait: waiting on would leave the mower on the lawn with an empty one.
TEST(Unattended, ALowBatteryCutsTheWaitShort) {
  Mower m = Standing();
  StaysFor(m, 3 * kMinute);
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, 15);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  StaysFor(m, 10);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  EXPECT_EQ(m.Of("HOME_START", "seconds"), 30);
  EXPECT_EQ(m.Count("BATTERY_LOW"), 0);
  m.Run(kUnattendedAnnounceS);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
  EXPECT_EQ(m.Of("DOCKING", "reason"), "UNATTENDED");
  EXPECT_EQ(m.Of("DOCKING", "message"), "Going home: the battery is low and nobody came");
  EXPECT_FALSE(m.core.BladeWanted());
}

TEST(Unattended, ACriticalBatteryGoesHomeAtOnceOrEndsTheRun) {
  Mower m = Standing();
  m.hw.battery_voltage = 19.0f;
  StaysFor(m, 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  m.Run(kUnattendedAnnounceS);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
  Mower lost = Standing();
  lost.fixed = false;
  lost.Run(10);
  lost.hw.battery_voltage = 19.0f;
  lost.Run(5);
  EXPECT_TRUE(lost.core.Idle());
  EXPECT_EQ(lost.Count("BATTERY_LOW"), 1);
  // It ends for good, so no word of a later try.
  for (const auto& notice : lost.core.TakeNotices()) EXPECT_EQ(notice.find("by itself yet"), std::string::npos);
  lost.fixed = true;
  lost.Run(2 * kLast);
  EXPECT_EQ(lost.Count("DOCKING") + lost.Count("HOME_START"), 0);
}

// Low, it still looks for the fix until the battery is critical, and tells once that it stands there.
TEST(Unattended, WithoutAFixALowBatteryTriesOn) {
  Mower m = Standing();
  m.fixed = false;
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, 5 * kMinute);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  EXPECT_EQ(m.Count("BATTERY_LOW"), 1);
  m.fixed = true;
  m.Run(kUnattendedRetry + kUnattendedAnnounceS + 2);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
  EXPECT_EQ(m.Count("BATTERY_LOW"), 1);
}

TEST(Unattended, SomeoneAtTheMowerWithALowBatteryHasTwoMinutes) {
  Mower m = Standing();
  m.core.SetObstacleMode(2, 2);
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, 25);
  ASSERT_EQ(m.Count("HOME_START"), 1);
  Sees(m, true, 2);
  EXPECT_EQ(m.Of("HOME_CANCELED", "source"), "obstacle");
  Sees(m, false, kUnattendedLowQuiet - 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
  // From when the way counts as free, some seconds after the last sight.
  Sees(m, false, 20);
  EXPECT_EQ(m.Count("HOME_START"), 2);
  EXPECT_EQ(m.Count("DOCKING"), 0);
  // Critical with someone just there: the run ends where it stands.
  m.core.OnTouched();
  m.hw.battery_voltage = 19.0f;
  m.Run(5);
  EXPECT_TRUE(m.core.Idle());
  EXPECT_EQ(m.Count("DOCKING"), 0);
}

TEST(Unattended, SomeoneThereJustBeforeTheBatteryGotLowHasTwoMinutesToo) {
  Mower m = Standing();
  StaysFor(m, 5 * kMinute);
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, 15);
  m.core.OnTouched();
  StaysFor(m, kUnattendedLowQuiet - 2);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  StaysFor(m, 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
}

// He freed it, sent it on, and it stands again at once.
TEST(Unattended, SomeoneThereJustBeforeItStoodHasTwoMinutesToo) {
  Mower m(Config());
  m.Mow(5);
  m.core.OnTouched();
  m.core.OnBladeRefused("Blade motor fault", 0);
  m.fixed = true;
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, kUnattendedLowQuiet - 5);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  StaysFor(m, 10);
  EXPECT_EQ(m.Count("HOME_START"), 1);
}

// No level ever gets critical where the driver reports none, and a thing in the way begins the time anew all along.
TEST(Unattended, ALowBatteryEndsTheRunAfterAnHourAtLast) {
  Mower m = Standing();
  m.core.SetObstacleMode(2, 2);
  m.hw.battery_ok = false;
  Sees(m, true, kLast - 5);
  EXPECT_EQ(m.core.RobotState().state, "PAUSED");
  EXPECT_EQ(m.Count("BATTERY_LOW"), 1);
  Sees(m, true, 60);
  EXPECT_TRUE(m.core.Idle());
  EXPECT_EQ(m.Count("DOCKING") + m.Count("HOME_START"), 0);
}

TEST(Unattended, ACriticalBatteryWithoutAFollowerEndsTheRunAtOnce) {
  Mower m = Standing();
  m.node_problem = Reason("FOLLOWER_MISSING", "no follower");
  m.hw.battery_voltage = 19.0f;
  m.Run(6);
  EXPECT_TRUE(m.core.Idle());
  EXPECT_EQ(m.Count("BATTERY_LOW"), 1);
}

// Critical is worth a look of its own, whenever the next one is due.
TEST(Unattended, ACriticalBatteryLooksOnceMore) {
  Mower m = Standing();
  m.fixed = false;
  m.hw.battery_voltage = 20.5f;
  StaysFor(m, 22);
  m.fixed = true;
  StaysFor(m, 10);
  EXPECT_EQ(m.Count("HOME_START"), 0);
  m.hw.battery_voltage = 19.0f;
  StaysFor(m, 5);
  EXPECT_EQ(m.Count("HOME_START"), 1);
}

TEST(Unattended, ALowBatteryNeverMovesItAfterAnEmergencyAPauseByHandAHoldOrAMove) {
  for (const std::string how : {"emergency", "manual", "hold", "moved"}) {
    Mower m = Standing();
    if (how == "emergency") m.hw.emergency = true;
    if (how == "manual") m.core.Command("mowing.pause", json::object());
    if (how == "hold") m.core.SetHold(m.Wall(m.t) + 60);
    if (how == "moved") m.core.OnPose(Mower::PoseAt(1.4));
    m.Run(2);
    m.hw.emergency = false;
    m.core.SetHold(0);
    m.hw.battery_voltage = 20.5f;
    m.Run(kLast);
    EXPECT_EQ(m.Count("DOCKING") + m.Count("HOME_START"), 0) << how;
    EXPECT_EQ(m.Count("BATTERY_LOW"), 1) << how;
    EXPECT_TRUE(m.core.Idle()) << how;
  }
}
