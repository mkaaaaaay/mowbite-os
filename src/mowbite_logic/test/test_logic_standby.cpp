// The standby of a mower that only stands (StandbyPart): when it may rest, and that nothing drives before it is awake.
#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "logic_test_mower.h"

using namespace mowbite_logic;

namespace {

const json kNone = json::object();
const double kStandbyAfter = LogicConfig().standby_wait;

// On the station with the setting on and a platform that can rest.
Mower Ready(LogicConfig config = Mower::Config(0)) {
  Mower m(config);
  m.core.SetStandby(true);
  m.core.OnStandbyOffered(true);
  return m;
}

// The same once the platform rests.
Mower Resting(LogicConfig config = Mower::Config(0)) {
  Mower m = Ready(config);
  m.Run(kStandbyAfter + 1);
  EXPECT_TRUE(m.core.StandbyAsked());
  m.core.OnStandbyState(true);
  m.events.clear();
  return m;
}

// Resting beside the station.
Mower RestingOnTheLawn(LogicConfig config = Mower::Config(0)) {
  Mower m = Ready(config);
  m.Contact(false);
  m.core.OnPose(Mower::PoseAt(1.0));
  m.Run(kStandbyAfter + 2);
  EXPECT_TRUE(m.core.StandbyAsked());
  m.core.OnStandbyState(true);
  m.events.clear();
  return m;
}

// Every second a status of the obstacle sensors.
void RunSeeing(Mower& m, double seconds, bool sight, bool no_pose = false) {
  for (double s = 0; s < seconds; ++s) {
    ObstacleSample sample;
    sample.sight = sight;
    sample.no_pose = no_pose;
    m.core.OnObstacleStatus(sample, m.t);
    m.Run(1);
  }
}

// What the node would run again now, empty without it.
std::string Due(Mower& m) {
  const auto due = m.core.TakeAligned();
  return due.empty() ? "" : due[0].command;
}

// Starts, and the sensors stop it, as what sets wheels going among what the core wants.
bool Moves(Mower& m) {
  bool moves = false;
  for (const Effect& effect : m.core.TakeEffects()) {
    if (const auto* event = std::get_if<Event>(&effect)) m.events.push_back(*event);
    moves = moves || std::holds_alternative<ReferenceCheck>(effect) || std::holds_alternative<UndockPath>(effect) ||
            std::holds_alternative<ChargeOff>(effect) || std::holds_alternative<AlignDone>(effect);
  }
  return moves;
}

}  // namespace

TEST(Standby, OnlyWithTheSettingAndAPlatformThatCan) {
  for (const auto& [on, offered] : std::vector<std::pair<bool, bool>>{{false, true}, {true, false}, {false, false}}) {
    Mower m;
    m.core.SetStandby(on);
    m.core.OnStandbyOffered(offered);
    m.Run(4 * kStandbyAfter);
    EXPECT_FALSE(m.core.StandbyAsked()) << on << offered;
    EXPECT_EQ(m.core.RobotState().standby, "awake");
  }
}

TEST(Standby, AfterTenMinutesOfStanding) {
  Mower m = Ready();
  m.Run(kStandbyAfter - 2);
  EXPECT_FALSE(m.core.StandbyAsked());
  m.Run(3);
  EXPECT_TRUE(m.core.StandbyAsked());
  EXPECT_EQ(m.core.RobotState().standby, "resting");
  // It rests on.
  m.core.OnStandbyState(true);
  m.Run(5 * kStandbyAfter);
  EXPECT_TRUE(m.core.StandbyAsked());
}

TEST(Standby, SomeoneWakesItAtOnceAndKeepsItAwake) {
  const std::vector<std::function<void(Mower&)>> signs = {
      [](Mower& m) { m.core.OnSomeone(); },
      [](Mower& m) { m.core.OnAppAction(); },
      [](Mower& m) { m.core.OnTouched(); },
      [](Mower& m) { m.core.OnRestStop(); },
      [](Mower& m) { m.core.OnWatched(true); },
      [](Mower& m) { m.core.SetStandby(false); m.Run(1); },
      [](Mower& m) { m.core.OnStandbyOffered(false); m.Run(1); },
      [](Mower& m) { m.core.SetHold(static_cast<int64_t>(kMorning) + 100000); m.Run(1); },
      [](Mower& m) { m.Contact(false); m.Run(1); },
      [](Mower& m) { m.hw.emergency = true; m.hw.emergency_reason = kEmergencyStop; m.Run(1); },
      [](Mower& m) { m.core.Command("docking.abort", kNone); },
  };
  for (size_t i = 0; i < signs.size(); ++i) {
    Mower m = Resting();
    signs[i](m);
    EXPECT_FALSE(m.core.StandbyAsked()) << i;
    EXPECT_EQ(m.core.RobotState().standby, "waking") << i;
    m.Run(kStandbyAfter - 2);
    EXPECT_FALSE(m.core.StandbyAsked()) << i;
  }
}

// A viewer or a hold that lasts keeps it awake; an emergency that only stands does not: nothing drives in it.
TEST(Standby, WhatLastsKeepsItAwakeOrNot) {
  Mower watched = Ready();
  watched.core.OnWatched(true);
  watched.Run(3 * kStandbyAfter);
  EXPECT_FALSE(watched.core.StandbyAsked());
  watched.core.OnWatched(false);
  watched.Run(kStandbyAfter + 1);
  EXPECT_TRUE(watched.core.StandbyAsked());

  Mower held = Ready();
  held.core.SetHold(static_cast<int64_t>(kMorning) + 100000);
  held.Run(3 * kStandbyAfter);
  EXPECT_FALSE(held.core.StandbyAsked());

  Mower recording = Ready();
  recording.Contact(false);
  ASSERT_TRUE(recording.core.Command("recording.start", kNone).accepted);
  recording.Run(3 * kStandbyAfter);
  EXPECT_FALSE(recording.core.StandbyAsked());

  Mower stopped = Ready();
  stopped.hw.emergency = true;
  stopped.hw.emergency_reason = kEmergencyStop;
  stopped.Run(kStandbyAfter + 2);
  EXPECT_TRUE(stopped.core.StandbyAsked());
}

TEST(Standby, MowingNeverRestsAndAPauseOfTheUserDoes) {
  Mower m = Ready();
  m.Mow(3 * kStandbyAfter / kMinute);
  EXPECT_FALSE(m.core.StandbyAsked());
  ASSERT_TRUE(m.core.Command("mowing.pause", kNone).accepted);
  m.core.TakeEffects();
  m.Run(kStandbyAfter + 2);
  EXPECT_TRUE(m.core.StandbyAsked());
  m.core.OnStandbyState(true);
  // It goes on only once it is awake.
  const auto out = m.core.Command("mowing.continue", kNone);
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_TRUE(out.result.contains("waking"));
  EXPECT_EQ(m.core.RobotState().state, "PAUSED");
  m.Run(5);
  EXPECT_EQ(m.core.RobotState().state, "PAUSED");
  EXPECT_EQ(Due(m), "");
  m.core.OnStandbyState(false);
  m.Run(1);
  EXPECT_EQ(Due(m), "mowing.continue");
  ASSERT_TRUE(m.core.Command("mowing.continue", kNone).accepted);
  EXPECT_EQ(m.core.RobotState().state, "MOWING");
}

TEST(Standby, AStartWaitsForThePlatform) {
  Mower m = Resting();
  const auto out = m.core.Command("mowing.start", kNone);
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_EQ(out.result["waking"], true);
  EXPECT_FALSE(out.result.contains("announced_s"));
  EXPECT_FALSE(m.core.StandbyAsked());
  EXPECT_TRUE(m.core.RobotState().starting);
  EXPECT_FALSE(m.core.RobotState().announced);
  EXPECT_EQ(m.core.RobotState().standby, "waking");
  m.Run(6);
  EXPECT_FALSE(Moves(m));
  m.core.OnStandbyState(false);
  m.Run(1);
  EXPECT_EQ(m.core.RobotState().standby, "awake");
  // To the outside the start is on its way until it is carried out.
  EXPECT_TRUE(m.core.RobotState().starting);
  EXPECT_EQ(Due(m), "mowing.start");
  EXPECT_EQ(m.Count("REMOTE_START"), 0);
  ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
  m.LeaveTheStation();
}

// The answer to the request before may still be on its way: false of hw/standby counts only after kWakeLeast.
TEST(Standby, AnEarlyAnswerOfThePlatformDoesNotCount) {
  Mower m = Ready();
  m.Run(kStandbyAfter + 1);
  ASSERT_TRUE(m.core.StandbyAsked());
  ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
  m.Run(1);
  EXPECT_FALSE(Moves(m));
  m.core.OnStandbyState(true);
  m.Run(3);
  EXPECT_FALSE(Moves(m));
  m.core.OnStandbyState(false);
  m.Run(1);
  EXPECT_EQ(Due(m), "mowing.start");
}

TEST(Standby, APlatformThatStaysAsleepDrivesNot) {
  for (const auto& [command, refused] : std::vector<std::pair<std::string, std::string>>{
           {"mowing.start", "MOWING_REFUSED"},
           {"docking.start", "DRIVE_REFUSED"},
           {"undocking.start", "DRIVE_REFUSED"}}) {
    Mower m = command == "docking.start" ? RestingOnTheLawn() : Resting();
    const json params = command == "undocking.start" ? json{{"owner", "host"}, {"hold_s", 600}} : kNone;
    ASSERT_TRUE(m.core.Command(command, params).accepted) << command;
    m.Run(kWakeMost + 2);
    EXPECT_EQ(Due(m), command);
    const auto again = m.core.Command(command, params);
    EXPECT_FALSE(again.accepted) << command;
    EXPECT_EQ(again.why.code, "STANDBY") << command;
    EXPECT_EQ(m.Of(refused, "reason"), "STANDBY") << command;
    EXPECT_FALSE(Moves(m)) << command;
    // Once it wakes after all, it drives as ever.
    m.core.OnStandbyState(false);
    m.Run(1);
    EXPECT_TRUE(m.core.Command(command, params).accepted) << command;
  }
}

TEST(Standby, TheSightAheadIsWaitedForButNotForever) {
  for (const bool sight : {true, false}) {
    Mower m = Ready();
    m.core.SetObstacleMode(2, 2);
    RunSeeing(m, kStandbyAfter + 2, true);
    ASSERT_TRUE(m.core.StandbyAsked());
    m.core.OnStandbyState(true);
    RunSeeing(m, 20, false);
    ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
    m.core.OnStandbyState(false);
    RunSeeing(m, 5, false);
    EXPECT_FALSE(Moves(m)) << sight;
    EXPECT_EQ(m.core.RobotState().standby, "waking") << sight;
    RunSeeing(m, 2, sight);
    EXPECT_FALSE(Moves(m)) << sight;
    RunSeeing(m, 2, sight);
    // With sight after kBlindClear s, without it after kWakeMost, slow then.
    EXPECT_EQ(Due(m), sight ? "mowing.start" : "");
    if (sight) continue;
    RunSeeing(m, 6, false);
    EXPECT_EQ(Due(m), "mowing.start");
    EXPECT_TRUE(m.core.GateSlow());
  }
}

// On the station the heading may come only with the reference check of the start: cameras that run and only lack the
// pose are awake. Without pictures it waits as before.
TEST(Standby, CamerasThatOnlyLackThePoseAreAwake) {
  for (const bool no_pose : {true, false}) {
    Mower m = Ready();
    m.core.SetObstacleMode(2, 2);
    RunSeeing(m, kStandbyAfter + 2, true);
    ASSERT_TRUE(m.core.StandbyAsked());
    m.core.OnStandbyState(true);
    RunSeeing(m, 20, false);
    ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
    m.core.OnStandbyState(false);
    RunSeeing(m, 2, false, no_pose);
    EXPECT_EQ(Due(m), "") << no_pose;
    RunSeeing(m, 3, false, no_pose);
    EXPECT_EQ(Due(m), no_pose ? "mowing.start" : "");
    // A gap in the statuses starts it over.
    Mower gap = Ready();
    gap.core.SetObstacleMode(2, 2);
    RunSeeing(gap, 2, false, no_pose);
    gap.Run(kStandbyAfter + 2);
    ASSERT_TRUE(gap.core.StandbyAsked());
    ASSERT_TRUE(gap.core.Command("mowing.start", kNone).accepted);
    gap.Run(5);
    RunSeeing(gap, 2, false, no_pose);
    EXPECT_EQ(Due(gap), "") << no_pose;
  }
}

TEST(Standby, WhatComesBetweenEndsTheStart) {
  const std::vector<std::function<void(Mower&)>> ends = {
      [](Mower& m) { m.hw.emergency = true; m.hw.emergency_reason = kEmergencyStop; },
      [](Mower& m) { m.core.SetHold(static_cast<int64_t>(kMorning) + 100000); },
      [](Mower& m) { m.Contact(false); },
      [](Mower& m) { EXPECT_TRUE(m.core.Command("mowing.abort", kNone).accepted); },
      [](Mower& m) { m.core.OnRestStop(); },
  };
  for (size_t i = 0; i < ends.size(); ++i) {
    Mower m = Resting();
    ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
    m.Run(1);
    ends[i](m);
    m.Run(1);
    m.core.OnStandbyState(false);
    m.Run(kWakeMost + 2);
    EXPECT_EQ(Due(m), "") << i;
    EXPECT_FALSE(m.core.RobotState().starting) << i;
    EXPECT_EQ(m.core.RobotState().waking_for, "") << i;
    EXPECT_EQ(m.Count("REMOTE_CANCELED"), 0) << i;
  }
}

// Released again before the mower is awake, the emergency still ended the start.
TEST(Standby, AReleasedEmergencyBringsNoStartBack) {
  for (const int reason : {kEmergencyStop, kEmergencyLiftAny}) {
    Mower m = Resting();
    ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
    m.Run(1);
    EXPECT_EQ(m.core.RobotState().waking_for, "mowing.start");
    m.hw.emergency = true;
    m.hw.emergency_reason = reason;
    m.Run(1);
    EXPECT_EQ(m.core.RobotState().waking_for, "");
    m.hw.emergency = false;
    m.hw.emergency_reason = 0;
    m.Run(1);
    EXPECT_FALSE(m.core.RobotState().emergency);
    m.core.OnStandbyState(false);
    m.Run(kWakeMost + 2);
    EXPECT_EQ(Due(m), "");
    EXPECT_FALSE(Moves(m));
  }
}

// An app that stays open tells so every few seconds.
TEST(Standby, AnOpenAppEndsNoStart) {
  Mower m = Resting();
  ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted);
  m.core.OnSomeone();
  m.Run(1);
  m.core.OnSomeone();
  EXPECT_EQ(m.core.RobotState().waking_for, "mowing.start");
  m.core.OnStandbyState(false);
  m.Run(kWakeLeast + 1);
  EXPECT_EQ(Due(m), "mowing.start");
}

// What starts a drive without waiting for it is told to try again.
TEST(Standby, OtherDrivesAreRefusedUntilItIsAwake) {
  LogicConfig config = Mower::Config(0);
  config.manual_mowing = true;
  config.marker.range = 1.0;
  const std::vector<std::pair<const char*, std::function<Reason(Mower&)>>> drives = {
      {"drive", [](Mower& m) { return m.core.StartDrive(2, 0); }},
      {"manual", [](Mower& m) { return m.core.Command("manual_mowing.start", kNone).why; }},
      {"test", [](Mower& m) { return m.core.Command("docking.test", kNone).why; }},
      {"setup", [](Mower& m) { return m.core.OnSetupMotion(true, "drive", m.t); }},
      {"calibration", [](Mower& m) {
         const auto problems = m.core.CalibrationProblems(m.t);
         return problems.empty() ? Reason() : problems.front();
       }},
  };
  for (const auto& [name, drive] : drives) {
    Mower m = RestingOnTheLawn(config);
    m.core.OnSomeone();
    Reason why = drive(m);
    EXPECT_EQ(why.code, "BUSY") << name;
    EXPECT_EQ(why.fields.value("state", ""), "waking") << name;
    m.core.OnStandbyState(false);
    m.Run(4);
    EXPECT_NE(drive(m).code, "BUSY") << name;
  }
}

// The user drives it there, with the eyes on it.
TEST(Standby, ARecordingStartsAtOnce) {
  Mower m = RestingOnTheLawn();
  EXPECT_TRUE(m.core.Command("recording.start", kNone).accepted);
  EXPECT_FALSE(m.core.StandbyAsked());
}

TEST(Standby, TheAnnouncementOfAPlanWakesItAndWaits) {
  Mower m = Resting();
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  ASSERT_TRUE(m.core.StartRun(plan, Reason(), m.t).empty());
  m.Run(1);
  EXPECT_FALSE(m.core.StandbyAsked());
  m.Run(kAnnounceS + 1);
  EXPECT_FALSE(Moves(m));
  m.core.OnStandbyState(false);
  m.Run(1);
  EXPECT_TRUE(Moves(m));
}

TEST(Standby, ACommandFromAwayWaitsForItAsWell) {
  Mower m = Resting();
  const auto out = m.core.RemoteCommand("mowing.start", kNone, Reason());
  ASSERT_TRUE(out.accepted);
  EXPECT_EQ(out.result["announced_s"], 10);
  m.Run(kAnnounceS + 2);
  EXPECT_EQ(m.Count("REMOTE_START"), 1);
  EXPECT_EQ(Due(m), "");
  m.core.OnStandbyState(false);
  m.Run(1);
  EXPECT_EQ(Due(m), "mowing.start");
}

// A logic that comes up beside a resting platform did not ask for it.
TEST(Standby, APlatformThatRestsUnaskedIsWaitedFor) {
  Mower m;
  m.core.OnStandbyState(true);
  EXPECT_FALSE(m.core.StandbyAsked());
  const auto out = m.core.Command("mowing.start", kNone);
  ASSERT_TRUE(out.accepted);
  EXPECT_TRUE(out.result.contains("waking"));
  m.core.OnStandbyState(false);
  m.Run(4);
  EXPECT_EQ(Due(m), "mowing.start");
}

// The theft alarm watches on, and what it tells wakes the platform.
TEST(Standby, TheAlarmWakesIt) {
  Mower m = Resting();
  ASSERT_TRUE(m.core.RaiseAlarm(false, false, false, m.t));
  m.Run(1);
  EXPECT_FALSE(m.core.StandbyAsked());
}
