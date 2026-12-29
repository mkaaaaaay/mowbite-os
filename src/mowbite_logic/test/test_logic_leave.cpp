// undocking.start for host.power_off: off the station, then it stands there and is held from the same moment. What stops
// it before that drops it for good.
#include <gtest/gtest.h>

#include <functional>
#include <map>
#include <string>
#include <utility>

#include "logic_test_mower.h"

using namespace mowbite_logic;

namespace {

const json kNone = json::object();
const json kLeave = {{"owner", "host"}, {"hold_s", 600}};
const std::string kStart = "undocking.start";

CommandOutcome Ask(Mower& m, const json& params = kLeave) {
  return m.core.Command(kStart, params, m.node_problem);
}

bool Going(const Mower& m) {
  return m.core.Leave() && m.core.Leave()->going;
}

bool Left(const Mower& m) {
  return m.core.Leave() && m.core.Leave()->left;
}

void Check(Mower& m) {
  ASSERT_TRUE(m.core.TakeDockCheck());
  const Reason why = m.core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "");
  ASSERT_TRUE(why.empty()) << why.code;
}

// The check passed and charging is off: the follower has the way out.
void WayOut(Mower& m) {
  Check(m);
  ASSERT_TRUE(m.core.TakeChargeOff());
  m.core.OnChargeOff(true, "charging off");
  const auto way = m.core.TakeUndockPath();
  ASSERT_TRUE(way);
  // Only off the plate of the station.
  ASSERT_GE(way->poses.size(), 3U);
  const DockPose& end = way->poses.back();
  EXPECT_NEAR(std::hypot(end.x - way->poses.front().x, end.y - way->poses.front().y), 0.20, 1e-6);
}

void Off(Mower& m) {
  m.Contact(false);
  m.Report();
  m.core.OnPose(Mower::PoseAt(kDock.x + 0.2));
}

void Emergency(Mower& m, int reason) {
  m.hw.emergency = reason != 0;
  m.hw.emergency_reason = reason;
  m.Report();
}

// It neither left nor is held, and what comes late starts nothing.
void ExpectDropped(Mower& m, const std::string& code) {
  ASSERT_TRUE(m.core.Leave());
  EXPECT_FALSE(m.core.Leave()->going);
  EXPECT_FALSE(m.core.Leave()->left);
  EXPECT_EQ(m.core.Leave()->why.code, code);
  EXPECT_EQ(m.core.HoldUntil(), 0);
  m.core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "");
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  m.Run(kAnnounceS + 5);
  EXPECT_TRUE(m.core.TakeAligned().empty());
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_FALSE(m.core.TakeDockCheck());
  EXPECT_FALSE(Left(m));
  EXPECT_EQ(m.core.HoldUntil(), 0);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
}

// What drops it at any time before it stands in front of the station, with the reason it gives.
const std::map<std::string, std::pair<std::string, std::function<void(Mower&)>>>& Stops() {
  static const std::map<std::string, std::pair<std::string, std::function<void(Mower&)>>> stops = {
      {"abort",
       {"STOPPED", [](Mower& m) { EXPECT_TRUE(m.core.Command("undocking.abort", kNone).accepted); }}},
      {"emergency", {"EMERGENCY", [](Mower& m) { Emergency(m, kEmergencyStop); }}},
      // Over before anyone looked.
      {"short emergency",
       {"EMERGENCY",
        [](Mower& m) {
          Emergency(m, kEmergencyLift);
          Emergency(m, 0);
        }}},
  };
  return stops;
}

}  // namespace

TEST(Leave, StandsInFrontOfTheStationAndIsHeldAtOnce) {
  Mower m;
  const auto out = Ask(m);
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_FALSE(out.result.contains("announced_s"));
  EXPECT_TRUE(Going(m));
  EXPECT_TRUE(m.core.RobotState().starting);
  WayOut(m);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
  EXPECT_FALSE(m.core.BladeWanted());
  EXPECT_EQ(m.core.HoldUntil(), 0);
  Off(m);
  EXPECT_FALSE(Left(m));
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(Left(m));
  EXPECT_FALSE(Going(m));
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  EXPECT_EQ(m.core.HoldUntil(), m.Wall(m.t) + 600);
  m.Collect();
  EXPECT_EQ(m.Count("UNDOCKED"), 1);
  // Nothing starts between the way out and the hold of the node.
  EXPECT_EQ(m.core.Command("mowing.start", kNone).why.code, "HOLD");
  EXPECT_EQ(m.core.Command("docking.start", kNone).why.code, "HOLD");
  m.Run(60);
  EXPECT_FALSE(m.core.BladeWanted());
  EXPECT_FALSE(m.core.TakeUndockPath());
  EXPECT_FALSE(m.core.TakeDockingLeg());
}

// The contact ends only after the way out is done.
TEST(Leave, WaitsForTheEndOfTheContact) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  WayOut(m);
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_FALSE(Left(m));
  EXPECT_EQ(m.core.HoldUntil(), 0);
  Off(m);
  EXPECT_TRUE(Left(m));
}

TEST(Leave, RainAndTheBatteryDoNotKeepIt) {
  Mower m;
  m.hw.rain = true;
  m.EmptyBattery();
  m.Report();
  ASSERT_TRUE(Ask(m).accepted);
  WayOut(m);
  EXPECT_EQ(m.core.RobotState().state, "UNDOCKING");
}

TEST(Leave, RefusedAsADriveIs) {
  const std::map<std::string, std::function<void(Mower&)>> cases = {
      {"NO_DOCK_CONTACT", [](Mower& m) { m.Contact(false); }},
      {"EMERGENCY",
       [](Mower& m) {
         m.hw.emergency = true;
         m.hw.emergency_reason = kEmergencyStop;
       }},
      {"HOLD", [](Mower& m) { m.core.SetHold(m.Wall(m.t) + 600); }},
      {"NO_SAFETY_MEASUREMENT", [](Mower& m) { m.core.OnCapabilities(false); }},
      {"NO_DOCK", [](Mower& m) { m.core.OnMapDock(std::nullopt); }},
      {"FOLLOWER_MISSING", [](Mower& m) { m.node_problem = Reason("FOLLOWER_MISSING", "no follower"); }},
      {"BUSY", [](Mower& m) { ASSERT_TRUE(m.core.Command("mowing.start", kNone).accepted); }}};
  for (const auto& [code, set] : cases) {
    Mower m;
    set(m);
    m.Report();
    m.core.TakeDockCheck();
    m.Collect();
    m.events.clear();
    const auto out = Ask(m);
    EXPECT_FALSE(out.accepted) << code;
    EXPECT_EQ(out.why.code, code);
    EXPECT_FALSE(Going(m)) << code;
    EXPECT_FALSE(m.core.TakeDockCheck()) << code;
    m.Collect();
    EXPECT_EQ(m.Count("DRIVE_REFUSED"), 1) << code;
  }
}

TEST(Leave, TheHoldAndItsOwnerAreChecked) {
  for (const auto& [params, field] : std::map<json, std::string>{
           {{{"owner", "host"}, {"hold_s", 59}}, "hold_s"},
           {{{"owner", "host"}, {"hold_s", 1801}}, "hold_s"},
           {{{"owner", ""}, {"hold_s", 60}}, "owner"},
           {{{"owner", std::string(33, 'x')}, {"hold_s", 60}}, "owner"}}) {
    Mower m;
    const auto out = Ask(m, params);
    EXPECT_FALSE(out.invalid.empty()) << params.dump();
    EXPECT_EQ(out.invalid_field, field) << params.dump();
    EXPECT_FALSE(Going(m));
  }
  for (const int seconds : {60, 1800}) {
    Mower m;
    EXPECT_TRUE(Ask(m, {{"owner", std::string(32, 'x')}, {"hold_s", seconds}}).accepted) << seconds;
  }
}

TEST(Leave, FromAwayItIsAnnouncedFirst) {
  Mower m;
  const auto out = m.core.RemoteCommand(kStart, kLeave, Reason());
  ASSERT_TRUE(out.accepted) << out.why.message;
  EXPECT_EQ(out.result["announced_s"], 10);
  EXPECT_TRUE(Going(m));
  EXPECT_FALSE(m.core.TakeDockCheck());
  m.Run(kAnnounceS - 1);
  EXPECT_TRUE(m.core.TakeAligned().empty());
  m.Run(3);
  const auto due = m.core.TakeAligned();
  ASSERT_EQ(due.size(), 1U);
  EXPECT_EQ(due[0].command, kStart);
  EXPECT_TRUE(Going(m));
  ASSERT_TRUE(m.core.Command(due[0].command, due[0].params, Reason()).accepted);
  WayOut(m);
  Off(m);
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(Left(m));
  EXPECT_GT(m.core.HoldUntil(), 0);
}

// The host asks at home for someone who is away.
TEST(Leave, OnlyItsAwayCountsAsFromAway) {
  EXPECT_TRUE(LogicCore::FromAway(kStart, {{"away", true}}));
  for (const json& params : {json(), json::array(), json("away"), json{{"away", false}}, json{{"away", 1}}}) {
    EXPECT_FALSE(LogicCore::FromAway(kStart, params)) << params;
  }
  EXPECT_FALSE(LogicCore::FromAway("mowing.start", {{"away", true}}));
}

// Whatever else comes as its parameters is refused, nothing begins.
TEST(Leave, OtherParametersAreRefused) {
  for (const json& params : {json(), json::array(), json("away"), json::object()}) {
    Mower m;
    EXPECT_FALSE(m.core.Command(kStart, params, Reason()).accepted) << params;
    EXPECT_FALSE(m.core.Leave()) << params;
  }
}

// Refused at the end of the announcement it ends as well.
TEST(Leave, RefusedAfterTheAnnouncementItIsDropped) {
  Mower m;
  ASSERT_TRUE(m.core.RemoteCommand(kStart, kLeave, Reason()).accepted);
  m.Run(kAnnounceS + 2);
  const auto due = m.core.TakeAligned();
  ASSERT_EQ(due.size(), 1U);
  EXPECT_FALSE(m.core.Command(due[0].command, due[0].params, Reason("FOLLOWER_MISSING", "gone")).accepted);
  ExpectDropped(m, "FOLLOWER_MISSING");
}

TEST(Leave, AStopDropsItInEveryPhase) {
  const std::map<std::string, std::function<void(Mower&)>> phases = {
      {"announced", [](Mower& m) { ASSERT_TRUE(m.core.RemoteCommand(kStart, kLeave, Reason()).accepted); }},
      {"checking",
       [](Mower& m) {
         ASSERT_TRUE(Ask(m).accepted);
         ASSERT_TRUE(m.core.TakeDockCheck());
       }},
      {"charging off",
       [](Mower& m) {
         ASSERT_TRUE(Ask(m).accepted);
         Check(m);
       }},
      {"on the way",
       [](Mower& m) {
         ASSERT_TRUE(Ask(m).accepted);
         WayOut(m);
       }},
      {"waiting for the contact to end",
       [](Mower& m) {
         ASSERT_TRUE(Ask(m).accepted);
         WayOut(m);
         m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
       }}};
  for (const auto& [phase, begin] : phases) {
    for (const auto& [name, stop] : Stops()) {
      SCOPED_TRACE(name + " while " + phase);
      Mower m;
      begin(m);
      ASSERT_TRUE(Going(m));
      stop.second(m);
      // The follower ends once it stopped, off the contacts by then.
      Off(m);
      m.core.OnUndockEnded(LegEnd::kCanceled, Reason("CANCELED", "stopped"));
      ExpectDropped(m, stop.first);
    }
  }
}

TEST(Leave, StopPressedAtRestDropsTheAnnouncementAndTheCheck) {
  for (const bool away : {true, false}) {
    Mower m;
    ASSERT_TRUE((away ? m.core.RemoteCommand(kStart, kLeave, Reason()) : Ask(m)).accepted);
    m.core.TakeDockCheck();
    m.core.OnRestStop();
    ExpectDropped(m, "STOPPED");
  }
}

TEST(Leave, AHoldDropsTheAnnouncementAndTheCheck) {
  for (const bool away : {true, false}) {
    Mower m;
    ASSERT_TRUE((away ? m.core.RemoteCommand(kStart, kLeave, Reason()) : Ask(m)).accepted);
    m.core.TakeDockCheck();
    m.core.SetHold(m.Wall(m.t) + 600);
    m.core.SetHold(0);
    ExpectDropped(m, "HOLD");
  }
}

TEST(Leave, AnyCommandDropsTheAnnouncement) {
  Mower m;
  ASSERT_TRUE(m.core.RemoteCommand(kStart, kLeave, Reason()).accepted);
  m.core.Command("mowing.pause", kNone);
  ExpectDropped(m, "STOPPED");
}

// The first one goes on: it is not dropped by a second that is refused.
TEST(Leave, ASecondOneIsBusy) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  EXPECT_EQ(Ask(m, {{"owner", "other"}, {"hold_s", 60}}).why.code, "BUSY");
  WayOut(m);
  EXPECT_EQ(Ask(m, {{"owner", "other"}, {"hold_s", 60}}).why.code, "BUSY");
  EXPECT_TRUE(Going(m));
  EXPECT_EQ(m.core.Leave()->owner, "host");
  EXPECT_EQ(m.core.Command("mowing.start", kNone).why.code, "BUSY");
  Off(m);
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(Left(m));
}

TEST(Leave, AWayOutThatFailsEndsIt) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  WayOut(m);
  m.core.OnUndockEnded(LegEnd::kFailed, Reason("CROSS_TRACK", "off the line"));
  ExpectDropped(m, "path_failed");
  EXPECT_NE(m.Has("UNDOCKING_FAILED"), nullptr);
}

TEST(Leave, WithoutAPositionOnTheStationItStays) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  ASSERT_TRUE(m.core.TakeDockCheck());
  EXPECT_EQ(m.core.OnDockCheck(false, 0, 0, 999.0f, "no fix").code, "NO_POSITION");
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  ExpectDropped(m, "NO_POSITION");
}

// The station gone from the map while the localization answers.
TEST(Leave, WhatChangedDuringTheCheckCounts) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  ASSERT_TRUE(m.core.TakeDockCheck());
  m.core.OnMapDock(std::nullopt);
  EXPECT_EQ(m.core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "").code, "NO_DOCK");
  ExpectDropped(m, "NO_DOCK");
}

TEST(Leave, WithoutTheSessionOnTheDiskItEnds) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  WayOut(m);
  m.core.AbandonStart("os-session.json");
  EXPECT_EQ(m.Of("DRIVE_REFUSED", "reason"), "STORAGE_NOT_WRITABLE");
  EXPECT_EQ(m.Count("MOWING_REFUSED"), 0);
  ExpectDropped(m, "STORAGE_NOT_WRITABLE");
}

// The release for driving went after the way out: neither held nor left.
TEST(Leave, WithoutTheSafetyMeasurementItIsNotLeft) {
  Mower m;
  ASSERT_TRUE(Ask(m).accepted);
  WayOut(m);
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  m.core.OnCapabilities(false);
  Off(m);
  ExpectDropped(m, "NO_SAFETY_MEASUREMENT");
}

TEST(Leave, TheAbortIsOfferedAllTheTime) {
  const auto offered = [](const Mower& m) {
    for (const auto& action : m.core.Actions()) {
      if (action.id == "undocking.abort") return action.enabled;
    }
    return false;
  };
  Mower m;
  EXPECT_FALSE(offered(m));
  ASSERT_TRUE(m.core.RemoteCommand(kStart, kLeave, Reason()).accepted);
  EXPECT_TRUE(offered(m));
  ASSERT_TRUE(m.core.Command("undocking.abort", kNone).accepted);
  EXPECT_FALSE(offered(m));
  ASSERT_TRUE(Ask(m).accepted);
  EXPECT_TRUE(offered(m));
  WayOut(m);
  Off(m);
  m.core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_FALSE(offered(m));
}
