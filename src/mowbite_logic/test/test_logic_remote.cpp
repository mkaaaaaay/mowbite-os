// Commands over rpc/remote: announced before the standing mower drives (G101), an emergency with STOP or a lift in it
// released only at home (G102).
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "logic_test_mower.h"
#include "mowbite_api/catalog.h"

using namespace mowbite_logic;

namespace {

const json kNone = json::object();

CommandOutcome Away(Mower& m, const std::string& name, const json& params = kNone) {
  return m.core.RemoteCommand(name, params, m.node_problem);
}

// What sets the wheels going, among what the core wants now.
std::vector<std::string> Moves(Mower& m) {
  std::vector<std::string> names;
  for (const Effect& effect : m.core.TakeEffects()) {
    if (const auto* event = std::get_if<Event>(&effect)) m.events.push_back(*event);
    if (std::holds_alternative<ReferenceCheck>(effect) || std::holds_alternative<UndockPath>(effect) ||
        std::holds_alternative<ChargeOff>(effect) || std::holds_alternative<AlignDone>(effect)) {
      names.push_back(EffectName(effect));
    }
  }
  return names;
}

// The node runs what the announcement left, as LogicNode::Act; the command, empty without one.
std::string RunAnnounced(Mower& m) {
  const auto due = m.core.TakeAligned();
  if (due.empty()) return "";
  EXPECT_EQ(due.size(), 1U);
  const auto out = m.core.Command(due[0].command, due[0].params, m.node_problem);
  EXPECT_TRUE(out.accepted) << due[0].command << ": " << out.why.message;
  m.Collect();
  return due[0].command;
}

// Mows, then the user paused it.
Mower Paused(LogicConfig config = Mower::Config(0)) {
  Mower m(config);
  m.Mow(1);
  EXPECT_TRUE(m.core.Command("mowing.pause", kNone).accepted);
  m.Run(1);
  m.core.TakeEffects();
  m.events.clear();
  return m;
}

// Beside the station in IDLE.
Mower OnTheLawn() {
  Mower m;
  m.Contact(false);
  m.core.OnPose(Mower::PoseAt(1.0));
  m.Run(1);
  m.core.TakeEffects();
  m.events.clear();
  return m;
}

void Emergency(Mower& m, int reason) {
  m.hw.emergency = reason != 0;
  m.hw.emergency_reason = reason;
  m.Report();
  m.Collect();
}

// A thing ahead for a second, in view or out of it.
void Sees(Mower& m, bool in_view, const std::string& kind = "OBJECT") {
  ObstacleSample sample{true, {}};
  sample.tracks = {{1, kind, true, in_view, 0.5, 2, 1.6, 0.0, 0.2, 0.05}};
  m.core.OnObstacleStatus(sample, m.t);
  m.core.OnLocalObstacles(sample, m.t);
  m.Run(1);
}

// Paused while it mowed for a thing that went out of view just now.
Mower HeldByAThing() {
  Mower m(Mower::Config(0));
  m.core.SetObstacleMode(2, 2);
  m.Mow(1);
  Sees(m, true);
  EXPECT_EQ(m.core.RobotState().pause_reason, "OBSTACLE");
  Sees(m, false);
  m.events.clear();
  return m;
}

}  // namespace

TEST(Remote, AStartIsAnnouncedAndThenGoesAsAtHome) {
  Mower m;
  const auto out = Away(m, "mowing.start", {{"client", "phone"}});
  ASSERT_TRUE(out.accepted) << out.why.message;
  ASSERT_TRUE(out.result.contains("announced_s"));
  EXPECT_EQ(out.result["announced_s"], 10);
  EXPECT_EQ(out.result["state"], "IDLE");
  EXPECT_TRUE(Moves(m).empty());
  EXPECT_EQ(m.Of("REMOTE_START", "command"), "mowing.start");
  EXPECT_EQ(m.Of("REMOTE_START", "seconds"), 10);
  EXPECT_EQ(m.Of("REMOTE_START", "client"), "phone");
  EXPECT_EQ(m.Of("REMOTE_START", "until"), m.Wall(m.t + kAnnounceS));
  // mowbite_safety and the update see a mower that is about to drive.
  EXPECT_TRUE(m.core.RobotState().starting);
  m.Run(kAnnounceS - 1);
  EXPECT_TRUE(Moves(m).empty());
  m.Run(3);
  EXPECT_EQ(RunAnnounced(m), "mowing.start");
  EXPECT_EQ(m.Count("REMOTE_CANCELED"), 0);
  m.LeaveTheStation();
}

// An app opened meanwhile sees it in robot_state.
TEST(Remote, TheStateTellsHowLongTheAnnouncementLasts) {
  Mower m = Paused();
  EXPECT_FALSE(m.core.RobotState().announced);
  ASSERT_TRUE(Away(m, "mowing.continue").accepted);
  ASSERT_TRUE(m.core.RobotState().announced);
  EXPECT_EQ(m.core.RobotState().announced->by, "remote");
  EXPECT_EQ(m.core.RobotState().announced->command, "mowing.continue");
  EXPECT_EQ(m.core.RobotState().announced->seconds_left, 10);
  m.Run(4);
  EXPECT_EQ(m.core.RobotState().announced->seconds_left, 7);
  m.core.OnTouched();
  EXPECT_FALSE(m.core.RobotState().announced);

  Mower plan;
  ScheduleRun run;
  run.run_id = kPlanRun;
  ASSERT_TRUE(plan.core.StartRun(run, Reason(), plan.t).empty());
  plan.Run(3);
  ASSERT_TRUE(plan.core.RobotState().announced);
  EXPECT_EQ(plan.core.RobotState().announced->by, "schedule");
  EXPECT_EQ(plan.core.RobotState().announced->command, "mowing.start");
  EXPECT_EQ(plan.core.RobotState().announced->seconds_left, 7);
  plan.Run(10);
  EXPECT_FALSE(plan.core.RobotState().announced);
}

TEST(Remote, AtHomeNothingIsAnnounced) {
  Mower m;
  const auto out = m.core.Command("mowing.start", kNone);
  ASSERT_TRUE(out.accepted);
  EXPECT_FALSE(out.result.contains("announced_s"));
  EXPECT_TRUE(m.core.TakeDockCheck());
  m.Collect();
  EXPECT_EQ(m.Count("REMOTE_START"), 0);
}

TEST(Remote, WhatSpeaksAgainstTheStartIsToldAtOnce) {
  Mower m;
  m.node_problem = Reason("PLANNER_MISSING", "no planner");
  const auto out = Away(m, "mowing.start");
  EXPECT_FALSE(out.accepted);
  EXPECT_EQ(out.why.code, "PLANNER_MISSING");
  m.Collect();
  EXPECT_EQ(m.Count("MOWING_REFUSED"), 1);
  EXPECT_EQ(m.Count("REMOTE_START"), 0);
  EXPECT_FALSE(m.core.RobotState().starting);
}

TEST(Remote, GoingOnAndGoingHomeFromAPauseAreAnnounced) {
  for (const std::string name : {"mowing.continue", "mowing.abort"}) {
    Mower m = Paused();
    ASSERT_TRUE(Away(m, name).accepted) << name;
    m.Run(kAnnounceS - 1);
    EXPECT_EQ(m.core.RobotState().state, "PAUSED") << name;
    EXPECT_FALSE(m.core.BladeWanted()) << name;
    m.Run(3);
    EXPECT_EQ(m.core.RobotState().state, "PAUSED") << name;
    EXPECT_EQ(RunAnnounced(m), name);
    EXPECT_EQ(m.core.RobotState().state, name == "mowing.abort" ? "DOCKING" : "MOWING") << name;
  }
}

TEST(Remote, WhileItMowsTheWayHomeNeedsNoAnnouncement) {
  Mower m(Mower::Config(0));
  m.Mow(1);
  ASSERT_TRUE(Away(m, "mowing.abort").accepted);
  m.Collect();
  EXPECT_EQ(m.Count("REMOTE_START"), 0);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
}

TEST(Remote, TheDriveHomeFromTheLawnIsAnnounced) {
  Mower m = OnTheLawn();
  ASSERT_TRUE(Away(m, "docking.start").accepted);
  m.Run(kAnnounceS - 1);
  EXPECT_EQ(m.core.RobotState().state, "IDLE");
  m.Run(3);
  EXPECT_EQ(RunAnnounced(m), "docking.start");
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
}

TEST(Remote, WithoutAHeadingTheAlignmentIsAnnouncedToo) {
  Mower m = OnTheLawn();
  m.fixed = true;
  m.core.OnDrivableAreas({{{-20, -20}, {20, -20}, {20, 20}, {-20, 20}}}, {});
  m.core.SetTurningRadius(0.6);
  PoseSnapshot pose = Mower::PoseAt(5.0, false);
  m.core.OnPose(pose);
  m.Run(1);
  const auto out = Away(m, "docking.start");
  ASSERT_TRUE(out.accepted) << out.why.message;
  ASSERT_TRUE(out.result.contains("announced_s"));
  m.Run(kAnnounceS - 1);
  EXPECT_EQ(m.core.RobotState().sub_state, "");
  m.Run(3);
  EXPECT_EQ(RunAnnounced(m), "docking.start");
  EXPECT_EQ(m.core.RobotState().sub_state, "ALIGNING");
}

// Every command, whatever it is, in every stand: nothing sets the wheels going within the announcement.
TEST(Remote, NoCommandDrivesAStandingMowerUnannounced) {
  int announced = 0;
  for (const auto& command : mowbite_api::Commands()) {
    for (int stand = 0; stand < 3; ++stand) {
      Mower m = stand == 0 ? Mower() : stand == 1 ? OnTheLawn() : Paused();
      m.core.TakeEffects();
      const std::string before = m.core.RobotState().state;
      if (mowbite_api::HomeOnly(command.name)) continue;
      const auto out = Away(m, command.name);
      const std::string what = command.name + " in stand " + std::to_string(stand);
      for (int s = 0; s < static_cast<int>(kAnnounceS) - 1; ++s) {
        EXPECT_TRUE(Moves(m).empty()) << what;
        const std::string now = m.core.RobotState().state;
        EXPECT_TRUE(now == before || now == "AREA_RECORDING") << what << ": " << now;
        EXPECT_FALSE(m.core.BladeWanted()) << what;
        m.Run(1);
      }
      announced += out.result.contains("announced_s") ? 1 : 0;
    }
  }
  // mowing.start on the station and the lawn, docking.start on the lawn, continue and abort in the pause.
  EXPECT_EQ(announced, 5);
}

TEST(Remote, AnyCommandKeyOrStopEndsTheAnnouncement) {
  using End = void (*)(Mower&);
  const std::vector<std::pair<std::string, End>> ends = {
      {"rpc", [](Mower& m) { EXPECT_TRUE(Away(m, "mowing.pause").accepted); }},
      {"rpc", [](Mower& m) { EXPECT_TRUE(m.core.Command("mowing.abort", kNone).accepted); }},
      {"rpc", [](Mower& m) { EXPECT_TRUE(m.core.Command("docking.abort", kNone).accepted); }},
      {"rpc", [](Mower& m) { m.core.OnTouched(); }},
      {"rpc", [](Mower& m) { m.core.OnRestStop(); }},
      {"emergency", [](Mower& m) { Emergency(m, kEmergencyStop); }},
      {"hold", [](Mower& m) { m.hw.hold = true; m.Report(); }},
      {"undocked", [](Mower& m) { m.Contact(false); m.Report(); }},
  };
  for (const auto& [source, end] : ends) {
    Mower m;
    ASSERT_TRUE(Away(m, "mowing.start").accepted);
    m.Run(5);
    end(m);
    m.Run(1);
    EXPECT_EQ(m.Of("REMOTE_CANCELED", "source"), source);
    EXPECT_EQ(m.Of("REMOTE_CANCELED", "command"), "mowing.start");
    Emergency(m, 0);
    m.hw.hold = false;
    m.Contact(true);
    m.Run(20);
    EXPECT_TRUE(Moves(m).empty()) << source;
    EXPECT_EQ(m.Count("REMOTE_CANCELED"), 1) << source;
  }
}

TEST(Remote, AChangeInTheAppLeavesTheAnnouncementAlone) {
  Mower m;
  ASSERT_TRUE(Away(m, "mowing.start").accepted);
  m.Run(5);
  m.core.OnAppAction();
  m.Run(7);
  EXPECT_EQ(RunAnnounced(m), "mowing.start");
}

TEST(Remote, ASecondTapBeginsTheAnnouncementAnew) {
  Mower m;
  ASSERT_TRUE(Away(m, "mowing.start").accepted);
  m.Run(6);
  ASSERT_TRUE(Away(m, "mowing.start").accepted);
  m.Run(kAnnounceS - 1);
  EXPECT_TRUE(Moves(m).empty());
  EXPECT_EQ(m.Count("REMOTE_START"), 2);
  EXPECT_EQ(m.Count("REMOTE_CANCELED"), 1);
  m.Run(3);
  EXPECT_EQ(RunAnnounced(m), "mowing.start");
}

TEST(Remote, NothingElseStartsMeanwhile) {
  Mower m;
  ASSERT_TRUE(Away(m, "mowing.start").accepted);
  ScheduleRun run;
  run.run_id = kPlanRun;
  EXPECT_EQ(m.core.StartRun(run, Reason(), m.t).code, "BUSY");
  m.Run(12);
  EXPECT_EQ(RunAnnounced(m), "mowing.start");
}

// What held the mower is let go only once it drives: ended early the hold would let it go on unannounced.
TEST(Remote, AnObstacleStaysOneUntilTheAnnouncementIsOver) {
  Mower m = HeldByAThing();
  Sees(m, true);
  EXPECT_FALSE(Away(m, "mowing.continue").accepted);
  EXPECT_EQ(m.Count("REMOTE_START"), 0);
  Sees(m, false);
  ASSERT_TRUE(Away(m, "mowing.continue").accepted);
  for (int i = 0; i < 9; ++i) {
    Sees(m, false);
    ASSERT_EQ(m.core.RobotState().pause_reason, "OBSTACLE") << i;
  }
  Sees(m, false);
  Sees(m, false);
  EXPECT_EQ(RunAnnounced(m), "mowing.continue");
  EXPECT_TRUE(m.core.Mowing());
}

// The thing is gone while the way home is announced: the mowing was ended, so the mower does not mow on but drives
// home, or stands until someone sends it on when the announcement was stopped.
TEST(Remote, EndedFromAwayItNeverMowsOnByItself) {
  for (const bool stopped : {false, true}) {
    Mower m = HeldByAThing();
    ASSERT_TRUE(Away(m, "mowing.abort").accepted);
    for (int i = 0; i < 12; ++i) {
      if (stopped && i == 3) m.core.OnTouched();
      m.core.OnObstacleStatus({true, {}}, m.t);
      m.Run(1);
      EXPECT_EQ(m.core.RobotState().state, "PAUSED") << i;
      EXPECT_FALSE(m.core.BladeWanted()) << i;
    }
    EXPECT_EQ(m.core.RobotState().pause_reason, "MANUAL");
    EXPECT_EQ(m.Of("REMOTE_CANCELED", "source"), stopped ? json("rpc") : json());
    EXPECT_EQ(RunAnnounced(m), stopped ? "" : "mowing.abort");
    EXPECT_EQ(m.core.RobotState().state, stopped ? "PAUSED" : "DOCKING");
  }
}

// Where it would not drive home there is nothing to announce: the mowing is over at once, as ended from home.
TEST(Remote, EndedFromAwayWhereItCannotDriveTheMowingIsOverAtOnce) {
  const std::vector<std::pair<std::string, std::function<void(Mower&)>>> cases = {
      {"emergency", [](Mower& m) { Emergency(m, 1 << 13); }},
      {"hold", [](Mower& m) { m.hw.hold = true; }},
      {"contact", [](Mower& m) { m.Contact(true); }}};
  for (const auto& [what, set] : cases) {
    Mower m = Paused();
    set(m);
    m.Report();
    m.Run(1);
    ASSERT_EQ(m.core.RobotState().state, "PAUSED") << what;
    m.core.TakeEffects();
    m.events.clear();
    ASSERT_TRUE(Away(m, "mowing.abort").accepted) << what;
    EXPECT_TRUE(Moves(m).empty()) << what;
    m.Run(kAnnounceS + 2);
    EXPECT_EQ(m.core.RobotState().state, "IDLE") << what;
    EXPECT_EQ(m.Count("REMOTE_START"), 0) << what;
    EXPECT_EQ(m.Count("REMOTE_CANCELED"), 0) << what;
    EXPECT_EQ(RunAnnounced(m), "") << what;
  }
}

// Sent on from away, the thing is gone before the announcement is over: it mows on as it would have anyway.
TEST(Remote, AMowerThatGoesOnByItselfEndsTheAnnouncement) {
  Mower m = HeldByAThing();
  ASSERT_TRUE(Away(m, "mowing.continue").accepted);
  for (int i = 0; i < 12; ++i) {
    m.core.OnObstacleStatus({true, {}}, m.t);
    m.Run(1);
  }
  EXPECT_EQ(m.Of("REMOTE_CANCELED", "source"), "state");
  EXPECT_EQ(RunAnnounced(m), "");
  EXPECT_TRUE(m.core.Mowing());
}

// The sensors went quiet during the announcement: nobody knows any more what stands there.
TEST(Remote, AfterTheAnnouncementEveryCheckRunsAgain) {
  for (const bool heading : {true, false}) {
    Mower m = OnTheLawn();
    m.fixed = true;
    m.core.OnDrivableAreas({{{-20, -20}, {20, -20}, {20, 20}, {-20, 20}}}, {});
    m.core.SetTurningRadius(0.6);
    m.core.SetObstacleMode(2, 2);
    m.core.OnPose(Mower::PoseAt(2.0, heading));
    Sees(m, true, "PERSON");
    Sees(m, false, "PERSON");
    const std::string command = heading ? "mowing.start" : "docking.start";
    const auto out = Away(m, command);
    ASSERT_TRUE(out.accepted) << command << ": " << out.why.message;
    m.Run(kAnnounceS + 1);
    const auto due = m.core.TakeAligned();
    ASSERT_EQ(due.size(), 1U) << command;
    const auto now = m.core.Command(due[0].command, due[0].params, m.node_problem);
    EXPECT_FALSE(now.accepted) << command;
    EXPECT_EQ(now.why.code, "OBSTACLE") << command;
  }
}

TEST(RemoteEmergency, StopOrALiftIsReleasedOnlyAtHome) {
  for (const int reason : {kEmergencyStop, kEmergencyLift, kEmergencyLiftMultiple, kEmergencyLift | kEmergencyCollision}) {
    Mower m;
    Emergency(m, kEmergencyLatch | reason);
    EXPECT_TRUE(m.core.RobotState().emergency_home_only);
    const auto out = Away(m, "emergency.reset");
    EXPECT_FALSE(out.release);
    EXPECT_FALSE(out.accepted);
    ASSERT_EQ(out.why.code, "HOME_ONLY");
    EXPECT_EQ(out.data["event"], "EMERGENCY_RESET_REFUSED");
    // Let go it stays one.
    Emergency(m, kEmergencyLatch);
    EXPECT_TRUE(m.core.RobotState().emergency_home_only);
    EXPECT_FALSE(Away(m, "emergency.reset").release);
    EXPECT_TRUE(m.core.Command("emergency.reset", kNone).release);
    Emergency(m, 0);
    EXPECT_FALSE(m.core.RobotState().emergency_home_only);
    // The next one is judged anew.
    Emergency(m, kEmergencyLatch | (1 << 13));
    EXPECT_TRUE(Away(m, "emergency.reset").release);
  }
}

TEST(RemoteEmergency, EveryOtherReasonIsReleasedFromAway) {
  for (int bit = 0; bit < 25; ++bit) {
    const int reason = 1 << bit;
    if (reason == kEmergencyStop || reason == kEmergencyLift || reason == kEmergencyLiftMultiple) continue;
    Mower m;
    Emergency(m, reason);
    EXPECT_TRUE(Away(m, "emergency.reset").release) << bit;
  }
}

TEST(RemoteEmergency, StopJoiningAnotherReasonCounts) {
  Mower m;
  Emergency(m, 1 << 13);
  EXPECT_FALSE(m.core.RobotState().emergency_home_only);
  Emergency(m, (1 << 13) | kEmergencyStop);
  Emergency(m, 1 << 13);
  EXPECT_EQ(Away(m, "emergency.reset").why.code, "HOME_ONLY");
}

TEST(RemoteEmergency, ItOutlivesARestartUntilTheEmergencyEnds) {
  TestCore core(Mower::Config(0));
  core.RestoreHomeOnly(true);
  core.SetRestartHold(true);
  HardwareSnapshot hw;
  hw.telemetry_ok = hw.battery_ok = true;
  core.OnHardwareStatus(hw);
  EXPECT_EQ(core.RemoteCommand("emergency.reset", kNone, Reason()).why.code, "HOME_ONLY");
  core.SetRestartHold(false);
  core.OnHardwareStatus(hw);
  EXPECT_FALSE(core.RobotState().emergency_home_only);
}

// A crash of the OS while it mowed holds as well, and nobody pressed STOP: that is released from away.
TEST(RemoteEmergency, ARestartHoldAloneIsReleasedFromAway) {
  TestCore core(Mower::Config(0));
  core.RestoreHomeOnly(false);
  core.SetRestartHold(true);
  EXPECT_TRUE(core.RemoteCommand("emergency.reset", kNone, Reason()).release);
}
