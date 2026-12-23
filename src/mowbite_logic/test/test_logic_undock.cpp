#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "mowbite_logic/logic_core.h"
#include "logic_test_core.h"

using namespace mowbite_logic;

namespace {

const std::string kStart = "mowing.start";
const std::string kAbort = "undocking.abort";

// The station of the simulation: backing in going west, the mower faces east on the contacts.
const DockPose kDock{-1.0, 0.0, M_PI};
// A lawn that reaches to 0.5 m in front of the station, and one that begins 1 m in front of it.
const Ring kLawn{{-0.5, -2.0}, {4.0, -2.0}, {4.0, 2.0}, {-0.5, 2.0}};
const Ring kFarLawn{{0.0, -2.0}, {4.0, -2.0}, {4.0, 2.0}, {0.0, 2.0}};
// Where the reference check puts base_link: 2 cm in front of the recorded station.
const double kStartX = kDock.x + 0.02;

double Rad(double degrees) {
  return degrees * M_PI / 180.0;
}

HardwareSnapshot Healthy(bool contact) {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  hw.dock_contact = contact;
  return hw;
}

PoseSnapshot PoseAt(double x, double y, float accuracy = 0.02f, bool heading = true) {
  PoseSnapshot pose;
  pose.x = x;
  pose.y = y;
  pose.position_accuracy = accuracy;
  pose.orientation_accuracy = heading ? 0.01f : 999.0f;
  pose.orientation_valid = heading;
  return pose;
}

LogicConfig Tron() {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  return config;
}

// Contacts in front: on the same station the mower faces west, the way in.
LogicConfig Front() {
  LogicConfig config;
  config.dock_contact_x = 0.3;
  return config;
}

// On the contacts of the recorded station, as after a start there.
TestCore Docked(const Ring& lawn = kLawn, LogicConfig config = Tron()) {
  TestCore core{config};
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnHardwareStatus(Healthy(true));
  core.OnCapabilities(true);
  core.OnPose(PoseAt(kDock.x, kDock.y, 0.02f, false));
  core.OnMowMap({{"lawn", "Lawn", true}}, Reason());
  core.OnMapDock(kDock);
  core.OnDrivableAreas({lawn}, {});
  core.TakeEvents();
  core.TakeNotices();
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

const Event* Find(const std::vector<Event>& events, const std::string& type) {
  auto it = std::find_if(events.begin(), events.end(), [&](const Event& e) { return e.type == type; });
  return it == events.end() ? nullptr : &*it;
}

// start_mowing on the station and a reference check that passes.
void StartUndocking(TestCore& core) {
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_TRUE(core.TakeDockCheck());
  const Reason why = core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "");
  ASSERT_TRUE(why.empty()) << why.code << ": " << why.message;
}

// Charging is off: the way out goes to the follower.
UndockPath ChargedOff(TestCore& core) {
  EXPECT_TRUE(core.TakeChargeOff());
  core.OnChargeOff(true, "charging off");
  const auto path = core.TakeUndockPath();
  EXPECT_TRUE(path);
  return path.value_or(UndockPath());
}

// The mower got out: off the contacts, 0.75 m along the way.
void Out(TestCore& core) {
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(kStartX + 0.75, kDock.y));
}

}  // namespace

TEST(UndockPlan, StraightAheadInPosesAtMostATenthApart) {
  UndockConfig config;
  const UndockPath path = PlanUndock(1.0, 2.0, M_PI / 2, false, config);
  ASSERT_EQ(path.poses.size(), 9u);
  for (size_t i = 0; i < path.poses.size(); i++) {
    EXPECT_NEAR(path.poses[i].x, 1.0, 1e-9);
    EXPECT_NEAR(path.poses[i].y, 2.0 + 0.1 * i, 1e-9);
    EXPECT_DOUBLE_EQ(path.poses[i].heading, M_PI / 2);
  }
  config.distance = 0.15;
  EXPECT_EQ(PlanUndock(0, 0, 0, false, config).poses.size(), 3u);
  config.distance = 0.85;
  const UndockPath odd = PlanUndock(0, 0, 0, false, config);
  EXPECT_EQ(odd.poses.size(), 10u);
  EXPECT_NEAR(odd.poses.back().x, 0.85, 1e-9);
}

TEST(UndockPlan, TheCorridorReachesBehindTheStartAndAlongTheWay) {
  const UndockPath path = PlanUndock(1.0, 2.0, M_PI / 2, false, UndockConfig());
  EXPECT_TRUE(InsideRing(path.corridor, 1.0, 2.0));
  EXPECT_TRUE(InsideRing(path.corridor, 1.0, 1.95));
  EXPECT_TRUE(InsideRing(path.corridor, 1.09, 2.5));
  EXPECT_FALSE(InsideRing(path.corridor, 1.11, 2.5));
  EXPECT_TRUE(InsideRing(path.corridor, 0.95, 2.79));
  EXPECT_FALSE(InsideRing(path.corridor, 1.0, 2.81));
}

TEST(UndockPlan, StraightBackFacingTheWayTheMowerFaces) {
  const UndockPath path = PlanUndock(1.0, 2.0, M_PI / 2, true, UndockConfig());
  EXPECT_TRUE(path.reverse);
  ASSERT_EQ(path.poses.size(), 9u);
  for (size_t i = 0; i < path.poses.size(); i++) {
    EXPECT_NEAR(path.poses[i].x, 1.0, 1e-9);
    EXPECT_NEAR(path.poses[i].y, 2.0 - 0.1 * i, 1e-9);
    EXPECT_DOUBLE_EQ(path.poses[i].heading, M_PI / 2);
  }
  // The corridor reaches behind the start along the way out, which lies behind the mower.
  EXPECT_TRUE(InsideRing(path.corridor, 1.0, 2.05));
  EXPECT_TRUE(InsideRing(path.corridor, 1.0, 1.21));
  EXPECT_FALSE(InsideRing(path.corridor, 1.0, 1.19));
  EXPECT_FALSE(InsideRing(path.corridor, 1.0, 2.11));
  EXPECT_FALSE(PlanUndock(1.0, 2.0, M_PI / 2, false, UndockConfig()).reverse);
}

TEST(UndockPlan, ReachableInAnAreaOutsideOfTheObstacles) {
  const Ring obstacle{{1.0, -0.5}, {2.0, -0.5}, {2.0, 0.5}, {1.0, 0.5}};
  EXPECT_TRUE(Reachable({kLawn}, {}, 0.0, 0.0));
  EXPECT_FALSE(Reachable({kLawn}, {}, -0.6, 0.0));
  EXPECT_FALSE(Reachable({kLawn}, {obstacle}, 1.5, 0.0));
  EXPECT_FALSE(Reachable({}, {}, 0.0, 0.0));
  EXPECT_TRUE(Reachable({kFarLawn, kLawn}, {}, -0.2, 0.0));
}

TEST(UndockPlan, TheCourseCountsOnlyFarEnoughOut) {
  EXPECT_FALSE(CourseError(0, 0, 0, 0.2, 0.1, 0.3));
  EXPECT_NEAR(CourseError(0, 0, 0, 0.3, 0.3, 0.3).value_or(99), M_PI / 4, 1e-12);
  EXPECT_NEAR(CourseError(0, 0, 0, 0.3, -0.3, 0.3).value_or(99), -M_PI / 4, 1e-12);
  // Across the wrap of the angle.
  EXPECT_NEAR(CourseError(0, 0, M_PI, -0.4, -0.01, 0.3).value_or(99), 0.01 / 0.4, 1e-3);
}

// The planner gone during the reference check: the mower stays on the station.
TEST(Undock, TheNodeRefusesAStartWhoseCheckCameBack) {
  TestCore core = Docked();
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_TRUE(core.TakeDockCheck());
  EXPECT_TRUE(core.MowingDockCheck());
  core.TakeEvents();
  EXPECT_EQ(core.RefuseDockCheck(Reason("PLANNER_MISSING", "The planner is not running")).code, "PLANNER_MISSING");
  EXPECT_FALSE(core.MowingDockCheck());
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeChargeOff());
  const auto events = core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "PLANNER_MISSING");
  EXPECT_EQ(core.RefuseDockCheck(Reason("PLANNER_MISSING", "")).code, "STOPPED");
}

// Carried onto the station the heading is loose: its part counts not, the reference check sets it.
TEST(Undock, OnTheStationOnlyThePositionWithoutTheHeadingCounts) {
  TestCore core = Docked();
  PoseSnapshot loose = PoseAt(kDock.x, kDock.y, 0.052f);
  loose.orientation_accuracy = 0.35f;
  loose.position_accuracy_at_heading = 0.02f;
  core.OnPose(loose);
  EXPECT_TRUE(core.StartProblem().empty()) << core.StartProblem().message;
  loose.position_accuracy_at_heading = 0.04f;
  core.OnPose(loose);
  EXPECT_EQ(core.StartProblem().code, "POSITION_ACCURACY");
  // Off the station the whole of it counts.
  core.OnHardwareStatus(Healthy(false));
  loose.position_accuracy = 0.2f;
  loose.position_accuracy_at_heading = 0.02f;
  core.OnPose(loose);
  EXPECT_EQ(core.StartProblem().code, "POSITION_ACCURACY");
}

TEST(Undock, ACheckThatPassesStartsWithChargingOff) {
  TestCore core = Docked();
  StartUndocking(core);
  EXPECT_TRUE(core.Undocking());
  EXPECT_FALSE(core.Idle());
  EXPECT_FALSE(core.Mowing());
  EXPECT_EQ(core.RobotState().state, "UNDOCKING");
  // Nothing moves before charging is off.
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_TRUE(core.TakeChargeOff());
  EXPECT_FALSE(core.TakeChargeOff());
  const auto events = core.TakeEvents();
  const Event* state = Find(events, "STATE");
  ASSERT_TRUE(state);
  EXPECT_EQ(state->details["state"], "UNDOCKING");
  EXPECT_FALSE(Find(events, "MOWING_REFUSED"));
  EXPECT_TRUE(Enabled(core, "undocking.abort"));
  EXPECT_FALSE(Enabled(core, "mowing.start"));
  EXPECT_EQ(core.StartProblem().code, "BUSY");
  EXPECT_EQ(core.StartProblem().fields["state"], "UNDOCKING");
  EXPECT_FALSE(core.BladeWanted());
}

TEST(Undock, TheWayOutStartsWhereTheMowerStands) {
  TestCore core = Docked();
  StartUndocking(core);
  const UndockPath path = ChargedOff(core);
  ASSERT_EQ(path.poses.size(), 9u);
  EXPECT_NEAR(path.poses.front().x, kStartX, 1e-9);
  EXPECT_NEAR(path.poses.back().x, kStartX + 0.8, 1e-9);
  for (const auto& p : path.poses) {
    EXPECT_NEAR(p.y, 0.0, 1e-9);
    EXPECT_NEAR(std::remainder(p.heading, 2 * M_PI), 0.0, 1e-9);
  }
  EXPECT_DOUBLE_EQ(path.speed, 0.15);
  EXPECT_DOUBLE_EQ(path.stall_time, 2.0);
  EXPECT_TRUE(InsideRing(path.corridor, kStartX, 0.0));
  EXPECT_TRUE(core.FollowerActive());
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_FALSE(core.BladeWanted());
}

TEST(Undock, AWayOutThatEndsOutsideIsShortenedDownToTheOldDistance) {
  // The areas end 1.13 m in front of where the mower stands: 1.2 m would end outside, 1.1 m fits.
  const Ring short_lawn{{-0.5, -2.0}, {0.15, -2.0}, {0.15, 2.0}, {-0.5, 2.0}};
  TestCore core = Docked(short_lawn);
  core.SetUndockDistance(1.2);
  StartUndocking(core);
  const UndockPath path = ChargedOff(core);
  EXPECT_NEAR(path.poses.back().x, kStartX + 1.1, 1e-9);
  // Not below 0.8 m: where that ends outside too, the mower does not leave.
  const Ring shorter{{-0.5, -2.0}, {-0.3, -2.0}, {-0.3, 2.0}, {-0.5, 2.0}};
  TestCore stuck = Docked(shorter);
  stuck.SetUndockDistance(1.2);
  const Reason why = stuck.StartProblem();
  EXPECT_EQ(why.code, "DOCK_UNREACHABLE");
  EXPECT_NE(why.message.find("0.80 m straight ahead ends outside"), std::string::npos) << why.message;
}

// An obstacle across the way out stops it, also where every end lies beyond it in the lawn.
TEST(Undock, AnObstacleOnTheWayOutStopsItNotOnlyAtItsEnd) {
  TestCore core = Docked();
  core.SetUndockDistance(1.2);
  ASSERT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
  const Ring strip{{kStartX + 0.3, -1.0}, {kStartX + 0.4, -1.0}, {kStartX + 0.4, 1.0}, {kStartX + 0.3, 1.0}};
  core.OnDrivableAreas({kLawn}, {strip});
  EXPECT_EQ(core.StartProblem().code, "DOCK_UNREACHABLE");
}

// Out of an inactive area the station stands in, but never across or into one.
TEST(Undock, AnInactiveAreaOnTheWayOutStopsItUnlessTheStationStandsInIt) {
  const auto box = [](double x0, double x1) {
    return Ring{{kStartX + x0, -1.0}, {kStartX + x1, -1.0}, {kStartX + x1, 1.0}, {kStartX + x0, 1.0}};
  };
  TestCore core = Docked();
  core.SetUndockDistance(1.2);
  const auto problem = [&core](const Ring& inactive) {
    core.OnInactiveAreas({inactive});
    return core.StartProblem().code;
  };
  EXPECT_EQ(problem(box(0.3, 0.4)), "DOCK_UNREACHABLE");
  EXPECT_EQ(problem(box(-0.5, 0.4)), "");
  EXPECT_EQ(problem(box(-0.5, 3.0)), "DOCK_UNREACHABLE");
}

TEST(Undock, WithTheContactsInFrontTheMowerLeavesBackwards) {
  TestCore core = Docked(kLawn, Front());
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_NEAR(core.TakeDockCheck().value_or(99), M_PI, 1e-12);
  core.TakeNotices();
  const Reason why = core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "");
  ASSERT_TRUE(why.empty()) << why.code << ": " << why.message;
  EXPECT_TRUE(core.Undocking());
  const auto notices = core.TakeNotices();
  EXPECT_TRUE(std::any_of(notices.begin(), notices.end(), [](const std::string& n) {
    return n == "Undocking: charging off, then 0.80 m straight back";
  }));
  const UndockPath path = ChargedOff(core);
  EXPECT_TRUE(path.reverse);
  ASSERT_EQ(path.poses.size(), 9u);
  EXPECT_NEAR(path.poses.front().x, kStartX, 1e-9);
  EXPECT_NEAR(path.poses.back().x, kStartX + 0.8, 1e-9);
  for (const auto& p : path.poses) {
    EXPECT_NEAR(p.y, 0.0, 1e-9);
    EXPECT_NEAR(std::remainder(p.heading - M_PI, 2 * M_PI), 0.0, 1e-9);
  }
  // Backwards at most at the docking speed (G41).
  EXPECT_DOUBLE_EQ(path.speed, 0.1);
  EXPECT_TRUE(InsideRing(path.corridor, kStartX, 0.0));
  Out(core);
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(core.Mowing());
}

TEST(Undock, WithTheContactsInFrontTheCourseProbeLooksAlongTheWayBack) {
  TestCore core = Docked(kLawn, Front());
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  // The GNSS antenna 0.1 m ahead of base_link, which faces west; the mower leaves east.
  const double ax = kStartX - 0.1;
  core.OnGnssFix(ax, 0.0);
  core.OnGnssFix(ax + 0.4 * std::cos(Rad(8)), 0.4 * std::sin(Rad(8)));
  EXPECT_TRUE(core.FollowerActive());
  EXPECT_FALSE(core.TakeDriveCancel());
  core.OnGnssFix(ax + 0.45 * std::cos(Rad(-15)), 0.45 * std::sin(Rad(-15)));
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_TRUE(core.TakeDriveCancel());
}

TEST(Undock, WithTheContactsInFrontTheEndOfTheWayBackCounts) {
  TestCore core = Docked(kFarLawn, Front());
  const Reason why = core.StartProblem();
  EXPECT_EQ(why.code, "DOCK_UNREACHABLE");
  EXPECT_NE(why.message.find("0.80 m straight back ends outside"), std::string::npos) << why.message;
  core.SetUndockDistance(1.2);
  EXPECT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
}

// A person in front of the station: the way off it waits, but not for ever. A thing there may be the station itself.
TEST(Undock, APersonWhoStaysEndsUndocking) {
  TestCore core = Docked();
  core.SetObstacleMode(2, 2);
  StartUndocking(core);
  ChargedOff(core);
  Out(core);
  core.TakeEvents();
  double t = 100;
  core.OnObstacleStatus({true, {{6, "OBJECT", true, true, 0.7, 2, 0.0, 0.0, 0.0, 0.0}}}, t);
  EXPECT_TRUE(core.GateGo());
  const ObstacleSample person{true, {{7, "PERSON", true, true, 0.7, 2, 0.0, 0.0, 0.0, 0.0}}};
  for (; t < 219; t += 0.5) {
    core.OnObstacleStatus(person, t);
    core.OnTick(t);
  }
  EXPECT_FALSE(core.GateGo());
  EXPECT_FALSE(core.TakeDriveCancel());
  for (; t < 222; t += 0.5) {
    core.OnObstacleStatus(person, t);
    core.OnTick(t);
  }
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel);
  EXPECT_EQ(cancel->code, "OBSTACLE");
  core.OnUndockEnded(LegEnd::kCanceled, *cancel);
  EXPECT_FALSE(core.Mowing());
  const auto events = core.TakeEvents();
  const auto failed = std::find_if(events.begin(), events.end(),
                                   [](const Event& e) { return e.type == "UNDOCKING_FAILED"; });
  ASSERT_NE(failed, events.end());
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_NE(failed->details["message"].get<std::string>().find("obstacle"), std::string::npos);
}

TEST(Undock, UndockedThenMowing) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  Out(core);
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(core.Mowing());
  const auto events = core.TakeEvents();
  ASSERT_GE(events.size(), 2u);
  EXPECT_EQ(events[0].type, "UNDOCKED");
  EXPECT_FALSE(events[0].details.contains("reason"));
  EXPECT_EQ(events[1].type, "STATE");
  EXPECT_EQ(events[1].details["state"], "MOWING");
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_TRUE(outcome->undocked);
  EXPECT_FALSE(outcome->for_drive);
  EXPECT_TRUE(outcome->why.empty());
  EXPECT_FALSE(core.TakeChargeOn());
  EXPECT_FALSE(Enabled(core, "undocking.abort"));
  // A late end of the follower changes nothing.
  core.OnUndockEnded(LegEnd::kFailed, Reason("TIMEOUT", "late"));
  EXPECT_TRUE(core.Mowing());
}

// robot_state names the job from undocking for it on: a new job takes the id it showed, an aborted way out drops it.
TEST(Undock, TheStateNamesTheJobFromUndockingOn) {
  TestCore core = Docked();
  StartUndocking(core);
  const std::string job = core.RobotState().job_id;
  EXPECT_EQ(core.RobotState().state, "UNDOCKING");
  ASSERT_FALSE(job.empty());
  EXPECT_TRUE(core.JobId().empty());
  ChargedOff(core);
  Out(core);
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  ASSERT_TRUE(core.Mowing());
  EXPECT_EQ(core.JobId(), job);
  EXPECT_EQ(core.RobotState().job_id, job);
  // Back on the station with the job open: the next way out names it again.
  core.OnHardwareStatus(Healthy(true));
  core.OnPose(PoseAt(kDock.x, kDock.y, 0.02f, false));
  ASSERT_TRUE(core.Command("mowing.abort", json::object()).accepted);
  ASSERT_TRUE(core.Idle());
  EXPECT_EQ(core.RobotState().job_id, "");
  StartUndocking(core);
  EXPECT_EQ(core.RobotState().job_id, job);

  TestCore other = Docked();
  StartUndocking(other);
  EXPECT_FALSE(other.RobotState().job_id.empty());
  ASSERT_EQ(other.OnAction(kAbort), ActionResult::kDone);
  EXPECT_TRUE(other.Idle());
  EXPECT_EQ(other.RobotState().job_id, "");
  EXPECT_TRUE(other.JobId().empty());
}

TEST(Undock, WhatChangedMeanwhileKeepsMowingFromStarting) {
  LogicConfig config = Tron();
  config.rain_mode = 1;
  TestCore core = Docked(kLawn, config);
  StartUndocking(core);
  ChargedOff(core);
  Out(core);
  HardwareSnapshot rain = Healthy(false);
  rain.rain = true;
  core.OnHardwareStatus(rain);
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_FALSE(core.Mowing());
  EXPECT_TRUE(core.Idle());
  const auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "UNDOCKED"));
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "RAIN");
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_TRUE(outcome->undocked);
  EXPECT_EQ(outcome->why.code, "RAIN");
}

namespace {

// A confirmed thing in the stop zone: id, kind, confirmed, in view, edge ahead of the nose (m), zone, x, y, radius, sigma.
ObstacleSample Holding(const char* kind, bool in_view, double ahead) {
  return {true, {{7, kind, true, in_view, ahead, 2, 0.0, 0.0, 0.1, 0.05}}};
}

}  // namespace

// A drive from the station is refused by a thing in the way out as a start of mowing is.
TEST(Undock, AThingOnTheWayOutRefusesADriveFromTheStation) {
  TestCore core = Docked();
  core.SetObstacleMode(2, 2);
  core.CheckDockBeforeDrive(2.0, 0.0);
  ASSERT_TRUE(core.TakeDockCheck());
  core.OnObstacleStatus(Holding("OBJECT", true, 0.4), 0.1);
  core.TakeEvents();
  EXPECT_EQ(core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "").code, "OBSTACLE");
  EXPECT_FALSE(core.Undocking());
  EXPECT_TRUE(Find(core.TakeEvents(), "DRIVE_REFUSED"));
}

// Undocking does not wait for obstacles (G45): a start goes past what is out of view, like continue, and only then.
TEST(Undock, AStartGoesPastAnAnimalOutOfViewOnlyAndCountsAnObjectOnTheWayOut) {
  TestCore core = Docked();
  core.SetObstacleMode(2, 2);
  core.OnObstacleStatus(Holding("ANIMAL", true, -0.3), 0);
  // The button stays: the user may let go what is out of view.
  EXPECT_TRUE(Enabled(core, "mowing.start"));
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kRejected);
  auto events = core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "OBSTACLE");
  EXPECT_EQ(refused->details["kind"], "ANIMAL");
  EXPECT_FALSE(core.TakeDockCheck());
  // Behind the mower out of view: the user lets it go with the start.
  core.OnObstacleStatus(Holding("ANIMAL", false, -0.3), 0.1);
  StartUndocking(core);
  EXPECT_TRUE(core.Undocking());
  // The Tron leaves forwards: an object on the way out refuses a start, then a check that passes.
  TestCore ahead = Docked();
  ahead.SetObstacleMode(2, 2);
  ahead.OnObstacleStatus(Holding("OBJECT", true, 0.4), 0);
  EXPECT_EQ(ahead.OnAction(kStart), ActionResult::kRejected);
  ahead.OnObstacleStatus(Holding("OBJECT", false, 0.4), 0.1);
  ASSERT_EQ(ahead.OnAction(kStart), ActionResult::kDone);
  ASSERT_TRUE(ahead.TakeDockCheck());
  // Seen again during the reference check: the start is refused there.
  ahead.OnObstacleStatus(Holding("OBJECT", true, 0.4), 0.2);
  ahead.TakeEvents();
  EXPECT_EQ(ahead.OnDockCheck(true, kStartX, kDock.y, 0.02f, "").code, "OBSTACLE");
  EXPECT_TRUE(ahead.Idle());
  ASSERT_TRUE(Find(ahead.TakeEvents(), "MOWING_REFUSED"));
  // Leaving backwards an object ahead holds no start; mowing holds for it after undocking.
  TestCore back = Docked(kLawn, Front());
  back.SetObstacleMode(2, 2);
  back.OnObstacleStatus(Holding("OBJECT", true, 0.4), 0);
  StartUndocking(back);
  EXPECT_TRUE(back.Undocking());
}

TEST(Undock, ADriveFromTheStationGoesOnAfterUndocking) {
  TestCore core = Docked();
  ASSERT_TRUE(core.DriveProblem().empty()) << core.DriveProblem().code;
  core.CheckDockBeforeDrive(2.0, 1.0);
  ASSERT_TRUE(core.TakeDockCheck());
  ASSERT_TRUE(core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "").empty());
  EXPECT_TRUE(core.UndockingForDrive());
  ChargedOff(core);
  Out(core);
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(core.Driving());
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0].type, "UNDOCKED");
  EXPECT_EQ(events[1].details["sub_state"], "DRIVING");
  EXPECT_EQ(events[2].type, "DRIVE");
  EXPECT_EQ(events[2].details["phase"], "start");
  EXPECT_DOUBLE_EQ(events[2].details["goal_x"].get<double>(), 2.0);
  EXPECT_DOUBLE_EQ(events[2].details["goal_y"].get<double>(), 1.0);
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_TRUE(outcome->undocked);
  EXPECT_TRUE(outcome->for_drive);
  EXPECT_TRUE(outcome->why.empty());
}

TEST(Undock, AbortWhileChargingOffEndsAtOnce) {
  TestCore core = Docked();
  StartUndocking(core);
  core.TakeChargeOff();
  core.TakeEvents();
  ASSERT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  EXPECT_TRUE(core.Idle());
  EXPECT_TRUE(core.TakeChargeOn());
  const auto events = core.TakeEvents();
  EXPECT_FALSE(Find(events, "UNDOCKING_FAILED"));
  ASSERT_TRUE(Find(events, "STATE"));
  EXPECT_EQ(Find(events, "STATE")->details["state"], "IDLE");
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_FALSE(outcome->undocked);
  EXPECT_EQ(outcome->why.message, "Aborted by the app");
  // A late answer of the driver changes nothing.
  core.OnChargeOff(true, "charging off");
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_TRUE(core.Idle());
  EXPECT_EQ(core.OnAction(kAbort), ActionResult::kRejected);
}

TEST(Undock, AbortOnTheWayStopsTheFollowerFirst) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.TakeStopRequest();
  core.TakeEvents();
  ASSERT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_TRUE(core.TakeStopRequest());
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel);
  EXPECT_EQ(cancel->code, "STOPPED");
  // Undocking until the follower stopped.
  EXPECT_TRUE(core.Undocking());
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Aborted by the app (canceled)"));
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
  EXPECT_TRUE(core.TakeChargeOn());
}

TEST(Undock, TheCourseProbeStopsAMowerLeavingAskew) {
  TestCore core = Docked();
  // Fixes before undocking do not count.
  core.OnGnssFix(5.0, 5.0);
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  // The GNSS antenna 0.1 m ahead of base_link: its first fix is where the way is measured from.
  const double ax = kStartX + 0.1;
  core.OnGnssFix(ax, 0.0);
  // 20 deg off, but only 0.2 m out: not judged yet.
  core.OnGnssFix(ax + 0.2 * std::cos(Rad(20)), 0.2 * std::sin(Rad(20)));
  // 8 deg off at 0.4 m: within the limit.
  core.OnGnssFix(ax + 0.4 * std::cos(Rad(8)), 0.4 * std::sin(Rad(8)));
  // The fused pose does not count, it starts from the heading of the station.
  core.OnPose(PoseAt(kStartX + 0.35 * std::cos(Rad(-30)), 0.35 * std::sin(Rad(-30))));
  EXPECT_TRUE(core.FollowerActive());
  EXPECT_FALSE(core.TakeDriveCancel());
  // 15 deg to the other side at 0.35 m: stop.
  core.OnGnssFix(ax + 0.35 * std::cos(Rad(-15)), 0.35 * std::sin(Rad(-15)));
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_TRUE(core.TakeDriveCancel());
  EXPECT_TRUE(core.TakeStopRequest());
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_EQ(failed->details["severity"], "error");
  EXPECT_EQ(failed->details["resume"], "user");
  EXPECT_NE(failed->details["message"].get<std::string>().find("15 deg off the line of the docking station"),
            std::string::npos)
      << failed->details["message"];
  EXPECT_TRUE(core.Idle());
  EXPECT_TRUE(core.TakeChargeOn());
}

// The user 03.12.: off the contacts after the course stopped the way out (Tron 1, a jump of the antenna), the mower
// leaves once more from where it stands with the course measured anew; stopped again it fails as before.
TEST(Undock, AfterTheCourseStopTheMowerLeavesOnceMore) {
  for (const bool jump : {true, false}) {
    SCOPED_TRACE(jump);
    TestCore core = Docked();
    StartUndocking(core);
    ChargedOff(core);
    core.TakeEvents();
    core.TakeNotices();
    const double ax = kStartX + 0.1;
    core.OnGnssFix(ax, 0.0);
    core.OnGnssFix(ax + 0.35 * std::cos(Rad(26)), 0.35 * std::sin(Rad(26)));
    EXPECT_TRUE(core.TakeDriveCancel());
    core.OnHardwareStatus(Healthy(false));
    core.OnPose(PoseAt(kStartX + 0.35, kDock.y));
    core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
    EXPECT_TRUE(core.Undocking());
    EXPECT_FALSE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
    const auto notices = core.TakeNotices();
    EXPECT_TRUE(std::any_of(notices.begin(), notices.end(), [](const std::string& n) {
      return n.find("26 deg off the line of the docking station") != std::string::npos &&
             n.find("; leaving once more from where the mower stands") != std::string::npos;
    }));
    const auto path = core.TakeUndockPath();
    ASSERT_TRUE(path);
    EXPECT_NEAR(path->poses.front().x, kStartX + 0.35, 1e-9);
    // The course from the first fix of the new way.
    const double bx = kStartX + 0.45;
    core.OnGnssFix(bx, 0.0);
    if (jump) {
      core.OnGnssFix(bx + 0.4, 0.0);
      core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
      EXPECT_TRUE(core.Mowing());
      continue;
    }
    core.OnGnssFix(bx + 0.35 * std::cos(Rad(15)), 0.35 * std::sin(Rad(15)));
    EXPECT_TRUE(core.TakeDriveCancel());
    core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
    EXPECT_TRUE(core.Idle());
    EXPECT_TRUE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
  }
}

// A stop of the user while the course stop runs ends undocking: no second way out after it.
TEST(Undock, AStopDuringTheCourseStopEndsWithoutASecondWayOut) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  const double ax = kStartX + 0.1;
  core.OnGnssFix(ax, 0.0);
  core.OnGnssFix(ax + 0.35 * std::cos(Rad(26)), 0.35 * std::sin(Rad(26)));
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(kStartX + 0.35, kDock.y));
  core.TakeEvents();
  EXPECT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_FALSE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
}

// The second way out is checked like the first: one that ends on an obstacle fails instead of driving.
TEST(Undock, ASecondWayOutThatEndsOnAnObstacleFails) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  const double ax = kStartX + 0.1;
  core.OnGnssFix(ax, 0.0);
  core.OnGnssFix(ax + 0.35 * std::cos(Rad(26)), 0.35 * std::sin(Rad(26)));
  EXPECT_TRUE(core.TakeDriveCancel());
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(kStartX + 0.35, kDock.y));
  const Ring obstacle{{0.0, -0.5}, {0.8, -0.5}, {0.8, 0.5}, {0.0, 0.5}};
  core.OnDrivableAreas({kLawn}, {obstacle});
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeUndockPath());
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  const std::string message = failed->details["message"];
  EXPECT_NE(message.find("leaving once more"), std::string::npos) << message;
}

// Sim test_undock, 03.12.: by the second way out the heading was aligned to the course and the follower refused the
// straight path. The failure still tells of the course.
TEST(Undock, ASecondWayOutThatDoesNotStartTellsOfTheCourse) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  const double ax = kStartX + 0.1;
  core.OnGnssFix(ax, 0.0);
  core.OnGnssFix(ax + 0.35 * std::cos(Rad(15)), 0.35 * std::sin(Rad(15)));
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(kStartX + 0.35, kDock.y));
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "canceled"));
  ASSERT_TRUE(core.TakeUndockPath());
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kFailed, Reason("INVALID", "the mower faces 15 deg off the start of the path"));
  EXPECT_TRUE(core.Idle());
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  const std::string message = failed->details["message"];
  EXPECT_NE(message.find("drove 15 deg off the line of the docking station"), std::string::npos) << message;
  EXPECT_NE(message.find("leaving once more: the mower faces 15 deg off the start"), std::string::npos) << message;
}

TEST(Undock, StandingInTheHollowFails) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kFailed,
                     Reason("TIMEOUT", "the mower does not move: 0.00 m in 2.0 s while driven at 0.15 m/s, stuck?"));
  EXPECT_TRUE(core.Idle());
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_NE(failed->details["message"].get<std::string>().find("does not move"), std::string::npos);
  // On the contacts still: charging goes on.
  EXPECT_TRUE(core.TakeChargeOn());
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_FALSE(outcome->undocked);
  EXPECT_EQ(outcome->why.code, "path_failed");
  // The next start checks again.
  EXPECT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  EXPECT_TRUE(core.DockCheckPending());
}

TEST(Undock, ABadPositionIsNoGps) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kGps, Reason("POSITION_ACCURACY", "position accuracy 0.15 m worse than 0.10 m"));
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "no_gps");

  TestCore lost = Docked();
  StartUndocking(lost);
  ChargedOff(lost);
  lost.TakeEvents();
  lost.OnPoseTimeout();
  EXPECT_FALSE(lost.FollowerActive());
  ASSERT_TRUE(lost.TakeDriveCancel());
  lost.OnUndockEnded(LegEnd::kCanceled, Reason("POSE_LOST", "canceled"));
  const auto lost_events = lost.TakeEvents();
  ASSERT_TRUE(Find(lost_events, "UNDOCKING_FAILED"));
  EXPECT_EQ(Find(lost_events, "UNDOCKING_FAILED")->details["reason"], "no_gps");
}

TEST(Undock, AnEmergencyStopsWithoutUndockingFailed) {
  HardwareSnapshot stop = Healthy(true);
  stop.emergency = true;
  stop.emergency_reason = kEmergencyLatch | kEmergencyStop;

  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  core.OnHardwareStatus(stop);
  EXPECT_FALSE(core.FollowerActive());
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel);
  EXPECT_EQ(cancel->code, "EMERGENCY");
  core.OnUndockEnded(LegEnd::kCanceled, Reason("EMERGENCY", "canceled"));
  EXPECT_TRUE(core.Idle());
  auto events = core.TakeEvents();
  EXPECT_TRUE(Find(events, "EMERGENCY"));
  EXPECT_FALSE(Find(events, "UNDOCKING_FAILED"));

  // While charging goes off nothing moves yet: it ends at once.
  TestCore early = Docked();
  StartUndocking(early);
  early.OnHardwareStatus(stop);
  EXPECT_TRUE(early.Idle());
  EXPECT_TRUE(early.TakeChargeOn());
  EXPECT_FALSE(Find(early.TakeEvents(), "UNDOCKING_FAILED"));
}

TEST(Undock, ChargingThatDoesNotGoOffKeepsTheMowerOnTheStation) {
  TestCore core = Docked();
  StartUndocking(core);
  ASSERT_TRUE(core.TakeChargeOff());
  core.TakeEvents();
  core.OnChargeOff(false, "no answer from hw/charge");
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeUndockPath());
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_NE(failed->details["message"].get<std::string>().find("charging could not be switched off"),
            std::string::npos);
  EXPECT_TRUE(core.TakeChargeOn());
}

TEST(Undock, AStationOutsideOfTheAreasIsUnreachable) {
  TestCore core = Docked(kFarLawn);
  const Reason why = core.StartProblem();
  EXPECT_EQ(why.code, "DOCK_UNREACHABLE");
  EXPECT_DOUBLE_EQ(why.fields["distance"].get<double>(), 0.8);
  EXPECT_FALSE(Enabled(core, "mowing.start"));
  EXPECT_EQ(core.DriveProblem().code, "DOCK_UNREACHABLE");
  EXPECT_EQ(core.OnAction(kStart), ActionResult::kRejected);
  EXPECT_FALSE(core.DockCheckPending());
  const auto events = core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "DOCK_UNREACHABLE");
  EXPECT_EQ(refused->details["severity"], "warning");
  EXPECT_EQ(refused->details["resume"], "user");
  // A longer way out (params.set) reaches the lawn, an obstacle over every end from 1.2 m down to 0.8 m does not.
  core.SetUndockDistance(1.2);
  EXPECT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
  const Ring obstacle{{-0.1, -0.2}, {0.3, -0.2}, {0.3, 0.2}, {-0.1, 0.2}};
  core.OnDrivableAreas({kFarLawn}, {obstacle});
  EXPECT_EQ(core.StartProblem().code, "DOCK_UNREACHABLE");
  // Off the station it does not matter.
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(1.0, 0.0));
  EXPECT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
}

TEST(Undock, CheckedAgainFromWhereTheMowerStands) {
  // The recorded station reaches the lawn by 1 cm, the mower stands 5 cm behind it.
  const Ring edge{{-0.21, -2.0}, {4.0, -2.0}, {4.0, 2.0}, {-0.21, 2.0}};
  TestCore core = Docked(edge);
  ASSERT_TRUE(core.StartProblem().empty()) << core.StartProblem().code;
  ASSERT_EQ(core.OnAction(kStart), ActionResult::kDone);
  ASSERT_TRUE(core.TakeDockCheck());
  core.TakeEvents();
  EXPECT_EQ(core.OnDockCheck(true, kDock.x - 0.05, kDock.y, 0.02f, "").code, "DOCK_UNREACHABLE");
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeChargeOff());
  const auto events = core.TakeEvents();
  const Event* refused = Find(events, "MOWING_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "DOCK_UNREACHABLE");
}

TEST(Undock, HardwareThatChargesByItselfLeavesWithoutChargingOff) {
  TestCore core = Docked();
  core.OnCapabilities(true, false);
  StartUndocking(core);
  EXPECT_TRUE(core.Undocking());
  EXPECT_FALSE(core.TakeChargeOff());
  const auto path = core.TakeUndockPath();
  ASSERT_TRUE(path);
  EXPECT_EQ(path->poses.size(), 9u);
  EXPECT_TRUE(core.FollowerActive());
  // A late answer of a driver changes nothing.
  core.OnChargeOff(false, "charging is controlled by the board");
  EXPECT_TRUE(core.Undocking());
  core.TakeStopRequest();
  ASSERT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Aborted by the app (canceled)"));
  EXPECT_TRUE(core.Idle());
  // Nothing to allow again either.
  EXPECT_FALSE(core.TakeChargeOn());
}

TEST(Undock, ADriverThatCanStopChargingIsWaitedFor) {
  TestCore core = Docked();
  core.OnCapabilities(true, false);
  core.OnCapabilities(true, true);
  StartUndocking(core);
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_TRUE(core.TakeChargeOff());
  core.OnChargeOff(false, "no answer from hw/charge");
  EXPECT_TRUE(core.Idle());
  EXPECT_TRUE(core.TakeChargeOn());
}

// The platform loses its safety measurement while undocking: the way ends with UNDOCKING_FAILED NO_SAFETY_MEASUREMENT,
// not NOT_ALLOWED, which only the follower uses for outside of the areas.
TEST(Undock, WithoutTheSafetyMeasurementTheWayStops) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.TakeEvents();
  core.OnCapabilities(false);
  EXPECT_EQ(core.TakeDriveCancel().value_or(Reason()).code, "NO_SAFETY_MEASUREMENT");
  EXPECT_TRUE(core.TakeStopRequest());
  core.OnUndockEnded(LegEnd::kCanceled, Reason("NO_SAFETY_MEASUREMENT", "canceled"));
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "NO_SAFETY_MEASUREMENT");
  EXPECT_EQ(failed->details["severity"], "error");
  EXPECT_EQ(failed->details["resume"], "user");
  EXPECT_TRUE(core.Idle());
}

TEST(Undock, AStartRefusedDuringTheCheckKeepsTheListOfTheFirst) {
  TestCore core = Docked();
  core.OnMowMap({{"lawn", "Lawn", true}, {"rose", "Rose", true}}, Reason());
  const json rose = {{"tasks", json::array({json::object({{"area_id", "rose"}})})}};
  ASSERT_TRUE(core.Command("mowing.start", rose).accepted);
  ASSERT_TRUE(core.TakeDockCheck());
  EXPECT_FALSE(core.Command("mowing.start", json::object()).accepted);
  const Reason why = core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "");
  ASSERT_TRUE(why.empty()) << why.code << ": " << why.message;
  ChargedOff(core);
  Out(core);
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  ASSERT_TRUE(core.Mowing());
  const JobStep step = core.NextJobStep(0);
  ASSERT_EQ(step.kind, JobStep::Kind::kPlan);
  EXPECT_EQ(step.area_id, "rose");
}

// A stop without a failure is told as stopped; a failure tells by UNDOCKING_FAILED alone.
TEST(Undock, OnlyAStopWithoutFailureIsToldAsStopped) {
  const auto stopped = [](TestCore& core) {
    int lines = 0;
    for (const auto& line : core.TakeNotices()) lines += line.rfind("Undocking stopped: ", 0) == 0 ? 1 : 0;
    return lines;
  };
  TestCore aborted = Docked();
  StartUndocking(aborted);
  aborted.TakeNotices();
  ASSERT_EQ(aborted.OnAction(kAbort), ActionResult::kDone);
  EXPECT_EQ(stopped(aborted), 1);

  TestCore failed = Docked();
  StartUndocking(failed);
  ASSERT_TRUE(failed.TakeChargeOff());
  failed.TakeNotices();
  failed.OnChargeOff(false, "no answer from hw/charge");
  ASSERT_TRUE(failed.Idle());
  EXPECT_EQ(stopped(failed), 0);
}

// A way out the node has not taken yet goes away with the undocking.
TEST(Undock, AnAbortDropsAWayOutNotTakenYet) {
  TestCore core = Docked();
  StartUndocking(core);
  ASSERT_TRUE(core.TakeChargeOff());
  core.OnChargeOff(true, "charging off");
  ASSERT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(core.TakeUndockPath());
  EXPECT_TRUE(core.TakeChargeOn());
}

// UNDOCKED is a line of the log as well.
TEST(Undock, UndockedIsToldInTheLog) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  Out(core);
  core.TakeNotices();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  const auto notices = core.TakeNotices();
  EXPECT_NE(std::find(notices.begin(), notices.end(), "Undocked"), notices.end());
}

// The contact sensor of the Tron drops seconds after the mower left (04.12.): the end of the way waits for it.
namespace {

HardwareSnapshot ContactAt(bool contact, double time_s) {
  HardwareSnapshot hw = Healthy(contact);
  hw.time_s = time_s;
  return hw;
}

bool AnyReason(const std::vector<Event>& events, const std::string& code) {
  return std::any_of(events.begin(), events.end(),
                     [&](const Event& e) { return e.details.value("reason", std::string()) == code; });
}

}  // namespace

TEST(Undock, TheEndOfTheWayWaitsForTheContactToEnd) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.OnHardwareStatus(ContactAt(true, 10.0));
  core.OnPose(PoseAt(kStartX + 0.75, kDock.y));
  core.TakeEvents();
  core.TakeNotices();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(core.Undocking());
  EXPECT_FALSE(core.FollowerActive());
  EXPECT_FALSE(core.TakeUndockOutcome());
  const auto notices = core.TakeNotices();
  EXPECT_NE(std::find(notices.begin(), notices.end(),
                      "Undocking: the way out is done, waiting for the contact with the docking station to end"),
            notices.end());
  core.OnHardwareStatus(ContactAt(true, 14.0));
  EXPECT_TRUE(core.Undocking());
  core.OnHardwareStatus(ContactAt(false, 14.6));
  EXPECT_TRUE(core.Mowing());
  const auto events = core.TakeEvents();
  EXPECT_TRUE(Find(events, "UNDOCKED"));
  EXPECT_FALSE(AnyReason(events, "DOCK_CONTACT"));
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_TRUE(outcome->undocked);
}

TEST(Undock, AContactThatStaysFailsUndocking) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.OnHardwareStatus(ContactAt(true, 10.0));
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  core.OnHardwareStatus(ContactAt(true, 15.0));
  EXPECT_TRUE(core.Undocking());
  core.OnHardwareStatus(ContactAt(true, 15.2));
  EXPECT_TRUE(core.Idle());
  const auto events = core.TakeEvents();
  const Event* failed = Find(events, "UNDOCKING_FAILED");
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->details["reason"], "path_failed");
  EXPECT_FALSE(Find(events, "UNDOCKED"));
  EXPECT_TRUE(core.TakeChargeOn());
  // The status without telemetry is no end of the contact either.
  TestCore lost = Docked();
  StartUndocking(lost);
  ChargedOff(lost);
  lost.OnHardwareStatus(ContactAt(true, 10.0));
  lost.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  HardwareSnapshot quiet = ContactAt(false, 11.0);
  quiet.telemetry_ok = false;
  lost.OnHardwareStatus(quiet);
  EXPECT_FALSE(lost.Mowing());
}

TEST(Undock, AnAbortWhileWaitingForTheContactEndsAtOnce) {
  TestCore core = Docked();
  StartUndocking(core);
  ChargedOff(core);
  core.OnHardwareStatus(ContactAt(true, 10.0));
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  core.TakeEvents();
  ASSERT_EQ(core.OnAction(kAbort), ActionResult::kDone);
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
  EXPECT_TRUE(core.TakeChargeOn());
}

// What changed during the way out refuses the drive after UNDOCKED, with DRIVE_REFUSED.
TEST(Undock, WhatChangedMeanwhileRefusesTheDrive) {
  TestCore core = Docked();
  core.CheckDockBeforeDrive(2.0, 1.0);
  ASSERT_TRUE(core.TakeDockCheck());
  ASSERT_TRUE(core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "").empty());
  ChargedOff(core);
  core.OnHardwareStatus(Healthy(false));
  core.OnPose(PoseAt(kStartX + 0.75, kDock.y, 0.5f));
  core.TakeEvents();
  core.OnUndockEnded(LegEnd::kDone, Reason("DONE", "done"));
  EXPECT_TRUE(core.Idle());
  const auto events = core.TakeEvents();
  ASSERT_TRUE(Find(events, "UNDOCKED"));
  const Event* refused = Find(events, "DRIVE_REFUSED");
  ASSERT_TRUE(refused);
  EXPECT_EQ(refused->details["reason"], "POSITION_ACCURACY");
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_TRUE(outcome->undocked);
  EXPECT_TRUE(outcome->for_drive);
  EXPECT_EQ(outcome->why.code, "POSITION_ACCURACY");
}

// logic/stop_drive while the mower leaves the station for a drive: stopped with its reason, without UNDOCKING_FAILED.
TEST(Undock, StopDriveWhileLeavingForADriveEndsWithoutFailure) {
  TestCore core = Docked();
  core.CheckDockBeforeDrive(2.0, 1.0);
  ASSERT_TRUE(core.TakeDockCheck());
  ASSERT_TRUE(core.OnDockCheck(true, kStartX, kDock.y, 0.02f, "").empty());
  ChargedOff(core);
  core.TakeStopRequest();
  core.TakeEvents();
  core.AbortUndocking(Reason("STOPPED", "Stopped by logic/stop_drive"));
  EXPECT_TRUE(core.TakeStopRequest());
  const auto cancel = core.TakeDriveCancel();
  ASSERT_TRUE(cancel);
  EXPECT_EQ(cancel->code, "STOPPED");
  EXPECT_TRUE(core.Undocking());
  core.OnUndockEnded(LegEnd::kCanceled, Reason("STOPPED", "Stopped by logic/stop_drive (canceled)"));
  EXPECT_TRUE(core.Idle());
  EXPECT_FALSE(Find(core.TakeEvents(), "UNDOCKING_FAILED"));
  EXPECT_TRUE(core.TakeChargeOn());
  const auto outcome = core.TakeUndockOutcome();
  ASSERT_TRUE(outcome);
  EXPECT_FALSE(outcome->undocked);
  EXPECT_TRUE(outcome->for_drive);
  EXPECT_EQ(outcome->why.message, "Stopped by logic/stop_drive");
}
