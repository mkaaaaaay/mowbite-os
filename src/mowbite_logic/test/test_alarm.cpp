#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "logic_test_core.h"
#include "mowbite_logic/alarm_part.h"
#include "mowbite_logic/logic_core.h"

using namespace mowbite_logic;

namespace {

const DockPose kDock{-1.0, 2.0, M_PI / 2};
const Ring kLawn{{-3.0, -3.0}, {3.0, -3.0}, {3.0, 1.9}, {-3.0, 1.9}};

HardwareSnapshot Hw(bool contact, int emergency_reason = 0) {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  hw.dock_contact = contact;
  hw.emergency = emergency_reason != 0;
  hw.emergency_reason = emergency_reason;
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

TestCore Docked() {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  TestCore core{config};
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnHardwareStatus(Hw(true));
  core.OnCapabilities(true);
  core.OnPose(PoseAt(kDock.x, kDock.y));
  core.OnMowMap({{"front", "Front", true}}, Reason());
  core.OnMapDock(kDock);
  core.OnDrivableAreas({kLawn}, {});
  core.TakeEvents();
  core.TakeNotices();
  return core;
}

// Ticks every 0.1 s from from to to (monotonic s).
void TickUntil(TestCore& core, double from, double to) {
  for (double t = from; t <= to + 1e-9; t += 0.1) core.OnTick(t);
}

std::vector<Event> Alarms(TestCore& core) {
  std::vector<Event> out;
  for (auto& event : core.TakeEvents()) {
    if (event.type == "ALARM") out.push_back(event);
  }
  return out;
}

// A minute on the contacts, so the watch is armed.
TestCore Armed() {
  TestCore core = Docked();
  TickUntil(core, 0.0, AlarmPart::kDockedS);
  EXPECT_TRUE(Alarms(core).empty());
  return core;
}

// Carried off the contacts: no contact and base_link 1.5 m from where it stood docked.
void CarriedOff(TestCore& core) {
  core.OnHardwareStatus(Hw(false));
  core.OnPose(PoseAt(kDock.x + 1.5, kDock.y));
}

TEST(Alarm, OffTheContactsAfterAMinuteIsMoved) {
  TestCore core = Armed();
  CarriedOff(core);
  TickUntil(core, 60.1, 64.9);
  EXPECT_TRUE(Alarms(core).empty());
  TickUntil(core, 65.0, 65.2);
  const auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["state"], "moved");
  EXPECT_EQ(alarms[0].details["reason"], "LEFT_DOCK");
  EXPECT_TRUE(alarms[0].details["since"].is_null());
  EXPECT_EQ(core.Alarm().state(), AlarmState::kMoved);
  EXPECT_EQ(core.Alarm().Why()["reason"], "LEFT_DOCK");
  EXPECT_DOUBLE_EQ(core.Alarm().Why()["limit"].get<double>(), AlarmPart::kLeftDockM);
}

TEST(Alarm, NoContactWithoutMovingIsNoAlarm) {
  // The station without power: the contact goes, the mower stands where it docked.
  TestCore core = Armed();
  core.OnHardwareStatus(Hw(false));
  TickUntil(core, 60.1, 120.0);
  EXPECT_TRUE(Alarms(core).empty());
  // Without a good position nothing either.
  core.OnPose(PoseAt(kDock.x + 3.0, kDock.y, 8.0f));
  TickUntil(core, 120.1, 125.0);
  EXPECT_TRUE(Alarms(core).empty());
}

TEST(Alarm, SinceIsTheWallClockWhenItIsSafe) {
  TestCore core = Armed();
  core.OnClock(true, "", 1.0e9);
  CarriedOff(core);
  TickUntil(core, 60.1, 65.2);
  const auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["since"], static_cast<int64_t>(1.0e9 + 65.0));
}

TEST(Alarm, ContactBackWithinTheWaitIsNothing) {
  TestCore core = Armed();
  CarriedOff(core);
  TickUntil(core, 60.1, 63.0);
  core.OnHardwareStatus(Hw(true));
  TickUntil(core, 63.1, 64.0);
  core.OnHardwareStatus(Hw(false));
  TickUntil(core, 64.1, 68.0);
  EXPECT_TRUE(Alarms(core).empty());
}

TEST(Alarm, LiftedOnTheDockIsMovedAtOnce) {
  for (const int lift : {kEmergencyLift, kEmergencyLiftMultiple}) {
    TestCore core = Armed();
    core.OnHardwareStatus(Hw(true, lift));
    core.OnTick(60.1);
    const auto alarms = Alarms(core);
    ASSERT_EQ(alarms.size(), 1u) << lift;
    EXPECT_EQ(alarms[0].details["reason"], "LIFTED");
  }
}

// Off the station without RTK, as in a car: the localization lost it, the receiver still has a position.
TEST(Alarm, DrivenOffWithoutRtkIsTaken) {
  TestCore core = Armed();
  double t = 60.0;
  const auto run = [&core, &t](double distance, int seconds) {
    for (int i = 0; i < seconds; ++i) {
      t += 1;
      HardwareSnapshot hw = Hw(false, kEmergencyLift);
      hw.time_s = t;
      core.OnHardwareStatus(hw);
      core.OnRoughFix(kDock.x + distance, kDock.y, 3.0);
      core.OnTick(t);
    }
  };
  const double limit = AlarmPart::kTakenFromDock + 2 * 3.0;
  core.OnPose(PoseAt(kDock.x, kDock.y));
  run(200, 30);
  EXPECT_EQ(core.Alarm().state(), AlarmState::kMoved) << "RTK fixed knows better";
  core.OnPose(PoseAt(kDock.x, kDock.y, 999.0f));
  run(limit - 1, 60);
  EXPECT_EQ(core.Alarm().state(), AlarmState::kMoved);
  run(limit + 1, static_cast<int>(AlarmPart::kCarriedOutS));
  EXPECT_EQ(core.Alarm().state(), AlarmState::kMoved);
  run(limit + 1, 2);
  EXPECT_EQ(core.Alarm().state(), AlarmState::kTaken);
  EXPECT_EQ(core.Alarm().Why()["reason"], "FAR_FROM_DOCK");
  EXPECT_NEAR(core.Alarm().Why()["distance"].get<double>(), limit + 1, 1e-9);
  EXPECT_NEAR(core.Alarm().Why()["limit"].get<double>(), limit, 1e-9);
}

TEST(Alarm, LessThanAMinuteOnTheDockIsNothing) {
  TestCore core = Docked();
  TickUntil(core, 0.0, 50.0);
  core.OnHardwareStatus(Hw(true, kEmergencyLift));
  core.OnHardwareStatus(Hw(false, kEmergencyLift));
  TickUntil(core, 50.1, 60.0);
  EXPECT_TRUE(Alarms(core).empty());
}

TEST(Alarm, WithoutTelemetryNothing) {
  TestCore core = Armed();
  core.OnHardwareTimeout();
  TickUntil(core, 60.1, 70.0);
  EXPECT_TRUE(Alarms(core).empty());
}

TEST(Alarm, NotWatchedWhileTheMowerIsBusy) {
  TestCore core = Armed();
  ASSERT_EQ(core.OnAction("mowing.start"), ActionResult::kDone);
  ASSERT_TRUE(core.DockCheckPending());
  CarriedOff(core);
  TickUntil(core, 60.1, 70.0);
  EXPECT_TRUE(Alarms(core).empty());
}

TEST(Alarm, MovedFarFromTheStationIsTaken) {
  TestCore core = Armed();
  CarriedOff(core);
  TickUntil(core, 60.1, 65.2);
  ASSERT_EQ(Alarms(core).size(), 1u);
  // Too poor a position counts for nothing.
  core.OnPose(PoseAt(kDock.x + 40.0, kDock.y, 6.0f));
  TickUntil(core, 65.3, 66.0);
  EXPECT_TRUE(Alarms(core).empty());
  core.OnPose(PoseAt(kDock.x + 40.0, kDock.y, 0.5f));
  core.OnTick(66.1);
  const auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["state"], "taken");
  EXPECT_EQ(alarms[0].details["reason"], "FAR_FROM_DOCK");
  EXPECT_EQ(core.Alarm().state(), AlarmState::kTaken);
}

TEST(Alarm, MovedOutsideOfTheAreasIsTaken) {
  TestCore core = Armed();
  CarriedOff(core);
  TickUntil(core, 60.1, 65.2);
  ASSERT_EQ(Alarms(core).size(), 1u);
  core.OnPose(PoseAt(0.0, -4.9));
  TickUntil(core, 65.3, 66.0);
  EXPECT_TRUE(Alarms(core).empty());
  core.OnPose(PoseAt(0.0, -5.5));
  core.OnTick(66.1);
  const auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["reason"], "OUTSIDE_AREAS");
}

TEST(Alarm, ClearEndsItAndALatchedLiftDoesNotRaiseItAgain) {
  TestCore core = Armed();
  core.OnHardwareStatus(Hw(true, kEmergencyLift));
  core.OnTick(60.1);
  ASSERT_EQ(Alarms(core).size(), 1u);
  EXPECT_TRUE(core.ClearAlarm("app"));
  auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["state"], "none");
  EXPECT_EQ(alarms[0].details["reason"], "CLEARED");
  EXPECT_EQ(alarms[0].details["client"], "app");
  EXPECT_FALSE(core.ClearAlarm());
  TickUntil(core, 60.2, 130.0);
  EXPECT_TRUE(Alarms(core).empty());
  // Once the latch is gone it arms again after a minute.
  core.OnHardwareStatus(Hw(true));
  TickUntil(core, 130.1, 190.2);
  core.OnHardwareStatus(Hw(true, kEmergencyLift));
  core.OnTick(190.3);
  EXPECT_EQ(Alarms(core).size(), 1u);
}

TEST(Alarm, RestoredStaysAndTakesNoSecondStart) {
  TestCore core = Docked();
  core.RestoreAlarm(json{{"state", "moved"}, {"since", 1700000000}});
  EXPECT_EQ(core.Alarm().ToJson(), (json{{"state", "moved"}, {"since", 1700000000}}));
  EXPECT_TRUE(core.Alarm().Why()["reason"].is_null());
  core.OnPose(PoseAt(kDock.x, kDock.y - 31.0));
  core.OnTick(0.0);
  const auto alarms = Alarms(core);
  ASSERT_EQ(alarms.size(), 1u);
  EXPECT_EQ(alarms[0].details["state"], "taken");
  EXPECT_EQ(alarms[0].details["since"], 1700000000);
}

TEST(Alarm, ABadFileIsNoAlarm) {
  for (const json& saved : {json(), json{{"state", "stolen"}}, json{{"state", 3}}, json::array()}) {
    AlarmPart part;
    part.Restore(saved);
    EXPECT_EQ(part.state(), AlarmState::kNone);
    EXPECT_EQ(part.ToJson(), (json{{"state", "none"}, {"since", nullptr}}));
  }
}

TEST(Alarm, OutsideByIsTheWayToTheNearestRing) {
  EXPECT_FALSE(OutsideBy({}, 0, 0));
  EXPECT_DOUBLE_EQ(*OutsideBy({kLawn}, 0, 0), 0.0);
  EXPECT_NEAR(*OutsideBy({kLawn}, 0, -5.5), 2.5, 1e-9);
  EXPECT_NEAR(*OutsideBy({kLawn}, 6.0, 5.9), 5.0, 1e-9);
}

}  // namespace
