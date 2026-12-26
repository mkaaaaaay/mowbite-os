#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "logic_test_core.h"
#include "mowbite_logic/logic_core.h"

using namespace mowbite_logic;

namespace {

HardwareSnapshot Healthy(bool contact = false) {
  HardwareSnapshot hw;
  hw.telemetry_ok = true;
  hw.battery_ok = true;
  hw.battery_voltage = 24.5f;
  hw.battery_percentage = 80;
  hw.dock_contact = contact;
  hw.dock_contact_raw = contact;
  return hw;
}

HardwareSnapshot InEmergency() {
  HardwareSnapshot hw = Healthy();
  hw.emergency = true;
  hw.emergency_reason = kEmergencyLatch | kEmergencyStop;
  return hw;
}

LogicConfig Tron(bool manual = true) {
  LogicConfig config;
  config.dock_contact_x = -0.10;
  config.mow_with_blade = true;
  config.manual_mowing = manual;
  return config;
}

void Settle(TestCore& core) {
  core.TakeEvents();
  core.TakeNotices();
  core.TakeActionsChanged();
  core.TakeStopRequest();
}

TestCore Idle(bool manual = true) {
  TestCore core{Tron(manual)};
  core.OnMapStatus(MapDatum::kMatch, "");
  core.OnHardwareStatus(Healthy());
  core.OnCapabilities(true);
  core.OnBladeAllowed(true);
  core.OnTick(0);
  core.TickManual(0);
  Settle(core);
  return core;
}

CommandOutcome Send(TestCore& core, const std::string& name, json params = json::object()) {
  params["client"] = "app";
  return core.Command(name, params);
}

TestCore Manual() {
  TestCore core = Idle();
  EXPECT_TRUE(Send(core, "manual_mowing.start").accepted);
  Settle(core);
  return core;
}

// In MANUAL_MOWING with the blade on: the token of blade_on.
std::string BladeOn(TestCore& core, double now_s = 0) {
  core.TickManual(now_s);
  const CommandOutcome out = Send(core, "manual_mowing.blade_on");
  EXPECT_TRUE(out.accepted) << out.why.code << " " << out.why.message;
  core.TickManual(now_s);
  Settle(core);
  return out.result.value("token", "");
}

// The reason of the one MANUAL_BLADE_OFF among the events, empty without one.
std::string OffReason(TestCore& core) {
  std::string reason;
  int count = 0;
  for (const auto& event : core.TakeEvents()) {
    if (event.type != "MANUAL_BLADE_OFF") continue;
    reason = event.details.value("reason", "");
    count++;
  }
  EXPECT_LE(count, 1);
  return reason;
}

}  // namespace

TEST(LogicManual, StartsOnlyWhereThePlatformOffersIt) {
  TestCore none = Idle(false);
  const CommandOutcome refused = Send(none, "manual_mowing.start");
  EXPECT_FALSE(refused.accepted);
  EXPECT_EQ(refused.why.code, "NOT_OFFERED");
  EXPECT_EQ(none.RobotState().state, "IDLE");

  TestCore core = Idle();
  const CommandOutcome out = Send(core, "manual_mowing.start");
  ASSERT_TRUE(out.accepted) << out.why.code;
  EXPECT_EQ(out.result.value("state", ""), "MANUAL_MOWING");
  EXPECT_EQ(core.RobotState().state, "MANUAL_MOWING");
  EXPECT_EQ(core.RobotState().sub_state, "");
  bool state = false;
  for (const auto& event : core.TakeEvents()) state = state || event.type == "STATE";
  EXPECT_TRUE(state);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicManual, StartsNeitherInAnEmergencyNorUnderAHoldNorWhileBusy) {
  TestCore emergency = Idle();
  emergency.OnHardwareStatus(InEmergency());
  EXPECT_EQ(Send(emergency, "manual_mowing.start").why.code, "EMERGENCY");

  TestCore held = Idle();
  held.SetHold(4102444800);
  EXPECT_EQ(Send(held, "manual_mowing.start").why.code, "HOLD");

  TestCore manual = Manual();
  EXPECT_EQ(Send(manual, "manual_mowing.start").why.code, "ALREADY_THERE");
  EXPECT_EQ(Send(manual, "recording.start").why.code, "WRONG_STATE");
  EXPECT_EQ(Send(manual, "docking.start").why.code, "BUSY");
  EXPECT_EQ(manual.RobotState().state, "MANUAL_MOWING");
  EXPECT_FALSE(manual.HoldAllowed());
}

TEST(LogicManual, OnTheStationItStartsButTheBladeStaysOff) {
  TestCore core = Idle();
  core.OnHardwareStatus(Healthy(true));
  ASSERT_TRUE(Send(core, "manual_mowing.start").accepted);
  const CommandOutcome out = Send(core, "manual_mowing.blade_on");
  EXPECT_FALSE(out.accepted);
  EXPECT_EQ(out.why.code, "BLADE_NOT_ALLOWED");
  EXPECT_EQ(out.why.fields.value("cause", ""), "dock_contact");
  EXPECT_EQ(out.data.value("event", ""), "MANUAL_MOWING_REFUSED");
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicManual, TheBladeTurnsOnATokenWithItsDeadlines) {
  TestCore core = Manual();
  core.TickManual(10);
  const CommandOutcome out = Send(core, "manual_mowing.blade_on");
  ASSERT_TRUE(out.accepted) << out.why.code;
  EXPECT_EQ(out.result.value("token", "").size(), 32u);
  EXPECT_DOUBLE_EQ(out.result.value("lease_s", 0.0), 2.0);
  EXPECT_DOUBLE_EQ(out.result.value("idle_s", 0.0), 30.0);
  EXPECT_EQ(out.result.value("state", ""), "MANUAL_MOWING");
  EXPECT_TRUE(core.BladeWanted());
  bool on = false;
  for (const auto& event : core.TakeEvents()) on = on || event.type == "MANUAL_BLADE_ON";
  EXPECT_TRUE(on);
}

TEST(LogicManual, BladeOnOnlyInManualMowingAndOnlyOnce) {
  TestCore idle = Idle();
  EXPECT_EQ(Send(idle, "manual_mowing.blade_on").why.code, "NOT_MANUAL");
  EXPECT_EQ(Send(idle, "manual_mowing.alive", {{"token", "x"}}).why.code, "NOT_MANUAL");
  EXPECT_EQ(Send(idle, "manual_mowing.stop").why.code, "NOT_MANUAL");
  EXPECT_FALSE(idle.BladeWanted());

  TestCore core = Manual();
  const std::string token = BladeOn(core);
  // A second device does not take over the blade.
  const CommandOutcome second = Send(core, "manual_mowing.blade_on");
  EXPECT_EQ(second.why.code, "BLADE_HELD");
  EXPECT_TRUE(Send(core, "manual_mowing.alive", {{"token", token}}).accepted);
  EXPECT_EQ(Send(core, "manual_mowing.alive", {{"token", "other"}}).why.code, "BLADE_TOKEN_EXPIRED");
  EXPECT_TRUE(core.BladeWanted());
}

TEST(LogicManual, EveryGateKeepsTheBladeOff) {
  const auto cause = [](TestCore& core) {
    const CommandOutcome out = Send(core, "manual_mowing.blade_on");
    EXPECT_FALSE(out.accepted);
    EXPECT_FALSE(core.BladeWanted());
    return out.why.code + ":" + out.why.fields.value("cause", "");
  };
  TestCore unmeasured = Manual();
  unmeasured.OnCapabilities(false);
  EXPECT_EQ(cause(unmeasured), "BLADE_NOT_ALLOWED:safety_measurement");

  TestCore unreleased = Manual();
  unreleased.OnBladeAllowed(false);
  EXPECT_EQ(cause(unreleased), "BLADE_NOT_ALLOWED:not_released");

  LogicConfig config = Tron();
  config.mow_with_blade = false;
  TestCore without{config};
  without.OnHardwareStatus(Healthy());
  without.OnCapabilities(true);
  without.OnBladeAllowed(true);
  ASSERT_TRUE(Send(without, "manual_mowing.start").accepted);
  EXPECT_EQ(cause(without), "BLADE_NOT_ALLOWED:mow_with_blade");

  TestCore blind = Manual();
  blind.OnHardwareTimeout();
  // An emergency comes with missing telemetry.
  EXPECT_EQ(cause(blind), "EMERGENCY:");
  EXPECT_EQ(blind.RobotState().state, "MANUAL_MOWING");
}

TEST(LogicManual, NoSignOfTheAppForTwoSecondsEndsTheBladeForGood) {
  TestCore core = Manual();
  const std::string token = BladeOn(core, 100);
  core.OnTeleop(0.2, 0, 100.5);
  core.TickManual(101.5);
  ASSERT_TRUE(Send(core, "manual_mowing.alive", {{"token", token}}).accepted);
  core.TickManual(103.4);
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(OffReason(core), "");
  core.TickManual(103.6);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(OffReason(core), "ALIVE_TIMEOUT");
  // A late sign of life does not bring it back.
  EXPECT_EQ(Send(core, "manual_mowing.alive", {{"token", token}}).why.code, "BLADE_TOKEN_EXPIRED");
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "MANUAL_MOWING");
}

TEST(LogicManual, ThirtySecondsWithoutADriveCommandEndTheBlade) {
  TestCore core = Manual();
  const std::string token = BladeOn(core, 0);
  double t = 0;
  // Zeros keep nothing alive, a move does.
  for (; t < 29.5; t += 0.5) {
    core.OnTeleop(0, 0, t);
    core.TickManual(t);
    ASSERT_TRUE(Send(core, "manual_mowing.alive", {{"token", token}}).accepted);
  }
  core.OnTeleop(0, 0.3, t);
  for (; t < 59.5; t += 0.5) {
    core.TickManual(t);
    ASSERT_TRUE(Send(core, "manual_mowing.alive", {{"token", token}}).accepted) << t;
  }
  EXPECT_TRUE(core.BladeWanted());
  EXPECT_EQ(OffReason(core), "");
  core.TickManual(60.1);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(OffReason(core), "IDLE_TIMEOUT");
}

TEST(LogicManual, AnEmergencyEndsTheBladeAndItStaysOffAfterTheReset) {
  TestCore core = Manual();
  const std::string token = BladeOn(core);
  core.OnHardwareStatus(InEmergency());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(OffReason(core), "EMERGENCY");
  EXPECT_EQ(Send(core, "manual_mowing.blade_on").why.code, "EMERGENCY");
  core.OnHardwareStatus(Healthy());
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(Send(core, "manual_mowing.alive", {{"token", token}}).why.code, "BLADE_TOKEN_EXPIRED");
  EXPECT_EQ(core.RobotState().state, "MANUAL_MOWING");
}

TEST(LogicManual, StationTelemetryAndTheMeasurementEndTheBlade) {
  TestCore dock = Manual();
  BladeOn(dock);
  dock.OnHardwareStatus(Healthy(true));
  EXPECT_FALSE(dock.BladeWanted());
  EXPECT_EQ(OffReason(dock), "DOCK_CONTACT");

  TestCore lost = Manual();
  BladeOn(lost);
  lost.OnHardwareTimeout();
  EXPECT_FALSE(lost.BladeWanted());
  // Missing telemetry is an emergency first.
  EXPECT_EQ(OffReason(lost), "EMERGENCY");

  TestCore unmeasured = Manual();
  BladeOn(unmeasured);
  unmeasured.OnCapabilities(false);
  EXPECT_FALSE(unmeasured.BladeWanted());
  EXPECT_EQ(OffReason(unmeasured), "BLADE_NOT_ALLOWED");

  TestCore refused = Manual();
  BladeOn(refused);
  refused.OnBladeRefused("Blade motor fault", 0);
  EXPECT_FALSE(refused.BladeWanted());
  EXPECT_EQ(OffReason(refused), "REFUSED");
  EXPECT_EQ(refused.RobotState().state, "MANUAL_MOWING");
}

// The limits that send mowing home end the blade here, with the times mowing gives them.
TEST(LogicManual, BatteryAndTemperatureEndTheBladeAsInMowing) {
  LogicConfig config = Tron();
  config.battery_hot_temperature = 55;
  HardwareSnapshot empty = Healthy();
  empty.battery_voltage = 20.5f;
  HardwareSnapshot critical = Healthy();
  critical.battery_voltage = 19.0f;
  HardwareSnapshot hot = Healthy();
  hot.battery_temperature = 56;
  HardwareSnapshot motor = Healthy();
  motor.blade.ok = true;
  motor.blade.temperature = 71;
  HardwareSnapshot unreported = Healthy();
  unreported.battery_ok = false;
  const struct {
    HardwareSnapshot hw;
    double after;
    std::string off;
  } cases[] = {{empty, config.battery_low_window, "BATTERY_LOW"},
               {critical, config.battery_critical_time, "BATTERY_CRITICAL"},
               {hot, 1.0, "BATTERY_HOT"},
               {motor, 1.0, "MOTOR_HOT"},
               {unreported, config.battery_low_window, "BATTERY_LOW"}};
  for (const auto& one : cases) {
    TestCore core{config};
    core.OnMapStatus(MapDatum::kMatch, "");
    core.OnHardwareStatus(Healthy());
    core.OnCapabilities(true);
    core.OnBladeAllowed(true);
    core.OnTick(0);
    ASSERT_TRUE(Send(core, "manual_mowing.start").accepted);
    const std::string token = BladeOn(core, 0);
    core.OnHardwareStatus(one.hw);
    double off_at = 0;
    for (double t = 0.1; t < 60 && off_at == 0; t += 0.1) {
      core.OnTeleop(0.1, 0, t);
      Send(core, "manual_mowing.alive", {{"token", token}});
      core.TickManual(t);
      if (!core.BladeWanted()) off_at = t;
    }
    EXPECT_GE(off_at, one.after) << one.off;
    EXPECT_LT(off_at, one.after + 12) << one.off;
    EXPECT_EQ(OffReason(core), one.off);
    // Driving goes on, the blade not before the limit is behind.
    EXPECT_EQ(core.RobotState().state, "MANUAL_MOWING");
    EXPECT_EQ(Send(core, "manual_mowing.blade_on").why.code, one.off);
    // A warm motor is no reason, but one that was hot cools down first.
    HardwareSnapshot warm = Healthy();
    warm.blade.ok = true;
    warm.blade.temperature = 45;
    core.OnHardwareStatus(warm);
    core.TickManual(off_at + 1);
    const CommandOutcome again = Send(core, "manual_mowing.blade_on");
    EXPECT_EQ(again.accepted, one.off != "MOTOR_HOT") << one.off;
    if (again.accepted) continue;
    EXPECT_EQ(again.why.code, "MOTOR_HOT");
    warm.blade.temperature = 39;
    core.OnHardwareStatus(warm);
    core.TickManual(off_at + 2);
    EXPECT_TRUE(Send(core, "manual_mowing.blade_on").accepted);
  }
  // Rain is no matter of it, the one at the mower sees that.
  HardwareSnapshot rain = Healthy();
  rain.rain = true;
  TestCore wet = Manual();
  const std::string token = BladeOn(wet);
  wet.OnHardwareStatus(rain);
  for (double t = 0.1; t < 60; t += 0.1) {
    wet.OnTeleop(0.1, 0, t);
    Send(wet, "manual_mowing.alive", {{"token", token}});
    wet.TickManual(t);
  }
  EXPECT_TRUE(wet.BladeWanted());
}

// A motor that was too hot cools down first, whatever ended the blade and however often it begins anew.
TEST(LogicManual, AMotorThatWasTooHotCoolsDownFirst) {
  const LogicConfig config = Tron();
  HardwareSnapshot hot = Healthy();
  hot.blade.ok = true;
  hot.blade.temperature = 71;
  HardwareSnapshot both = hot;
  both.battery_voltage = 19.0f;
  for (const auto& hw : {hot, both}) {
    TestCore core{config};
    core.OnMapStatus(MapDatum::kMatch, "");
    core.OnHardwareStatus(Healthy());
    core.OnCapabilities(true);
    core.OnBladeAllowed(true);
    core.OnTick(0);
    ASSERT_TRUE(Send(core, "manual_mowing.start").accepted);
    BladeOn(core, 0);
    core.OnHardwareStatus(hw);
    for (double t = 0.1; t < 10; t += 0.1) core.TickManual(t);
    EXPECT_FALSE(core.BladeWanted());
    HardwareSnapshot warm = Healthy();
    warm.blade.ok = true;
    warm.blade.temperature = 69;
    core.OnHardwareStatus(warm);
    core.TickManual(10.5);
    ASSERT_TRUE(Send(core, "manual_mowing.stop").accepted);
    ASSERT_TRUE(Send(core, "manual_mowing.start").accepted);
    core.TickManual(11);
    EXPECT_EQ(Send(core, "manual_mowing.blade_on").why.code, "MOTOR_HOT");
    warm.blade.temperature = 39;
    core.OnHardwareStatus(warm);
    core.TickManual(12);
    EXPECT_TRUE(Send(core, "manual_mowing.blade_on").accepted);
  }
}

TEST(LogicManual, PauseAbortAndBladeOffTakeTheBladeBackAndDriveNothing) {
  for (const std::string name : {"mowing.pause", "mowing.abort", "manual_mowing.blade_off"}) {
    TestCore core = Manual();
    BladeOn(core);
    const CommandOutcome out = Send(core, name);
    EXPECT_TRUE(out.accepted) << name << " " << out.why.code;
    EXPECT_FALSE(core.BladeWanted()) << name;
    EXPECT_EQ(OffReason(core), name == "mowing.pause"   ? "PAUSE"
                               : name == "mowing.abort" ? "ABORT"
                                                        : "REQUESTED");
    EXPECT_EQ(core.RobotState().state, "MANUAL_MOWING") << name;
    EXPECT_FALSE(core.TakeStopRequest()) << name;
  }
  // blade_off in any state says whether the blade is still wanted for another reason.
  TestCore idle = Idle();
  const CommandOutcome out = Send(idle, "manual_mowing.blade_off");
  EXPECT_TRUE(out.accepted);
  EXPECT_FALSE(out.result.value("blade_wanted", true));
  EXPECT_EQ(OffReason(idle), "");
}

TEST(LogicManual, StopEndsTheBladeThenTheState) {
  TestCore core = Manual();
  BladeOn(core);
  ASSERT_TRUE(Send(core, "manual_mowing.stop").accepted);
  EXPECT_FALSE(core.BladeWanted());
  EXPECT_EQ(core.RobotState().state, "IDLE");
  EXPECT_TRUE(core.TakeStopRequest());
  std::vector<std::string> types;
  for (const auto& event : core.TakeEvents()) {
    types.push_back(event.type == "MANUAL_BLADE_OFF" ? event.details.value("reason", "") : event.type);
  }
  EXPECT_EQ(types, (std::vector<std::string>{"STOP", "STATE"}));
}

TEST(LogicManual, RemoteControlDrivesInManualMowingOnceArmed) {
  TestCore core = Idle();
  EXPECT_FALSE(core.OnTeleop(0.2, 0, 0.9));
  ASSERT_TRUE(Send(core, "manual_mowing.start").accepted);
  // A held joystick from before does not move the mower.
  EXPECT_FALSE(core.OnTeleop(0.2, 0, 1.0));
  EXPECT_TRUE(core.OnTeleop(0, 0, 1.1));
  const auto cmd = core.OnTeleop(0.4, 0.1, 1.2);
  ASSERT_TRUE(cmd);
  EXPECT_DOUBLE_EQ(cmd->first, 0.4);
  core.OnHardwareStatus(InEmergency());
  EXPECT_FALSE(core.OnTeleop(0.2, 0, 1.3));
}

TEST(LogicManual, ButtonsAndPauseOfHaTakeTheBladeBack) {
  TestCore core = Manual();
  EXPECT_EQ(core.ButtonCommand(Button::kStart, Press::kShort), "");
  EXPECT_EQ(core.ButtonCommand(Button::kHome, Press::kShort), "");
  const auto pause_enabled = [&core] {
    for (const auto& action : core.Actions()) {
      if (action.id == "mowing.pause") return action.enabled;
    }
    return false;
  };
  EXPECT_FALSE(pause_enabled());
  BladeOn(core);
  EXPECT_EQ(core.ButtonCommand(Button::kStart, Press::kShort), "mowing.pause");
  EXPECT_EQ(core.ButtonCommand(Button::kPower, Press::kHeld), "mowing.pause");
  EXPECT_EQ(core.ButtonCommand(Button::kHome, Press::kShort), "");
  EXPECT_EQ(core.ButtonCommand(Button::kStart, Press::kHeld), "");
  EXPECT_TRUE(pause_enabled());
  EXPECT_EQ(core.OnAction("mowing.pause"), ActionResult::kDone);
  EXPECT_FALSE(core.BladeWanted());
}

TEST(LogicManual, RobotStateTellsWhetherTheBladeMayTurn) {
  TestCore core = Idle();
  EXPECT_FALSE(core.RobotState().blade_running);
  HardwareSnapshot turning = Healthy();
  turning.blade_may_turn = true;
  core.OnHardwareStatus(turning);
  EXPECT_TRUE(core.RobotState().blade_running);
  core.OnHardwareTimeout();
  EXPECT_TRUE(core.RobotState().blade_running);
}
