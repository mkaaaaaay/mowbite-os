// Going on with the open job after charging, rain or heat (ContinuePart, G99).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "logic_test_mower.h"
#include "mowbite_logic/rest_stops.h"
#include "mowbite_time/sun.h"

using namespace mowbite_logic;

namespace {

// Docked with an empty battery after a run by hand, waiting for the charge.
Mower Waiting(LogicConfig config = Mower::Config(1)) {
  Mower m(config);
  m.Mow();
  m.EmptyBattery();
  m.HomeAndDocked();
  EXPECT_EQ(m.For(), "charge");
  return m;
}

bool Enabled(const TestCore& core, const std::string& id) {
  for (const auto& action : core.Actions()) {
    if (action.id == id) return action.enabled;
  }
  return false;
}

}  // namespace

TEST(Continue, AfterChargingItGoesOnWithTheOpenJobUntilSunset) {
  Mower m;
  m.Mow();
  const std::string job = m.core.JobId();
  m.EmptyBattery();
  m.HomeAndDocked();
  ASSERT_TRUE(m.Has("DOCKING"));
  EXPECT_EQ(m.Of("DOCKING", "reason"), "BATTERY_LOW");
  EXPECT_EQ(m.Of("DOCKING", "resume"), "auto");
  m.Run(60 * kMinute);
  const auto waiting = m.core.RobotState().waiting;
  ASSERT_TRUE(waiting);
  EXPECT_EQ(waiting->what, "charge");
  EXPECT_FALSE(waiting->from);
  const auto set = mowbite_time::SunTimes(kLat, kLon, kMorning + 4 * 3600).set;
  ASSERT_TRUE(set);
  const double sunset = std::ceil(*set / 300) * 300;
  EXPECT_NEAR(static_cast<double>(waiting->until), sunset - 600, 1);
  // Full and the current gone.
  m.Charge();
  m.Run(12);
  const Event* start = m.Has("CONTINUE_START");
  ASSERT_TRUE(start);
  EXPECT_EQ(start->details["after"], "charge");
  EXPECT_EQ(start->details["seconds"], 10);
  EXPECT_FALSE(start->details.contains("source"));
  EXPECT_FALSE(m.Has("SCHEDULE_START"));
  m.Run(kAnnounceS);
  m.LeaveTheStation();
  EXPECT_FALSE(m.core.RobotState().waiting);
  EXPECT_EQ(m.core.JobId(), job);
  EXPECT_FALSE(m.Has("CONTINUE_CANCELED"));
  EXPECT_FALSE(m.Has("MOWING_REFUSED"));
  // Home at sunset, also with dock_at_sunset off, and not out again.
  m.core.SetSunsetSettings(false);
  while (m.core.Mowing() && m.t < 14 * 3600) m.Run(60);
  EXPECT_NEAR(m.t + kMorning, sunset, 70);
  EXPECT_EQ(m.Of("DOCKING", "reason"), "DARK");
  EXPECT_FALSE(m.core.RobotState().waiting);
}

TEST(Continue, ABatteryThatStaysHighCountsAsFullAfterTenMinutes) {
  Mower m = Waiting();
  m.hw.battery_percentage = 96;
  m.hw.battery_current = -1;
  m.Run(9 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  m.Run(2 * kMinute);
  EXPECT_TRUE(m.Has("CONTINUE_START"));
}

// A charger that stays off from 75 % on (NX60i): on the way up through that level with its current the battery is not
// full yet.
TEST(Continue, WhereTheChargerStaysOffEarlyTheEndOfTheCurrentCounts) {
  LogicConfig config = Mower::Config(1);
  config.charge.expected_below = 75;
  Mower m = Waiting(config);
  m.hw.battery_percentage = 80;
  m.hw.battery_current = -0.9f;
  m.Run(30 * kMinute);
  EXPECT_EQ(m.For(), "charge");
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  m.hw.battery_current = 0;
  m.Run(15);
  EXPECT_TRUE(m.Has("CONTINUE_START"));
}

TEST(Continue, AfterRainTheLawnHasToBeDryForItsTime) {
  Mower m;
  m.Mow();
  m.hw.rain = true;
  m.HomeAndDocked();
  EXPECT_EQ(m.Of("DOCKING", "reason"), "RAIN");
  EXPECT_EQ(m.Of("DOCKING", "resume"), "auto");
  m.Charge();
  m.Run(60 * kMinute);
  EXPECT_EQ(m.For(), "rain");
  EXPECT_FALSE(m.core.RobotState().waiting->from);
  m.hw.rain = false;
  m.Run(29 * kMinute);
  // Wet again for a moment: the time begins anew.
  m.hw.rain = true;
  m.Run(1);
  m.hw.rain = false;
  m.Run(1);
  const double dry = m.t;
  m.Run(5 * kMinute);
  ASSERT_TRUE(m.core.RobotState().waiting->from);
  EXPECT_NEAR(static_cast<double>(*m.core.RobotState().waiting->from), static_cast<double>(m.Wall(dry + 1800)), 2);
  m.Run(24 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  m.Run(2 * kMinute);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  EXPECT_EQ(m.Of("CONTINUE_START", "after"), "rain");
}

TEST(Continue, RainWhileItChargesCountsToo) {
  Mower m = Waiting();
  m.hw.rain = true;
  m.Run(kMinute);
  m.hw.rain = false;
  m.Charge();
  m.Run(20 * kMinute);
  EXPECT_EQ(m.For(), "rain");
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  m.Run(11 * kMinute);
  EXPECT_EQ(m.Of("CONTINUE_START", "after"), "charge");
}

TEST(Continue, WithRainModeThreeItStaysHomeAfterRain) {
  Mower m(Mower::Config(3));
  m.Mow();
  m.hw.rain = true;
  m.HomeAndDocked();
  EXPECT_EQ(m.Of("DOCKING", "resume"), "user");
  EXPECT_FALSE(m.core.RobotState().waiting);
  // Rain while it charges ends the wait there.
  Mower charging = Waiting(Mower::Config(3));
  charging.hw.rain = true;
  charging.Run(kMinute);
  ASSERT_TRUE(charging.Has("CONTINUE_CANCELED"));
  EXPECT_EQ(charging.Of("CONTINUE_CANCELED", "source"), "rain");
}

// rain_mode 3 set while it waits after rain.
TEST(Continue, RainModeThreeSetMeanwhileKeepsItHomeAfterRain) {
  const LogicConfig config = Mower::Config(1);
  Mower m(config);
  m.Mow();
  m.hw.rain = true;
  m.HomeAndDocked();
  ASSERT_EQ(m.For(), "rain");
  m.hw.rain = false;
  m.Charge();
  m.Run(60);
  m.core.SetHomeSettings(3, config.rain_check_seconds, config.motor_hot_temperature, config.motor_cold_temperature);
  m.Run(40 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "rain");
}

TEST(Continue, AfterHeatOnceItCooledDown) {
  Mower m;
  m.Mow();
  m.hw.blade.temperature = 75;
  m.HomeAndDocked();
  EXPECT_EQ(m.Of("DOCKING", "reason"), "MOTOR_HOT");
  m.Charge();
  m.hw.blade.temperature = 45;
  m.Run(10 * kMinute);
  EXPECT_EQ(m.For(), "heat");
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  m.hw.blade.temperature = 39;
  m.Run(2);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  EXPECT_EQ(m.Of("CONTINUE_START", "after"), "heat");
}

// What never lets it go on by itself: the user sent it home, a critical battery, the sunset, the switch.
TEST(Continue, NotAfterTheseWaysHome) {
  Mower abort;
  abort.Mow();
  ASSERT_TRUE(abort.core.Command("mowing.abort", json::object()).accepted);
  EXPECT_FALSE(abort.core.RobotState().waiting);
  Mower critical;
  critical.Mow();
  critical.EmptyBattery();
  critical.hw.battery_voltage = 19.0f;
  critical.HomeAndDocked();
  EXPECT_EQ(critical.Of("DOCKING", "reason"), "BATTERY_CRITICAL");
  EXPECT_FALSE(critical.core.RobotState().waiting);
  Mower off;
  off.core.SetContinueSettings(false, 1800);
  off.Mow();
  off.EmptyBattery();
  off.HomeAndDocked();
  EXPECT_EQ(off.Of("DOCKING", "resume"), "user");
  EXPECT_FALSE(off.core.RobotState().waiting);
  Mower unsafe;
  unsafe.Mow();
  unsafe.core.OnClock(false, "never_synced", kMorning);
  unsafe.EmptyBattery();
  unsafe.HomeAndDocked();
  EXPECT_FALSE(unsafe.core.RobotState().waiting);
}

TEST(Continue, ShortlyBeforeSunsetItStaysHome) {
  const double sunset = std::ceil(*mowbite_time::SunTimes(kLat, kLon, kMorning + 4 * 3600).set / 300) * 300;
  Mower m(Mower::Config(1), sunset - 35 * kMinute);
  m.Mow(26);
  m.EmptyBattery();
  m.HomeAndDocked();
  EXPECT_EQ(m.Of("DOCKING", "resume"), "user");
  EXPECT_FALSE(m.core.RobotState().waiting);
}

TEST(Continue, WhatEndsTheWaitOnTheStation) {
  const auto source = [](Mower& m) {
    m.Run(2);
    EXPECT_FALSE(m.core.RobotState().waiting);
    m.Charge();
    m.Run(60 * kMinute);
    EXPECT_FALSE(m.Has("CONTINUE_START"));
    const Event* event = m.Has("CONTINUE_CANCELED");
    return event ? event->details["source"].get<std::string>() : "";
  };
  for (const char* command : {"mowing.pause", "mowing.abort", "docking.start"}) {
    Mower m = Waiting();
    EXPECT_TRUE(m.core.Command(command, json::object()).accepted) << command;
    EXPECT_EQ(source(m), "rpc") << command;
    // Only while it waits.
    EXPECT_FALSE(m.core.Command(command, json::object()).accepted) << command;
  }
  Mower job = Waiting();
  EXPECT_TRUE(job.core.Command("mowing.reset_job", json::object()).accepted);
  EXPECT_EQ(source(job), "job");
  Mower emergency = Waiting();
  emergency.hw.emergency = true;
  emergency.hw.emergency_reason = kEmergencyLatch | kEmergencyLift;
  emergency.Report();
  emergency.hw.emergency = false;
  emergency.hw.emergency_reason = 0;
  emergency.Report();
  EXPECT_EQ(source(emergency), "emergency");
  Mower hold = Waiting();
  hold.core.SetHold(1);
  hold.Run(1);
  hold.core.SetHold(0);
  EXPECT_EQ(source(hold), "hold");
  Mower setting = Waiting();
  setting.core.SetContinueSettings(false, 1800);
  EXPECT_EQ(source(setting), "setting");
  Mower off = Waiting();
  off.Contact(false);
  off.core.TakeEvents();
  off.Run(25);
  off.Contact(true);
  EXPECT_EQ(source(off), "undocked");
}

TEST(Continue, AStopAtRestEndsTheWaitAndKeepsTheJob) {
  Mower m = Waiting();
  m.core.OnRestStop();
  m.Run(2);
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "rpc");
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "resume"), "user");
  EXPECT_FALSE(m.core.RobotState().waiting);
  EXPECT_FALSE(m.core.RobotState().emergency);
  m.Charge();
  m.Run(60 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  // Only while it waits.
  m.core.OnRestStop();
  m.Run(1);
  EXPECT_EQ(m.Count("CONTINUE_CANCELED"), 1);
  EXPECT_TRUE(m.core.Command("mowing.start", json::object()).accepted);
}

TEST(Continue, AShortLossOfTheContactKeepsIt) {
  Mower m = Waiting();
  m.Contact(false);
  m.Run(5);
  m.Contact(true, -3);
  m.Run(5);
  EXPECT_EQ(m.For(), "charge");
}

TEST(Continue, TheSunsetEndsTheWait) {
  Mower m = Waiting();
  const double until = static_cast<double>(m.core.RobotState().waiting->until) - kMorning;
  m.Run(until - m.t - 5);
  EXPECT_TRUE(m.core.RobotState().waiting);
  m.Run(10);
  ASSERT_TRUE(m.Has("CONTINUE_CANCELED"));
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "end");
}

TEST(Continue, ACommandWithParamsThatDoNotFitStopsTheAnnouncementToo) {
  Mower m = Waiting();
  EXPECT_FALSE(m.core.Command("mowing.pause", json{{"client", 7}}).invalid.empty());
  EXPECT_TRUE(m.core.RobotState().waiting);
  m.Charge();
  m.Run(15);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  EXPECT_FALSE(m.core.Command("mowing.pause", json{{"client", 7}}).invalid.empty());
  m.Run(kAnnounceS + 5);
  EXPECT_FALSE(m.core.DockCheckPending());
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "rpc");
}

TEST(Continue, InTheAnnouncementEveryCommandStopsIt) {
  Mower m = Waiting();
  m.Charge();
  m.Run(15);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  EXPECT_FALSE(m.core.HoldAllowed());
  ASSERT_TRUE(m.core.Command("mowing.pause", json::object()).accepted);
  m.Run(60 * kMinute);
  EXPECT_EQ(m.Count("CONTINUE_START"), 1);
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "rpc");
  EXPECT_FALSE(m.core.TakeDockCheck());
  EXPECT_TRUE(m.core.HoldAllowed());
}

// The reference check is on its way when the user stops it.
TEST(Continue, InTheReferenceCheckTheUserStopsIt) {
  Mower m = Waiting();
  m.Charge();
  m.Run(12);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  while (!m.core.DockCheckPending()) m.Run(1);
  ASSERT_TRUE(m.core.Command("mowing.pause", json::object()).accepted);
  EXPECT_FALSE(m.core.DockCheckPending());
  EXPECT_EQ(m.core.OnDockCheck(true, kDock.x + 0.02, kDock.y, 0.02f, "").code, "STOPPED");
  EXPECT_FALSE(m.core.Undocking());
  m.Run(60 * kMinute);
  EXPECT_EQ(m.Count("CONTINUE_START"), 1);
  EXPECT_FALSE(m.Has("MOWING_REFUSED"));
}

TEST(Continue, WhatStandsAgainstTheStartIsTriedAgainWithoutARefusal) {
  Mower m = Waiting();
  m.node_problem = Reason("PLANNER_MISSING", "The planner is not running");
  m.Charge();
  m.Run(5 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  EXPECT_FALSE(m.Has("MOWING_REFUSED"));
  m.node_problem = Reason();
  for (int i = 0; i <= kMinute && !m.Has("CONTINUE_START"); ++i) m.Run(1);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  // Refused at the end of the announcement: again ten minutes later.
  const std::vector<JobArea> areas = {{"a", "A", true}, {"b", "B", true}};
  m.core.OnMowMap(areas, Reason("MAP_UNREADABLE", "The map cannot be read"));
  m.Run(kAnnounceS + 5);
  EXPECT_FALSE(m.core.DockCheckPending());
  EXPECT_FALSE(m.Has("MOWING_REFUSED"));
  EXPECT_TRUE(m.core.RobotState().waiting);
  m.core.OnMowMap(areas, Reason());
  m.Run(9 * kMinute);
  EXPECT_EQ(m.Count("CONTINUE_START"), 1);
  m.Run(2 * kMinute);
  EXPECT_EQ(m.Count("CONTINUE_START"), 2);
}

TEST(Continue, AfterTwoShortRunsInARowItWaitsForTheUser) {
  Mower m;
  m.Mow(2);
  for (int run = 0; run < 2; ++run) {
    m.EmptyBattery();
    m.HomeAndDocked();
    if (run == 1) break;
    ASSERT_TRUE(m.core.RobotState().waiting);
    m.Charge();
    while (!m.core.DockCheckPending()) m.Run(1);
    m.LeaveTheStation();
    m.Run(2 * kMinute);
    // A pause is no mowing.
    ASSERT_TRUE(m.core.Command("mowing.pause", json::object()).accepted);
    m.Run(10 * kMinute);
    ASSERT_TRUE(m.core.Command("mowing.continue", json::object()).accepted);
  }
  EXPECT_FALSE(m.core.RobotState().waiting);
  EXPECT_EQ(m.Of("DOCKING", "resume"), "user");
  // The user begins anew.
  m.Charge();
  m.Mow(2);
  m.EmptyBattery();
  m.HomeAndDocked();
  EXPECT_TRUE(m.core.RobotState().waiting);
}

TEST(Continue, ARunOfAPlanGoesOnUntilItsEnd) {
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  plan.area_ids = {"a", "b"};
  plan.pass_over = {"b"};
  plan.end_in_s = 4 * 3600;
  Mower m;
  m.Mow(30, &plan);
  const double end = 1 + 4 * 3600;
  m.EmptyBattery();
  m.HomeAndDocked();
  EXPECT_NEAR(static_cast<double>(m.core.RobotState().waiting->until), static_cast<double>(m.Wall(end - 600)), 2);
  m.core.TakeRuns();
  m.Charge();
  m.Run(12);
  ASSERT_TRUE(m.Has("CONTINUE_START"));
  EXPECT_EQ(m.Of("CONTINUE_START", "source"), "schedule");
  const auto runs = m.core.TakeRuns();
  ASSERT_FALSE(runs.empty());
  EXPECT_EQ(runs.back().run_id, kPlanRun);
  EXPECT_EQ(runs.back().phase, RunPhase::kAnnouncing);
  m.Run(kAnnounceS);
  m.LeaveTheStation();
  while (m.core.Mowing() && m.t < end + 100) m.Run(1);
  EXPECT_NEAR(m.t, end, 3);
  EXPECT_EQ(m.Of("DOCKING", "reason"), "SCHEDULE");
  EXPECT_FALSE(m.core.RobotState().waiting);
}

TEST(Continue, APlanThatIsDueGoesFirst) {
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  Mower m = Waiting();
  ASSERT_TRUE(m.core.StartRun(plan, Reason(), m.t).empty());
  m.Run(kAnnounceS + 2);
  EXPECT_EQ(m.Of("CONTINUE_CANCELED", "source"), "schedule");
  EXPECT_FALSE(m.core.RobotState().waiting);
  EXPECT_TRUE(m.core.DockCheckPending());
  // Also while the other is announced; refused it leaves the wait.
  Mower announced = Waiting();
  announced.Charge();
  announced.Run(12);
  ASSERT_TRUE(announced.Has("CONTINUE_START"));
  EXPECT_EQ(announced.core.StartRun(plan, Reason("PLANNER_MISSING", ""), announced.t).code, "PLANNER_MISSING");
  EXPECT_TRUE(announced.core.RobotState().waiting);
  announced.Run(2 * kMinute);
  EXPECT_EQ(announced.Count("CONTINUE_START"), 2);
  Mower taken = Waiting();
  taken.Charge();
  taken.Run(12);
  EXPECT_TRUE(taken.core.StartRun(plan, Reason(), taken.t).empty());
  taken.Run(kAnnounceS + 2);
  EXPECT_TRUE(taken.core.DockCheckPending());
  EXPECT_EQ(taken.Count("SCHEDULE_START"), 1);
  EXPECT_FALSE(taken.Has("SCHEDULE_START_CANCELED"));
}

TEST(Continue, APauseOfTheScheduleReachesTheAnnouncement) {
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  plan.area_ids = {"a", "b"};
  const auto announced = [&plan] {
    Mower m;
    m.Mow(30, &plan);
    m.EmptyBattery();
    m.HomeAndDocked();
    m.Charge();
    m.Run(12);
    EXPECT_TRUE(m.Has("CONTINUE_START"));
    return m;
  };
  Mower one = announced();
  EXPECT_TRUE(one.core.DropTasks(kPlanRun, {"a"}).empty());
  one.Run(kAnnounceS);
  one.LeaveTheStation();
  EXPECT_EQ(one.core.RobotState().current_area, 1);
  Mower all = announced();
  EXPECT_TRUE(all.core.DropTasks(kPlanRun, {}).empty());
  all.Run(kAnnounceS + 2);
  EXPECT_FALSE(all.core.DockCheckPending());
  EXPECT_EQ(all.Of("CONTINUE_CANCELED", "source"), "schedule");
  EXPECT_EQ(all.Of("CONTINUE_CANCELED", "resume"), "user");
  // In the check before it leaves the end of all counts, areas only once it mows.
  Mower check = announced();
  while (!check.core.DockCheckPending()) check.Run(1);
  EXPECT_EQ(check.core.DropTasks(kPlanRun, {"a"}).code, "WRONG_STATE");
  EXPECT_TRUE(check.core.DropTasks(kPlanRun, {}).empty());
  EXPECT_FALSE(check.core.DockCheckPending());
  EXPECT_EQ(check.Of("CONTINUE_CANCELED", "source"), "schedule");
  EXPECT_FALSE(check.core.RobotState().waiting);
  // Also before it is announced.
  Mower waits;
  waits.Mow(30, &plan);
  waits.EmptyBattery();
  waits.HomeAndDocked();
  EXPECT_EQ(waits.core.RobotState().waiting->run_id, kPlanRun);
  EXPECT_EQ(waits.core.DropTasks("2026-07-01T11:00", {}).code, "NOT_ALLOWED");
  EXPECT_TRUE(waits.core.DropTasks(kPlanRun, {"a"}).empty());
  EXPECT_TRUE(waits.core.RobotState().waiting);
  EXPECT_TRUE(waits.core.DropTasks(kPlanRun, {}).empty());
  EXPECT_EQ(waits.Of("CONTINUE_CANCELED", "source"), "schedule");
  EXPECT_FALSE(waits.core.RobotState().waiting);
}

// Nobody is there when it goes on: only once the setup released the schedule, for a run by hand as well.
TEST(Continue, OnlyOnceTheScheduleIsReleased) {
  Mower never;
  never.core.SetScheduleReleased(false);
  never.Mow();
  never.EmptyBattery();
  never.HomeAndDocked();
  EXPECT_FALSE(never.core.RobotState().waiting);
  EXPECT_EQ(never.Of("DOCKING", "resume"), "user");
  // Taken back in the announcement or in the check before it leaves it stays, too, and tries again later.
  for (const double seconds : {5.0, kAnnounceS + 1}) {
    Mower late = Waiting();
    late.Charge();
    while (!late.Has("CONTINUE_START")) late.Run(1);
    late.Run(seconds);
    EXPECT_EQ(late.core.DockCheckPending(), seconds > kAnnounceS);
    late.core.SetScheduleReleased(false);
    EXPECT_FALSE(late.core.DockCheckPending());
    late.Run(20 * kMinute);
    EXPECT_FALSE(late.core.DockCheckPending());
    EXPECT_EQ(late.Count("CONTINUE_START"), 1);
    late.core.SetScheduleReleased(true);
    late.Run(kMinute + 1);
    EXPECT_EQ(late.Count("CONTINUE_START"), 2);
  }
  // Taken back while it waits it tries again every minute.
  Mower m = Waiting();
  m.core.SetScheduleReleased(false);
  m.Charge();
  m.Run(10 * kMinute);
  EXPECT_FALSE(m.Has("CONTINUE_START"));
  EXPECT_TRUE(m.core.RobotState().waiting);
  m.core.SetScheduleReleased(true);
  m.Run(kMinute + 1);
  EXPECT_TRUE(m.Has("CONTINUE_START"));
}

// A plan that may mow in the dark but has no end: no start by itself after the sunset.
TEST(Continue, WithoutAnEndOfThePlanTheSunsetEndsTheWait) {
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  plan.dark_allowed = true;
  plan.until_sunset = false;
  Mower m;
  m.Mow(30, &plan);
  m.EmptyBattery();
  m.HomeAndDocked();
  ASSERT_TRUE(m.core.RobotState().waiting);
  // The sunset is about 19:32 UTC.
  EXPECT_NEAR(static_cast<double>(m.core.RobotState().waiting->until), kMorning + 11.36 * 3600, 5 * kMinute);
  // Home after sunset it stays there; with an end it goes on in the dark until then.
  for (const int64_t end_in_s : {0, 6 * 3600}) {
    plan.end_in_s = end_in_s;
    Mower night(Mower::Config(1), kMorning + 13 * 3600);
    night.Mow(30, &plan);
    night.EmptyBattery();
    night.HomeAndDocked();
    EXPECT_EQ(night.core.RobotState().waiting.has_value(), end_in_s > 0);
  }
}

// Home at sunset although it may start in the dark: nothing goes on by itself after the sunset, also not when another
// reason sends it home between the sunset and the full 5 minutes.
TEST(Continue, BetweenTheSunsetAndItsDeadlineAPlanInTheDarkDoesNotGoOnEither) {
  const double sunset = *mowbite_time::SunTimes(kLat, kLon, kMorning + 4 * 3600).set;
  const double deadline = std::ceil(sunset / 300) * 300;
  ASSERT_GT(deadline - sunset, 100);
  ScheduleRun plan;
  plan.run_id = kPlanRun;
  plan.dark_allowed = true;
  plan.end_in_s = 4 * 3600;
  for (const bool until_sunset : {true, false}) {
    plan.until_sunset = until_sunset;
    Mower m(Mower::Config(1), sunset - 30 * kMinute);
    m.Mow(29, &plan);
    m.Run(30 * kMinute + 5 - m.t);
    m.EmptyBattery();
    m.HomeAndDocked();
    EXPECT_EQ(m.Of("DOCKING", "reason"), "BATTERY_LOW");
    EXPECT_EQ(m.Of("DOCKING", "resume"), until_sunset ? "user" : "auto");
    EXPECT_EQ(m.core.RobotState().waiting.has_value(), !until_sunset);
  }
}

TEST(Continue, OnTheWayHomeAStartOfAnotherKindOrDockingAbortEndsIt) {
  Mower m;
  m.Mow();
  m.EmptyBattery();
  while (m.core.Mowing()) m.Run(1);
  EXPECT_EQ(m.For(), "charge");
  EXPECT_FALSE(m.core.Command("mowing.pause", json::object()).accepted);
  EXPECT_TRUE(m.core.RobotState().waiting);
  // mowing.abort: home without going on.
  ASSERT_TRUE(m.core.Command("mowing.abort", json::object()).accepted);
  EXPECT_EQ(m.core.RobotState().state, "DOCKING");
  EXPECT_FALSE(m.core.RobotState().waiting);
  Mower abort;
  abort.Mow();
  abort.EmptyBattery();
  while (abort.core.Mowing()) abort.Run(1);
  ASSERT_TRUE(abort.core.Command("docking.abort", json::object()).accepted);
  EXPECT_FALSE(abort.core.RobotState().waiting);
  Mower drive = Waiting();
  ASSERT_TRUE(drive.core.Command("mowing.start", json::object()).accepted);
  drive.LeaveTheStation();
  drive.Run(1);
  EXPECT_EQ(drive.Of("CONTINUE_CANCELED", "source"), "rpc");
  EXPECT_TRUE(drive.core.Mowing());
}

TEST(RestStops, CountsOverAStartOfEitherNode) {
  RestStops stops;
  EXPECT_FALSE(stops.Another(3));
  EXPECT_FALSE(stops.Another(3));
  EXPECT_TRUE(stops.Another(4));
  // mowbite_safety started anew, with and without a stop before its first status here.
  EXPECT_FALSE(stops.Another(0));
  EXPECT_TRUE(stops.Another(2));
  EXPECT_TRUE(stops.Another(1));
}

TEST(Continue, TheActionsAndTheButtonFollowTheWait) {
  Mower m = Waiting();
  EXPECT_TRUE(Enabled(m.core, "mowing.pause"));
  EXPECT_TRUE(Enabled(m.core, "mowing.abort"));
  EXPECT_EQ(m.core.ButtonCommand(Button::kStart, Press::kShort), "mowing.pause");
  ASSERT_TRUE(m.core.Command("mowing.pause", json::object()).accepted);
  EXPECT_FALSE(Enabled(m.core, "mowing.pause"));
  EXPECT_FALSE(Enabled(m.core, "mowing.abort"));
  EXPECT_EQ(m.core.ButtonCommand(Button::kStart, Press::kShort), "");
}
