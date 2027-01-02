#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include "mowbite_schedule/scheduler.h"

namespace mowbite_schedule {
namespace {

constexpr char kBerlin[] = "CET-1CEST,M3.5.0,M10.5.0/3";
// Monday 15 June 2026, Berlin: the sun is up from about 04:45 to 21:30.
const Date kMonday{2026, 6, 15};

class SchedulerTest : public ::testing::Test {
 protected:
  // A schedule switched on in Berlin at Monday 00:00, plan 10:00 every day over every area; extra keys replace those.
  ScheduleFile File(const json& extra = json::object()) {
    ScheduleFile file;
    json change = {{"enabled", 1}, {"tz", kBerlin}, {"plans", {{{"days", {1, 2, 3, 4, 5, 6, 7}}, {"time", "10:00"}}}}};
    change.update(extra);
    const std::optional<Invalid> bad = ApplySchedule(change, true, 0, &file);
    EXPECT_FALSE(bad) << (bad ? bad->message : "");
    file.changed_at = At(kMonday, "00:00");
    return file;
  }

  static int64_t At(const Date& date, const std::string& time, int seconds = 0) {
    std::string reason;
    return TimeZone::Parse(kBerlin, &reason)->ToUnix(date, *ParseClockTime(time)) + seconds;
  }

  // All well for a start at that moment.
  static Facts Good(int64_t wall) {
    Facts facts;
    facts.wall = wall;
    facts.mono = static_cast<double>(wall - At(kMonday, "00:00"));
    facts.clock_ok = true;
    facts.logic_fresh = true;
    facts.state = "IDLE";
    facts.docked = true;
    facts.battery = 100;
    facts.rain_sensor = true;
    facts.latitude = 52.52;
    facts.longitude = 13.40;
    facts.areas = {{"a", true}, {"b", true}, {"c", false}};
    return facts;
  }

  void Make(const ScheduleFile& file, bool available = true, const json& state = nullptr) {
    scheduler_.emplace(SchedulerStart{file, available, state, nullptr, At(kMonday, "00:00")});
  }

  Output Tick(const Facts& facts) {
    scheduler_->Tick(facts);
    return scheduler_->TakeOutput();
  }

  Output TickAt(const Date& date, const std::string& time, int seconds = 0) {
    return Tick(Good(At(date, time, seconds)));
  }

  std::vector<std::string> Words() const {
    std::vector<std::string> words;
    for (const json& entry : scheduler_->LogEntries(kLogEntries)) {
      std::string word = entry["what"].get<std::string>();
      if (entry["detail"].is_string()) word += " " + entry["detail"].get<std::string>();
      words.push_back(word);
    }
    return words;
  }

  // The start of the 10:00 plan on Monday, taken by the logic.
  RunRequest StartAndAccept() {
    const Output out = TickAt(kMonday, "10:00");
    EXPECT_TRUE(out.start);
    if (!out.start) return RunRequest();
    scheduler_->OnStartAnswer(out.start->run_id, true, "", nullptr);
    return *out.start;
  }

  void Status(const std::string& run_id, Phase phase, const std::string& end_code = "",
              const std::string& detail = "") {
    scheduler_->OnRunStatus(RunStatus{run_id, phase, end_code, detail});
  }

  std::optional<Scheduler> scheduler_;
};

using Lines = std::vector<std::string>;

TEST_F(SchedulerTest, StartsInTheWindowOnce) {
  Make(File());
  EXPECT_FALSE(TickAt(kMonday, "09:59", 59).start);
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.start);
  EXPECT_TRUE(out.state_changed);
  EXPECT_EQ(out.start->run_id, "2026-06-15T10:00");
  EXPECT_TRUE(out.start->area_ids.empty());
  EXPECT_TRUE(out.start->pass_over.empty());
  EXPECT_FALSE(out.start->restart);
  EXPECT_FALSE(out.start->dark_allowed);
  EXPECT_TRUE(out.start->until_sunset);
  EXPECT_EQ(out.start->end_in_s, 0);
  scheduler_->StartFailed(out.start->run_id, "storage");
  EXPECT_FALSE(TickAt(kMonday, "10:00", 30).start);
  EXPECT_EQ(Words(), (Lines{"start_failed storage"}));
  EXPECT_EQ(scheduler_->StateJson()["handled"]["2026-06-15"], json({"10:00"}));
}

TEST_F(SchedulerTest, T0_NotReleasedOrSwitchedOffDoesNothing) {
  Make(File(), false);
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_FALSE(TickAt(kMonday, "12:00").start);
  EXPECT_TRUE(Words().empty());
  EXPECT_FALSE(scheduler_->NextStart());
  Make(File({{"enabled", 0}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_TRUE(Words().empty());
  EXPECT_EQ(scheduler_->StateJson()["handled"], json::object());
}

TEST_F(SchedulerTest, T0_TheMapWaitingForItsConfirmationStartsNothing) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.data_rollback = true;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_FALSE(scheduler_->available());
  EXPECT_STREQ(scheduler_->UnavailableReason(), "data_rollback");
  EXPECT_FALSE(scheduler_->NextStart());
  EXPECT_TRUE(Words().empty());
  // schedule.set still takes a change while it waits.
  EXPECT_FALSE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "10:00")));
  // Confirmed within the window of the plan: it starts.
  EXPECT_TRUE(TickAt(kMonday, "10:00", 30).start);
  EXPECT_TRUE(scheduler_->available());
  EXPECT_EQ(scheduler_->UnavailableReason(), nullptr);
  Make(File(), false);
  TickAt(kMonday, "09:00");
  EXPECT_STREQ(scheduler_->UnavailableReason(), "platform_off");
}

// Off in the platform file, the setup releases it once its lock is open and dock_test passed; the
// user turns it on then, it never comes on by itself. The setup taking it back stops the starts.
TEST_F(SchedulerTest, TheSetupReleasesTheSchedule) {
  ScheduleFile off = File();
  off.schedule.enabled = false;
  Make(off, false);
  Facts facts = Good(At(kMonday, "09:00"));
  Tick(facts);
  EXPECT_STREQ(scheduler_->UnavailableReason(), "platform_off");
  ASSERT_TRUE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "09:00")));
  facts.setup_ready = true;
  Tick(facts);
  EXPECT_TRUE(scheduler_->available());
  EXPECT_FALSE(scheduler_->NextStart()) << "released, but not on by itself";
  EXPECT_FALSE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "09:00")));
  facts = Good(At(kMonday, "10:00"));
  facts.setup_ready = true;
  EXPECT_TRUE(Tick(facts).start);
  Make(File(), false);
  facts = Good(At(kMonday, "10:00"));
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_STREQ(scheduler_->UnavailableReason(), "platform_off");
}

TEST_F(SchedulerTest, T1_MissedWhileTheOsWasOffIsNotMadeUp) {
  Make(File());
  EXPECT_FALSE(TickAt(kMonday, "12:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_missed"}));
  EXPECT_EQ(scheduler_->LogEntries(1)[0]["at"], "10:00");
  // Yesterday's too, once.
  ScheduleFile file = File();
  file.changed_at = 0;
  Make(file);
  TickAt(kMonday, "12:00");
  TickAt(kMonday, "12:00", 1);
  EXPECT_EQ(Words(), (Lines{"skip_missed", "skip_missed"}));
}

TEST_F(SchedulerTest, T1_ClockJumpForwardOverAPlan) {
  Make(File());
  TickAt(kMonday, "09:59", 30);
  EXPECT_FALSE(TickAt(kMonday, "10:05").start);
  EXPECT_EQ(Words(), (Lines{"skip_missed"}));
}

TEST_F(SchedulerTest, T1_ClockJumpBackDoesNotFireAgain) {
  Make(File());
  StartAndAccept();
  const std::string run_id = "2026-06-15T10:00";
  Status(run_id, Phase::kEnded, "UNDOCKING_FAILED");
  TickAt(kMonday, "09:58");
  EXPECT_FALSE(TickAt(kMonday, "10:00", 10).start);
  EXPECT_EQ(Words(), (Lines{"start_failed UNDOCKING_FAILED"}));
}

TEST_F(SchedulerTest, T1_RestartWhileWaitingEndsTheWait) {
  const json state = {{"schema", 1},
                      {"handled", {{"2026-06-15", {"10:00"}}}},
                      {"waiting", {{"date", "2026-06-15"}, {"time", "10:00"}, {"kind", "battery"}}}};
  Make(File(), true, state);
  EXPECT_EQ(Words(), (Lines{"skip_missed"}));
  EXPECT_EQ(scheduler_->LogEntries(1)[0]["t"], At(kMonday, "00:00"));
  EXPECT_TRUE(scheduler_->TakeOutput().state_changed);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 30).start);
  EXPECT_FALSE(TickAt(kMonday, "10:30").start);
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
  EXPECT_EQ(Words(), (Lines{"skip_missed"}));
}

TEST_F(SchedulerTest, T2_UnsafeClockSkipsWithoutStoringTheDate) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.clock_ok = false;
  facts.clock_reason = "never_synced";
  EXPECT_FALSE(Tick(facts).start);
  facts.wall += 1;
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"skip_clock never_synced"}));
  EXPECT_EQ(scheduler_->StateJson()["handled"], json::object());
  EXPECT_FALSE(scheduler_->NextStart());
  // Safe again: neither a start nor a second word for the same plan.
  EXPECT_FALSE(TickAt(kMonday, "10:00", 30).start);
  TickAt(kMonday, "10:05");
  EXPECT_EQ(Words(), (Lines{"skip_clock never_synced"}));
}

TEST_F(SchedulerTest, T3_PauseOverAllAreas) {
  Make(File({{"pause", {{"until", "2026-06-15"}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_paused"}));
  // Over by the next day.
  EXPECT_TRUE(TickAt(Date{2026, 6, 16}, "10:00").start);
}

TEST_F(SchedulerTest, T4_PausedAndUnknownAreasPassedOver) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "x", "b"}}}}},
             {"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}}));
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.start);
  EXPECT_EQ(out.start->area_ids, (std::vector<std::string>{"a", "x", "b"}));
  EXPECT_EQ(out.start->pass_over, (std::vector<std::string>{"x", "b"}));
  EXPECT_EQ(Words(), (Lines{"paused_area b", "unknown_area x"}));
}

TEST_F(SchedulerTest, T4_AllAreasWithAPausedOne) {
  Make(File({{"pause", {{"until", "2026-06-15"}, {"areas", {"a"}}}}}));
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.start);
  EXPECT_TRUE(out.start->area_ids.empty());
  EXPECT_EQ(out.start->pass_over, (std::vector<std::string>{"a"}));
}

TEST_F(SchedulerTest, T4_NothingLeft) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"b"}}}}},
             {"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_paused"}));
  // An inactive area paused leaves nothing to mow either way.
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"c"}}}}},
             {"pause", {{"until", "2026-06-15"}, {"areas", {"c"}}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_no_area"}));
  // A pause over all areas covers unknown ones too.
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"x"}}}}}, {"pause", {{"until", "2026-06-15"}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_paused"}));
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"x", "c"}}}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_no_area"}));
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.areas.clear();
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_no_area"}));
}

TEST_F(SchedulerTest, T5_EndReachedWhileWaiting) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"end", "11:00"}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 50;
  Tick(facts);
  facts.wall = At(kMonday, "10:59", 59);
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 50"}));
  facts.wall = At(kMonday, "11:00");
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 50", "skip_end"}));
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
}

TEST_F(SchedulerTest, T5_EndOnTheNextDayAndTheTimeLeft) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"end", "09:00"}}}}}));
  const Output out = TickAt(kMonday, "10:00", 5);
  ASSERT_TRUE(out.start);
  EXPECT_EQ(out.start->end_in_s, 23 * 3600 - 5);
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"end", "12:30"}}}}}));
  EXPECT_EQ(TickAt(kMonday, "10:00").start->end_in_s, 2 * 3600 + 1800);
}

TEST_F(SchedulerTest, T6_LogicSilentWithinTheWindowThenBack) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.logic_fresh = false;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_TRUE(Words().empty());
  EXPECT_TRUE(TickAt(kMonday, "10:00", 40).start);
}

TEST_F(SchedulerTest, T6_LogicSilentTheWholeWindow) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.logic_fresh = false;
  for (int s = 0; s < 70; s += 7) {
    facts.wall = At(kMonday, "10:00", s);
    EXPECT_FALSE(Tick(facts).start);
  }
  EXPECT_EQ(Words(), (Lines{"skip_offline"}));
}

TEST_F(SchedulerTest, T7_Emergency) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.emergency = true;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_emergency"}));
}

TEST_F(SchedulerTest, T8_Busy) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.state = "MOWING";
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_busy MOWING"}));
}

TEST_F(SchedulerTest, T8_BusyWithOwnRun) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:01"}}}}}));
  StartAndAccept();
  Status("2026-06-15T10:00", Phase::kAnnouncing);
  EXPECT_FALSE(TickAt(kMonday, "10:01").start);
  EXPECT_EQ(Words(), (Lines{"skip_busy ANNOUNCING"}));
  EXPECT_EQ(scheduler_->StateJson()["handled"]["2026-06-15"], json({"10:00", "10:01"}));
}

TEST_F(SchedulerTest, T9_NotDocked) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.docked = false;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_not_docked"}));
}

TEST_F(SchedulerTest, T10_Rain) {
  Facts facts = Good(At(kMonday, "10:00"));
  facts.rain_wet = true;
  Make(File());
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_rain"}));
  Make(File({{"skip_rain", 0}}));
  facts.rain_mode = 1;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_rain"}));
  Make(File({{"skip_rain", 0}}));
  facts.rain_mode = 0;
  EXPECT_TRUE(Tick(facts).start);
  Make(File());
  facts.rain_sensor = false;
  EXPECT_TRUE(Tick(facts).start);
}

TEST_F(SchedulerTest, T11_DarkAndNoPosition) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:00"}}}}}));
  EXPECT_FALSE(TickAt(kMonday, "23:00").start);
  EXPECT_EQ(Words(), (Lines{"skip_dark"}));
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:00"}, {"dark", 1}}}}}));
  Output out = TickAt(kMonday, "23:00");
  ASSERT_TRUE(out.start);
  EXPECT_TRUE(out.start->dark_allowed);
  EXPECT_FALSE(out.start->until_sunset);
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:00"}, {"dark", 1}, {"sunset", 1}}}}}));
  out = TickAt(kMonday, "23:00");
  ASSERT_TRUE(out.start);
  EXPECT_TRUE(out.start->until_sunset);
  Facts facts = Good(At(kMonday, "10:00"));
  facts.latitude.reset();
  Make(File());
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_no_position"}));
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"dark", 1}}}}}));
  EXPECT_TRUE(Tick(facts).start);
}

TEST_F(SchedulerTest, T12_WaitsForTheBattery) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(scheduler_->StateJson()["waiting"],
            (json{{"date", "2026-06-15"}, {"time", "10:00"}, {"kind", "battery"}}));
  EXPECT_EQ(scheduler_->NextStart(), facts.wall);
  facts.wall = At(kMonday, "10:30");
  facts.battery = 79;
  EXPECT_FALSE(Tick(facts).start);
  facts.wall = At(kMonday, "11:00");
  facts.battery = 80;
  ASSERT_TRUE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60"}));
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
}

TEST_F(SchedulerTest, AStopAtRestEndsTheWaitForTheBattery) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  scheduler_->OnRestStop();
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60"}));
  scheduler_->OnRestStop();
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
  facts.wall = At(kMonday, "11:00");
  facts.battery = 90;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "start_canceled rpc"}));
}

TEST_F(SchedulerTest, T12_BatteryStillLowAfterTwoHours) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "11:59", 59);
  Tick(facts);
  facts.battery = 70;
  facts.wall = At(kMonday, "12:00");
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_battery 70"}));
}

TEST_F(SchedulerTest, T13_WaitsForAHold) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.hold = true;
  Tick(facts);
  EXPECT_EQ(scheduler_->StateJson()["waiting"]["kind"], "hold");
  facts.wall = At(kMonday, "12:00");
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_hold", "skip_hold"}));
  Make(File());
  facts.wall = At(kMonday, "10:00");
  Tick(facts);
  facts.hold = false;
  facts.wall = At(kMonday, "10:20");
  EXPECT_TRUE(Tick(facts).start);
}

TEST_F(SchedulerTest, T12_T13_BatteryThenHoldEachLoggedOnce) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall += 600;
  facts.battery = 90;
  facts.hold = true;
  Tick(facts);
  facts.wall += 600;
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "waiting_hold"}));
  EXPECT_EQ(scheduler_->StateJson()["waiting"]["kind"], "hold");
}

TEST_F(SchedulerTest, WaitEndsWhenTheNextPlanIsDue) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:30"}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:30");
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_battery 60", "waiting_battery 60"}));
  EXPECT_EQ(scheduler_->StateJson()["waiting"]["time"], "10:30");
}

TEST_F(SchedulerTest, WaitEndsWhenThePlanIsGone) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  ASSERT_FALSE(scheduler_->SetSchedule({{"plans", {{{"days", {1}}, {"time", "10:10"}}}}}, At(kMonday, "10:05")));
  facts.wall = At(kMonday, "10:06");
  EXPECT_TRUE(Tick(facts).state_changed);
  facts.wall += 1;
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_gone"}));
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
}

TEST_F(SchedulerTest, WaitEndsSilentlyWhenSwitchedOff) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "10:05")));
  facts.wall = At(kMonday, "10:06");
  facts.battery = 100;
  const Output out = Tick(facts);
  EXPECT_FALSE(out.start);
  EXPECT_TRUE(out.state_changed);
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60"}));
}

TEST_F(SchedulerTest, AStopAtRestEndsTheWaitForTheWeather) {
  Make(File({{"skip_forecast", 1}, {"forecast_hours", 2}}));
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.weather);
  scheduler_->OnRestStop();
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_hour_mm = {0.0, 0.0};
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_FALSE(TickAt(kMonday, "10:01").start);
  EXPECT_EQ(Words(), (Lines{"start_canceled rpc"}));
}

TEST_F(SchedulerTest, T14_ForecastAsksTheWeather) {
  Make(File({{"skip_forecast", 1}, {"forecast_hours", 2}}));
  Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.weather);
  EXPECT_FALSE(out.start);
  EXPECT_EQ(out.weather->hours, 2);
  EXPECT_DOUBLE_EQ(out.weather->latitude, 52.52);
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_hour_mm = {0.1, 0.2, 5.0};
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_EQ(Words(), (Lines{"skip_forecast"}));
}

TEST_F(SchedulerTest, T14_RainBeyondTheHoursAskedStarts) {
  Make(File({{"skip_forecast", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_now_mm = 0.04;
  weather.rain_hour_mm = {0.19, 3.0};
  scheduler_->OnWeather(weather);
  EXPECT_TRUE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_TRUE(Words().empty());
}

// Values that are not finite or hours the answer lacks: unknown, the plan starts; rain in what is there skips.
TEST_F(SchedulerTest, T14_WhatTheAnswerLacksIsUnknown) {
  for (const auto& [now, hours, words] :
       std::vector<std::tuple<double, std::vector<double>, Lines>>{
           {std::nan(""), {0.0, 0.0}, Lines{"weather_unknown forecast"}},
           {0.0, {0.0}, Lines{"weather_unknown forecast"}},
           {0.0, {std::nan(""), 9.0}, Lines{"skip_forecast"}}}) {
    Make(File({{"skip_forecast", 1}, {"forecast_hours", 2}}));
    const Output out = TickAt(kMonday, "10:00");
    ASSERT_TRUE(out.weather);
    Weather weather;
    weather.id = out.weather->id;
    weather.ok = true;
    weather.has_rain = true;
    weather.rain_now_mm = now;
    weather.rain_hour_mm = hours;
    scheduler_->OnWeather(weather);
    EXPECT_EQ(TickAt(kMonday, "10:00", 1).start.has_value(), words[0] != "skip_forecast");
    EXPECT_EQ(Words(), words);
  }
}

TEST_F(SchedulerTest, T14_NotFiniteTemperatureIsUnknown) {
  Make(File({{"skip_cold", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_temp = true;
  weather.temp_c = std::nan("");
  scheduler_->OnWeather(weather);
  EXPECT_TRUE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown cold"}));
}

TEST_F(SchedulerTest, T14_RainNow) {
  Make(File({{"skip_forecast", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_now_mm = 0.05;
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_EQ(Words(), (Lines{"skip_forecast"}));
}

TEST_F(SchedulerTest, T14_Cold) {
  Make(File({{"skip_cold", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_temp = true;
  weather.temp_c = 4.24;
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_EQ(Words(), (Lines{"skip_cold 4.2"}));
}

TEST_F(SchedulerTest, T14_NoAnswerStartsAll) {
  Make(File({{"skip_forecast", 1}, {"skip_cold", 1}}));
  ASSERT_TRUE(TickAt(kMonday, "10:00").weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 14).start);
  EXPECT_TRUE(TickAt(kMonday, "10:00", 15).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown forecast", "weather_unknown cold"}));
}

TEST_F(SchedulerTest, T14_OldOrUnusableAnswerCountsAsNone) {
  Make(File({{"skip_forecast", 1}, {"skip_cold", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.age_s = kWeatherMaxAge + 1;
  weather.has_rain = true;
  weather.rain_now_mm = 9;
  weather.has_temp = true;
  scheduler_->OnWeather(weather);
  EXPECT_TRUE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown forecast", "weather_unknown cold"}));
  // An answer to another request is left alone, even one that would start.
  Make(File({{"skip_cold", 1}}));
  const Output again = TickAt(kMonday, "10:00");
  weather.id = again.weather->id + 1;
  weather.age_s = 0;
  weather.temp_c = 20;
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_TRUE(Words().empty());
}

TEST_F(SchedulerTest, T14_NoPositionForTheWeather) {
  Make(File({{"skip_cold", 1}, {"plans", {{{"days", {1}}, {"time", "10:00"}, {"dark", 1}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.latitude.reset();
  const Output out = Tick(facts);
  EXPECT_FALSE(out.weather);
  EXPECT_TRUE(out.start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown cold"}));
}

TEST_F(SchedulerTest, T15_RowsAgainAfterTheWeather) {
  Make(File({{"skip_forecast", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_hour_mm = {0.0};
  scheduler_->OnWeather(weather);
  Facts facts = Good(At(kMonday, "10:00", 2));
  facts.state = "RECORDING";
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"skip_busy RECORDING"}));
}

TEST_F(SchedulerTest, T16_RefusedByTheLogic) {
  Make(File());
  const Output out = TickAt(kMonday, "10:00");
  scheduler_->OnStartAnswer(out.start->run_id, false, "BATTERY_HOT", 61.5);
  EXPECT_EQ(Words(), (Lines{"start_refused BATTERY_HOT"}));
  EXPECT_EQ(scheduler_->LogEntries(1)[0]["more"], 61.5);
  // After the announcement.
  Make(File());
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kAnnouncing);
  Status(run.run_id, Phase::kEnded, "REFUSED", "NOT_DOCKED");
  EXPECT_EQ(Words(), (Lines{"start_refused NOT_DOCKED"}));
}

TEST_F(SchedulerTest, T17_AnnouncementCanceled) {
  Make(File());
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kAnnouncing);
  EXPECT_EQ(scheduler_->NextStart(), At(kMonday, "10:00"));
  Status(run.run_id, Phase::kEnded, "CANCELED", "button");
  EXPECT_EQ(Words(), (Lines{"start_canceled button"}));
}

TEST_F(SchedulerTest, T18_StartedWithTheBattery) {
  Make(File());
  const RunRequest run = StartAndAccept();
  Facts facts = Good(At(kMonday, "10:01"));
  facts.battery = 97;
  Tick(facts);
  Status(run.run_id, Phase::kUndocking);
  Status(run.run_id, Phase::kMowing);
  Status(run.run_id, Phase::kMowing);
  EXPECT_EQ(Words(), (Lines{"started 97"}));
  // Mowing for hours is no silence.
  EXPECT_FALSE(TickAt(kMonday, "13:00").start);
  EXPECT_EQ(Words(), (Lines{"started 97"}));
}

// A phase before mowing longer than kRunSilence: the run stays while the logic is busy and mows after it.
TEST_F(SchedulerTest, ALongPhaseBeforeMowingIsNoFailure) {
  Make(File());
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kUndocking);
  Facts busy = Good(At(kMonday, "10:05"));
  busy.state = "UNDOCKING";
  Tick(busy);
  EXPECT_TRUE(Words().empty());
  Status(run.run_id, Phase::kMowing);
  EXPECT_EQ(Words(), (Lines{"started 100"}));
}

// The logic restarted while it mowed: idle and silent, the run is gone and the next plan starts.
TEST_F(SchedulerTest, ARunTheLogicNoLongerHasEnds) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "12:00"}}}}}));
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  TickAt(kMonday, "11:00");
  EXPECT_TRUE(TickAt(kMonday, "12:00").start);
  EXPECT_EQ(Words(), (Lines{"started 100"}));
}

TEST_F(SchedulerTest, T19_EndedBeforeMowing) {
  Make(File());
  RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kUndocking);
  Status(run.run_id, Phase::kEnded, "UNDOCKING_FAILED");
  EXPECT_EQ(Words(), (Lines{"start_failed UNDOCKING_FAILED"}));
  Make(File());
  run = StartAndAccept();
  TickAt(kMonday, "10:01", 59);
  EXPECT_TRUE(Words().empty());
  TickAt(kMonday, "10:02", 1);
  EXPECT_EQ(Words(), (Lines{"start_failed timeout"}));
  // A word of the logic keeps it.
  Make(File());
  run = StartAndAccept();
  TickAt(kMonday, "10:01", 50);
  Status(run.run_id, Phase::kChecking);
  TickAt(kMonday, "10:03", 40);
  EXPECT_TRUE(Words().empty());
}

TEST_F(SchedulerTest, T20_WhyARunWentHome) {
  const std::vector<std::pair<std::pair<std::string, std::string>, std::string>> cases = {
      {{"SCHEDULE", "end"}, "stopped_end"},   {{"SCHEDULE", "pause"}, "stopped_paused"},
      {{"DARK", ""}, "stopped_dark"},         {{"RAIN", ""}, "stopped_rain"},
      {{"JOB_COMPLETE", ""}, ""},             {{"BATTERY_LOW", ""}, ""},
      {{"MANUAL", "pause"}, ""}};
  for (const auto& item : cases) {
    Make(File());
    const RunRequest run = StartAndAccept();
    Status(run.run_id, Phase::kMowing);
    Status(run.run_id, Phase::kEnded, item.first.first, item.first.second);
    Lines expected{"started 100"};
    if (!item.second.empty()) expected.push_back(item.second);
    EXPECT_EQ(Words(), expected) << item.first.first;
    EXPECT_EQ(scheduler_->LogEntries(1)[0]["at"], "10:00");
  }
}

TEST_F(SchedulerTest, OtherRunsAreLeftAlone) {
  Make(File());
  const RunRequest run = StartAndAccept();
  Status("2026-06-15T09:00", Phase::kMowing);
  scheduler_->OnStartAnswer("2026-06-15T09:00", false, "X", nullptr);
  scheduler_->StartFailed("other", "storage");
  EXPECT_TRUE(Words().empty());
  Status(run.run_id, Phase::kMowing);
  EXPECT_EQ(Words(), (Lines{"started 100"}));
  // Also while its own answer is still to come.
  Make(File());
  const Output asked = TickAt(kMonday, "10:00");
  scheduler_->OnStartAnswer("2026-06-15T09:00", false, "X", nullptr);
  EXPECT_TRUE(Words().empty());
  scheduler_->OnStartAnswer(asked.start->run_id, true, "", nullptr);
  Status(asked.start->run_id, Phase::kMowing);
  EXPECT_EQ(Words(), (Lines{"started 100"}));
}

TEST_F(SchedulerTest, OrderOfTheRows) {
  Make(File({{"pause", {{"until", "2026-06-15"}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.clock_ok = false;
  facts.clock_reason = "clock_jump";
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"skip_clock clock_jump"}));
  // Emergency before busy, busy before not docked, not docked before rain, rain before dark, dark before battery.
  facts = Good(At(kMonday, "10:00"));
  facts.emergency = true;
  facts.state = "EMERGENCY";
  facts.docked = false;
  facts.rain_wet = true;
  facts.battery = 1;
  facts.hold = true;
  const std::vector<std::string> expected = {"skip_emergency", "skip_busy EMERGENCY", "skip_not_docked",
                                             "skip_rain", "waiting_battery 1"};
  for (const std::string& word : expected) {
    Make(File());
    Tick(facts);
    EXPECT_EQ(Words(), Lines{word});
    if (word == "skip_emergency") facts.emergency = false;
    if (word == "skip_busy EMERGENCY") facts.state = "IDLE";
    if (word == "skip_not_docked") facts.docked = true;
    if (word == "skip_rain") facts.rain_wet = false;
  }
  // Paused before no area, no area before offline.
  facts = Good(At(kMonday, "10:00"));
  facts.logic_fresh = false;
  facts.areas = {{"a", false}};
  Make(File());
  Tick(facts);
  EXPECT_EQ(Words(), Lines{"skip_no_area"});
}

TEST_F(SchedulerTest, NoStartInTheMinuteThePlanWasSaved) {
  Make(File());
  ASSERT_FALSE(scheduler_->SetSchedule({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"fresh", 1}}}}},
                                       At(kMonday, "10:00", 20)));
  EXPECT_FALSE(TickAt(kMonday, "10:00", 21).start);
  TickAt(kMonday, "12:00");
  EXPECT_TRUE(Words().empty());
  // Other keys do not move it.
  Make(File());
  ASSERT_FALSE(scheduler_->SetSchedule({{"min_battery", 50}}, At(kMonday, "10:00", 20)));
  EXPECT_TRUE(TickAt(kMonday, "10:00", 21).start);
}

TEST_F(SchedulerTest, SummerTimeBegins) {
  const Date sunday{2026, 3, 29};
  ScheduleFile file = File({{"plans", {{{"days", {7}}, {"time", "02:30"}, {"dark", 1}}}}});
  file.changed_at = 0;
  Make(file);
  EXPECT_FALSE(TickAt(sunday, "01:59", 59).start);
  EXPECT_TRUE(Tick(Good(At(sunday, "03:00"))).start);
  EXPECT_EQ(At(sunday, "02:30"), At(sunday, "03:00"));
}

// time and end in the hour the clock skips: both the same moment, over before it began.
// A state file that cannot be read: what began today does not start again, a later plan does.
TEST_F(SchedulerTest, LostMarksStartNothingThatBeganToday) {
  const ScheduleFile file =
      File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "12:00"}}}}});
  scheduler_.emplace(SchedulerStart{file, true, json{{"lost", true}}, nullptr, At(kMonday, "10:00", 30)});
  EXPECT_FALSE(TickAt(kMonday, "10:00", 31).start);
  EXPECT_TRUE(TickAt(kMonday, "12:00").start);
}

TEST_F(SchedulerTest, SummerTimeBeginsWithTheEndInTheSkippedHour) {
  const Date sunday{2026, 3, 29};
  ScheduleFile file = File({{"plans", {{{"days", {7}}, {"time", "02:30"}, {"end", "02:45"}, {"dark", 1}}}}});
  file.changed_at = 0;
  Make(file);
  EXPECT_FALSE(Tick(Good(At(sunday, "03:00"))).start);
  EXPECT_EQ(Words(), (Lines{"skip_end"}));
}

TEST_F(SchedulerTest, SummerTimeEndsFiresOnce) {
  const Date sunday{2026, 10, 25};
  Make(File({{"plans", {{{"days", {7}}, {"time", "02:30"}, {"dark", 1}}}}}));
  const int64_t first = At(sunday, "02:30");
  const Output out = Tick(Good(first));
  ASSERT_TRUE(out.start);
  scheduler_->StartFailed(out.start->run_id, "storage");
  EXPECT_FALSE(Tick(Good(first + 3600)).start);
  EXPECT_FALSE(Tick(Good(first + 3600 + 30)).start);
  EXPECT_EQ(Words(), (Lines{"start_failed storage"}));
}

TEST_F(SchedulerTest, DaysOfThePlan) {
  Make(File({{"plans", {{{"days", {2, 7}}, {"time", "10:00"}}}}}));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_TRUE(TickAt(Date{2026, 6, 16}, "10:00").start);
}

TEST_F(SchedulerTest, NextStart) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {3}}, {"time", "08:00"}}}}}));
  EXPECT_FALSE(scheduler_->NextStart());
  TickAt(kMonday, "09:00");
  EXPECT_EQ(scheduler_->NextStart(), At(kMonday, "10:00"));
  TickAt(kMonday, "11:00");
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 17}, "08:00"));
  // A pause over all areas leaves its days out.
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-17"}}}}, At(kMonday, "11:00")));
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 22}, "10:00"));
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-17"}, {"areas", {"a"}}}}},
                                       At(kMonday, "11:00")));
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 17}, "08:00"));
  Facts facts = Good(At(kMonday, "11:00", 1));
  facts.clock_ok = false;
  Tick(facts);
  EXPECT_FALSE(scheduler_->NextStart());
  ASSERT_FALSE(scheduler_->SetSchedule({{"plans", json::array()}}, At(kMonday, "11:00")));
  TickAt(kMonday, "11:01");
  EXPECT_FALSE(scheduler_->NextStart());
}

TEST_F(SchedulerTest, PauseDuringARunLeavesItsAreasOut) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "b"}}}}}}));
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  scheduler_->TakeOutput();
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"b", "c"}}}}},
                                       At(kMonday, "10:30")));
  Output out = scheduler_->TakeOutput();
  ASSERT_TRUE(out.drop);
  EXPECT_EQ(out.drop->run_id, run.run_id);
  EXPECT_EQ(out.drop->area_ids, (std::vector<std::string>{"b"}));
  EXPECT_TRUE(out.file_changed);
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}}}}, At(kMonday, "10:31")));
  out = scheduler_->TakeOutput();
  ASSERT_TRUE(out.drop);
  EXPECT_TRUE(out.drop->area_ids.empty());
  // A pause from tomorrow on, or none, leaves the run alone.
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", nullptr}}, At(kMonday, "10:32")));
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
}

// Switched off, deleted, moved to another time or all paused while the start is announced: the mower stays.
TEST_F(SchedulerTest, WhatTakesThePlanEndsItsRunBeforeItMows) {
  const json moved = {{"plans", {{{"days", {1}}, {"time", "11:00"}, {"areas", {"a"}}}}}};
  for (const json& change : {json{{"enabled", 0}}, json{{"plans", json::array()}}, moved,
                             json{{"pause", {{"until", "2026-06-15"}}}}}) {
    Make(File());
    const RunRequest run = StartAndAccept();
    Status(run.run_id, Phase::kAnnouncing);
    EXPECT_FALSE(scheduler_->TakeOutput().drop);
    ASSERT_FALSE(scheduler_->SetSchedule(change, At(kMonday, "10:00", 5)));
    const Output out = scheduler_->TakeOutput();
    ASSERT_TRUE(out.drop) << change;
    EXPECT_EQ(out.drop->run_id, run.run_id);
    EXPECT_TRUE(out.drop->area_ids.empty());
    scheduler_->OnDropAnswer(run.run_id, true);
    EXPECT_FALSE(TickAt(kMonday, "10:00", 20).drop) << "taken already";
    Status(run.run_id, Phase::kEnded, "CANCELED", "rpc");
    EXPECT_EQ(Words().back(), "start_canceled rpc");
  }
}

// Off the station the logic takes the end once it mows; switched on again meanwhile, the run goes on.
TEST_F(SchedulerTest, ARunCalledOffOnItsWayOutEndsOnceItMows) {
  for (const bool on_again : {false, true}) {
    Make(File());
    const RunRequest run = StartAndAccept();
    Status(run.run_id, Phase::kUndocking);
    ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "10:01")));
    ASSERT_TRUE(scheduler_->TakeOutput().drop);
    scheduler_->OnDropAnswer(run.run_id, false);
    if (on_again) {
      ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "10:01", 5)));
    }
    scheduler_->TakeOutput();
    Status(run.run_id, Phase::kMowing);
    EXPECT_EQ(scheduler_->TakeOutput().drop.has_value(), !on_again);
  }
}

// STOP while the start is on its way: the logic may take it only after the stop, so the run ends with the answer.
TEST_F(SchedulerTest, AStopBeforeTheAnswerEndsTheRun) {
  for (const bool told_first : {false, true}) {
    Make(File());
    const Output out = TickAt(kMonday, "10:00");
    ASSERT_TRUE(out.start);
    const std::string run_id = out.start->run_id;
    scheduler_->OnRestStop();
    EXPECT_FALSE(scheduler_->TakeOutput().drop) << "the logic does not have it yet";
    // Its state may come before the answer.
    if (told_first) Status(run_id, Phase::kAnnouncing);
    else scheduler_->OnStartAnswer(run_id, true, "", nullptr);
    const Output answered = scheduler_->TakeOutput();
    ASSERT_TRUE(answered.drop);
    EXPECT_EQ(answered.drop->run_id, run_id);
    EXPECT_TRUE(answered.drop->area_ids.empty());
    scheduler_->OnDropAnswer(run_id, false);
    EXPECT_TRUE(TickAt(kMonday, "10:00", 20).drop) << "until the logic takes it";
    scheduler_->OnDropAnswer(run_id, true);
    Status(run_id, Phase::kEnded, "CANCELED", "rpc");
    EXPECT_EQ(Words(), (Lines{"start_canceled rpc"}));
    EXPECT_FALSE(TickAt(kMonday, "10:01").start);
  }
}

// A run that mows goes on when the schedule is switched off or its plan changed.
TEST_F(SchedulerTest, SwitchedOffWhileItMowsTheRunGoesOn) {
  Make(File());
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  scheduler_->TakeOutput();
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "10:30")));
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
  EXPECT_FALSE(TickAt(kMonday, "10:31").drop);
}

// A pause the logic refuses (or that does not reach it) goes again with the next phase of the run, until accepted.
TEST_F(SchedulerTest, ARefusedPauseGoesAgainWithTheNextPhase) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "b"}}}}}}));
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kAnnouncing);
  scheduler_->TakeOutput();
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}},
                                       At(kMonday, "10:00", 5)));
  ASSERT_TRUE(scheduler_->TakeOutput().drop);
  scheduler_->OnDropAnswer(run.run_id, false);
  Status(run.run_id, Phase::kAnnouncing);
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
  Status(run.run_id, Phase::kUndocking);
  const Output again = scheduler_->TakeOutput();
  ASSERT_TRUE(again.drop);
  EXPECT_EQ(again.drop->area_ids, (std::vector<std::string>{"b"}));
  scheduler_->OnDropAnswer(run.run_id, true);
  Status(run.run_id, Phase::kMowing);
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
}

// A pause refused while the run mows goes again after kDropRetry, though no new phase comes.
TEST_F(SchedulerTest, ARefusedPauseGoesAgainWhileTheRunMows) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "b"}}}}}}));
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  Facts mowing = Good(At(kMonday, "10:30"));
  mowing.state = "MOWING";
  Tick(mowing);
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}},
                                       At(kMonday, "10:30")));
  ASSERT_TRUE(scheduler_->TakeOutput().drop);
  scheduler_->OnDropAnswer(run.run_id, false);
  mowing = Good(At(kMonday, "10:30", 5));
  mowing.state = "MOWING";
  EXPECT_FALSE(Tick(mowing).drop);
  mowing = Good(At(kMonday, "10:30", 11));
  mowing.state = "MOWING";
  const Output again = Tick(mowing);
  ASSERT_TRUE(again.drop);
  EXPECT_EQ(again.drop->area_ids, (std::vector<std::string>{"b"}));
}

// The accepted run is kept in the state: after a restart of the schedule a pause still reaches it.
TEST_F(SchedulerTest, TheRunIsKeptOverARestartAndAPauseReachesIt) {
  const ScheduleFile file = File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "b"}}}}}});
  Make(file);
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  const json state = scheduler_->StateJson();
  ASSERT_TRUE(state["run"].is_object());
  Make(file, true, state);
  Facts mowing = Good(At(kMonday, "10:31"));
  mowing.state = "MOWING";
  Tick(mowing);
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}},
                                       At(kMonday, "10:31")));
  const Output out = scheduler_->TakeOutput();
  ASSERT_TRUE(out.drop);
  EXPECT_EQ(out.drop->run_id, run.run_id);
  // Once the run ended the state holds none.
  Status(run.run_id, Phase::kEnded, "DONE");
  EXPECT_TRUE(scheduler_->StateJson()["run"].is_null());
}

// The logic goes on with the run of a plan by itself, after charging, rain or heat: a pause set meanwhile reaches it,
// the log tells its end and no second start.
TEST_F(SchedulerTest, ARunThatGoesOnIsWatchedAgain) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"a", "b"}}}}}}));
  const RunRequest run = StartAndAccept();
  Status(run.run_id, Phase::kMowing);
  Status(run.run_id, Phase::kEnded, "BATTERY_LOW");
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"b"}}}}},
                                       At(kMonday, "11:30")));
  TickAt(kMonday, "12:00");
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
  Status(run.run_id, Phase::kAnnouncing);
  const Output out = scheduler_->TakeOutput();
  ASSERT_TRUE(out.drop);
  EXPECT_EQ(out.drop->run_id, run.run_id);
  EXPECT_EQ(out.drop->area_ids, (std::vector<std::string>{"b"}));
  EXPECT_EQ(scheduler_->StateJson()["run"]["run_id"], run.run_id);
  scheduler_->OnDropAnswer(run.run_id, true);
  Status(run.run_id, Phase::kMowing);
  Status(run.run_id, Phase::kEnded, "RAIN");
  const Lines words = Words();
  EXPECT_EQ(std::count(words.begin(), words.end(), "stopped_rain"), 1);
  EXPECT_EQ(std::count_if(words.begin(), words.end(), [](const auto& w) { return w.rfind("started", 0) == 0; }), 1);
  EXPECT_TRUE(scheduler_->StateJson()["run"].is_null());
}

// While the logic waits to go on with the run of a plan: the schedule switched off, the plan deleted or a pause of all
// ends that wait, asked for again as long as it lasts. A run by hand is not the schedule's.
TEST_F(SchedulerTest, AWaitToGoOnEndsWithItsPlan) {
  const ScheduleFile file = File({{"plans", {{{"days", {1}}, {"time", "10:00"}}}}});
  const std::string run = "2026-06-15T10:00";
  for (const json& change : {json{{"enabled", 0}}, json{{"plans", json::array()}},
                             json{{"pause", {{"until", "2026-06-15"}}}}}) {
    Make(file);
    Facts facts = Good(At(kMonday, "12:00"));
    facts.waiting_run = run;
    EXPECT_FALSE(Tick(facts).drop);
    ASSERT_FALSE(scheduler_->SetSchedule(change, At(kMonday, "12:00"))) << change;
    // At once: the mower may leave the station before the next tick.
    const auto now = scheduler_->TakeOutput().drop;
    ASSERT_TRUE(now) << change;
    EXPECT_EQ(now->run_id, run);
    const auto at = [&](double s, const std::string& waiting) {
      facts.mono += s;
      facts.waiting_run = waiting;
      return Tick(facts).drop;
    };
    EXPECT_FALSE(at(1, "")) << change;
    EXPECT_FALSE(at(1, "continue")) << change;
    const auto drop = at(1, run);
    ASSERT_TRUE(drop) << change;
    EXPECT_EQ(drop->run_id, run);
    EXPECT_TRUE(drop->area_ids.empty());
    EXPECT_FALSE(at(1, run)) << change;
    EXPECT_TRUE(at(kDropRetry, run)) << change;
  }
}

// Refused by a logic whose mower just leaves the station, that end is asked for again until it is taken, the mower
// stands idle or the schedule lets the run go on after all.
TEST_F(SchedulerTest, TheEndOfAWaitRefusedIsAskedForAgain) {
  const std::string run = "2026-06-15T10:00";
  for (const std::string how : {"taken", "idle", "on again"}) {
    Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}}}}));
    Facts facts = Good(At(kMonday, "12:00"));
    facts.waiting_run = run;
    Tick(facts);
    ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "12:00")));
    const auto after = [&](double s) {
      facts.mono += s;
      return Tick(facts).drop;
    };
    ASSERT_TRUE(scheduler_->TakeOutput().drop) << how;
    scheduler_->OnDropAnswer(run, false);
    facts.waiting_run = "";
    facts.state = "UNDOCKING";
    EXPECT_FALSE(after(1)) << how;
    const auto again = after(kDropRetry);
    ASSERT_TRUE(again) << how;
    EXPECT_EQ(again->run_id, run);
    scheduler_->OnDropAnswer(run, how == "taken");
    if (how == "idle") {
      facts.state = "IDLE";
      EXPECT_FALSE(after(1));
      facts.state = "MOWING";
    }
    if (how == "on again") {
      ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "12:00")));
      EXPECT_FALSE(after(1));
      ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "12:00")));
    }
    EXPECT_FALSE(after(2 * kDropRetry)) << how;
  }
}

// A run that goes on and whose wait is over already while the mower leaves the station: the schedule switched off ends
// it like one that starts, once it mows it goes on.
TEST_F(SchedulerTest, ARunThatGoesOnEndsWithItsPlanUntilItMows) {
  const std::string run = "2026-06-15T10:00";
  for (const bool mows : {false, true}) {
    Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}}}}));
    Facts facts = Good(At(kMonday, "12:00"));
    facts.state = "MOWING";
    Tick(facts);
    Status(run, Phase::kUndocking);
    if (mows) Status(run, Phase::kMowing);
    scheduler_->TakeOutput();
    ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "12:00")));
    const auto drop = scheduler_->TakeOutput().drop;
    ASSERT_EQ(drop.has_value(), !mows);
    if (mows) continue;
    EXPECT_EQ(drop->run_id, run);
    EXPECT_TRUE(drop->area_ids.empty());
    // Refused on the way out, asked for again once it mows.
    scheduler_->OnDropAnswer(run, false);
    Status(run, Phase::kMowing);
    EXPECT_TRUE(scheduler_->TakeOutput().drop);
  }
}

// An area paused before does not take the place of that end once the mower mows.
TEST_F(SchedulerTest, TheEndOfAWaitRefusedGoesBeforeAPausedArea) {
  const std::string run = "2026-06-15T10:00";
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}}},
             {"pause", {{"until", "2026-06-15"}, {"areas", {"a"}}}}}));
  Facts facts = Good(At(kMonday, "12:00"));
  facts.areas = {{"a", true}, {"b", true}};
  facts.waiting_run = run;
  Tick(facts);
  scheduler_->OnRunStatus(RunStatus{run, Phase::kChecking, "", ""});
  scheduler_->OnDropAnswer(run, false);
  scheduler_->TakeOutput();
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "12:00")));
  const auto off = scheduler_->TakeOutput().drop;
  ASSERT_TRUE(off);
  EXPECT_TRUE(off->area_ids.empty());
  scheduler_->OnDropAnswer(run, false);
  facts.waiting_run = "";
  facts.state = "MOWING";
  facts.mono += 1;
  Tick(facts);
  scheduler_->OnRunStatus(RunStatus{run, Phase::kMowing, "", ""});
  const auto mowing = scheduler_->TakeOutput().drop;
  ASSERT_TRUE(mowing);
  EXPECT_EQ(mowing->run_id, run);
  EXPECT_TRUE(mowing->area_ids.empty());
}

// Its announcement makes room for a plan that is due, a run already on its way does not.
TEST_F(SchedulerTest, APlanGoesBeforeTheAnnouncementOfARunThatGoesOn) {
  const ScheduleFile file = File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "14:00"}}}}});
  for (const Phase phase : {Phase::kAnnouncing, Phase::kMowing}) {
    Make(file);
    TickAt(kMonday, "13:59", 50);
    Status("2026-06-15T10:00", phase);
    Status("continue", phase);
    const Output out = TickAt(kMonday, "14:00");
    ASSERT_EQ(out.start.has_value(), phase == Phase::kAnnouncing);
    if (phase == Phase::kAnnouncing) {
      EXPECT_EQ(out.start->run_id, "2026-06-15T14:00");
    }
    // The end of the run that made room is not the end of the plan.
    Status("2026-06-15T10:00", Phase::kEnded, "CANCELED", "schedule");
    EXPECT_EQ(scheduler_->StateJson()["handled"]["2026-06-15"].back(), "14:00");
  }
}

// A run by hand that goes on is not one of the schedule, nor is one that ended.
TEST_F(SchedulerTest, OtherRunsAreNotTakenUp) {
  Make(File());
  TickAt(kMonday, "09:00");
  Status("continue", Phase::kAnnouncing);
  Status("2026-06-15T", Phase::kMowing);
  Status("T10:00", Phase::kMowing);
  Status("2026-06-15T10:00", Phase::kEnded, "DONE");
  EXPECT_TRUE(scheduler_->StateJson()["run"].is_null());
}

TEST_F(SchedulerTest, PauseWhileTheStartIsAskedComesWithTheAnswer) {
  Make(File());
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_FALSE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}, {"areas", {"a"}}}}},
                                       At(kMonday, "10:00", 1)));
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
  scheduler_->OnStartAnswer(out.start->run_id, true, "", nullptr);
  const Output answer = scheduler_->TakeOutput();
  ASSERT_TRUE(answer.drop);
  EXPECT_EQ(answer.drop->area_ids, (std::vector<std::string>{"a"}));
}

TEST_F(SchedulerTest, StateAndLogSurviveARestart) {
  Make(File());
  const Output out = TickAt(kMonday, "10:00");
  scheduler_->OnStartAnswer(out.start->run_id, false, "BATTERY_HOT", 61.5);
  const json state = scheduler_->StateJson();
  const json log = scheduler_->LogJson();
  scheduler_.emplace(SchedulerStart{File(), true, state, log, At(kMonday, "10:00", 20)});
  EXPECT_FALSE(TickAt(kMonday, "10:00", 30).start);
  EXPECT_EQ(Words(), (Lines{"start_refused BATTERY_HOT"}));
  EXPECT_EQ(scheduler_->LogJson(), log);
  EXPECT_EQ(log["entries"][0]["more"], 61.5);
  EXPECT_EQ(log["entries"][0]["t"], At(kMonday, "10:00"));
  EXPECT_EQ(log["entries"][0]["at"], "10:00");
  // Marks of days before yesterday fall out; yesterday's plan was missed.
  TickAt(Date{2026, 6, 17}, "09:00");
  EXPECT_EQ(scheduler_->StateJson()["handled"], (json{{"2026-06-16", {"10:00"}}}));
}

TEST_F(SchedulerTest, LogKeepsTheLastHundred) {
  json entries = json::array();
  for (int i = 0; i < 120; ++i) entries.push_back({{"t", i}, {"what", "skip_rain"}, {"detail", nullptr}});
  entries.push_back({{"what", "no time"}});
  scheduler_.emplace(SchedulerStart{File(), true, nullptr, json{{"schema", 1}, {"entries", entries}}, 0});
  const json kept = scheduler_->LogEntries(kLogEntries);
  ASSERT_EQ(kept.size(), kLogEntries);
  EXPECT_EQ(kept[0]["t"], 20);
  EXPECT_EQ(scheduler_->LogEntries(2).size(), 2u);
  EXPECT_EQ(scheduler_->LogEntries(2)[1]["t"], 119);
}

TEST_F(SchedulerTest, EveryDecisionIsStoredOnce) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.emergency = true;
  Output out = Tick(facts);
  EXPECT_TRUE(out.state_changed);
  EXPECT_TRUE(out.log_changed);
  facts.wall += 1;
  out = Tick(facts);
  EXPECT_FALSE(out.state_changed);
  EXPECT_FALSE(out.log_changed);
  // A new day prunes the marks of the day before yesterday.
  TickAt(Date{2026, 6, 17}, "09:00");
  EXPECT_TRUE(TickAt(Date{2026, 6, 17}, "09:00", 1).state_changed == false);
  Make(File(), true, json{{"schema", 1}, {"handled", {{"2026-06-10", {"10:00"}}}}, {"waiting", nullptr}});
  EXPECT_TRUE(TickAt(kMonday, "09:00").state_changed);
  EXPECT_EQ(scheduler_->StateJson()["handled"], json::object());
}

TEST_F(SchedulerTest, WindowEdges) {
  Make(File());
  // The first second after the window: missed, not started.
  EXPECT_FALSE(TickAt(kMonday, "10:01").start);
  EXPECT_EQ(Words(), (Lines{"skip_missed"}));
  // A plan saved in the very second of its time does not fire, and is not missed either.
  Make(File());
  ASSERT_FALSE(scheduler_->SetSchedule({{"plans", {{{"days", {1}}, {"time", "10:00"}}}}}, At(kMonday, "10:00")));
  EXPECT_FALSE(TickAt(kMonday, "10:00").start);
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 22}, "10:00"));
  TickAt(kMonday, "10:01");
  EXPECT_TRUE(Words().empty());
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 22}, "10:00"));
}

TEST_F(SchedulerTest, NextStartEdges) {
  Make(File());
  TickAt(kMonday, "10:00", 59);
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "09:00")));
  EXPECT_FALSE(scheduler_->NextStart());
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.clock_ok = false;
  Tick(facts);
  TickAt(kMonday, "10:00", 20);
  EXPECT_EQ(scheduler_->NextStart(), At(Date{2026, 6, 16}, "10:00"));
  // A plan whose window has just passed is no longer next.
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "11:00"}}}}}));
  facts = Good(At(kMonday, "10:00"));
  facts.logic_fresh = false;
  Tick(facts);
  EXPECT_EQ(scheduler_->NextStart(), At(kMonday, "10:00"));
  facts.wall = At(kMonday, "10:01");
  Tick(facts);
  EXPECT_EQ(scheduler_->NextStart(), At(kMonday, "11:00"));
}

TEST_F(SchedulerTest, ClockSkipsOnTwoDaysAreTwo) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.clock_ok = false;
  facts.clock_reason = "gnss_mismatch";
  Tick(facts);
  facts.wall = At(Date{2026, 6, 16}, "10:00");
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"skip_clock gnss_mismatch", "skip_clock gnss_mismatch"}));
}

TEST_F(SchedulerTest, ClockSkipBeforeMidnightIsNotMissedAfterIt) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:59"}, {"dark", 1}}}}}));
  Facts facts = Good(At(kMonday, "23:59"));
  facts.clock_ok = false;
  facts.clock_reason = "never_synced";
  Tick(facts);
  TickAt(Date{2026, 6, 16}, "00:05");
  EXPECT_EQ(Words(), (Lines{"skip_clock never_synced"}));
  EXPECT_EQ(scheduler_->StateJson()["handled"]["2026-06-15"], json({"23:59"}));
}

TEST_F(SchedulerTest, WaitEndsOnAnUnsafeClockOrSilentLogic) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:10");
  facts.clock_ok = false;
  facts.clock_reason = "clock_jump";
  EXPECT_TRUE(Tick(facts).state_changed);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_clock clock_jump"}));
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
  Make(File());
  facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:10");
  facts.logic_fresh = false;
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_offline"}));
}

TEST_F(SchedulerTest, WaitEndsOnASkipOfItsOwn) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:10");
  facts.emergency = true;
  EXPECT_TRUE(Tick(facts).state_changed);
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
  facts.wall += 1;
  facts.emergency = false;
  facts.battery = 100;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_emergency"}));
}

TEST_F(SchedulerTest, WaitEndsForTheNextPlanEvenIfThatOneIsSkipped) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:30"}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:30");
  facts.emergency = true;
  Tick(facts);
  facts.wall += 1;
  facts.emergency = false;
  facts.battery = 100;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_battery 60", "skip_emergency"}));
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
}

TEST_F(SchedulerTest, WaitFromBatteryToHoldIsStored) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall += 600;
  facts.battery = 90;
  facts.hold = true;
  EXPECT_TRUE(Tick(facts).state_changed);
}

TEST_F(SchedulerTest, WaitOverWhenTheWeatherIsAsked) {
  Make(File({{"skip_forecast", 1}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall += 600;
  facts.battery = 90;
  const Output out = Tick(facts);
  EXPECT_TRUE(out.weather);
  EXPECT_TRUE(out.state_changed);
  EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
}

TEST_F(SchedulerTest, ADuePlanWaitsWhileTheWeatherIsAsked) {
  Make(File({{"skip_forecast", 1},
             {"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:30"}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  facts.wall = At(kMonday, "10:29", 55);
  facts.battery = 90;
  const Output asked = Tick(facts);
  ASSERT_TRUE(asked.weather);
  facts.wall = At(kMonday, "10:30");
  EXPECT_FALSE(Tick(facts).weather);
  Weather weather;
  weather.id = asked.weather->id;
  weather.ok = true;
  weather.has_rain = true;
  weather.rain_hour_mm = {0.0};
  scheduler_->OnWeather(weather);
  facts.wall += 1;
  const Output started = Tick(facts);
  ASSERT_TRUE(started.start);
  EXPECT_EQ(started.start->run_id, "2026-06-15T10:00");
  EXPECT_EQ(Words(), (Lines{"waiting_battery 60", "skip_busy NONE"}));
}

TEST_F(SchedulerTest, WeatherEdges) {
  Make(File({{"skip_cold", 1}}));
  Output out = TickAt(kMonday, "10:00");
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.age_s = kWeatherMaxAge;
  weather.has_temp = true;
  weather.temp_c = 5;
  scheduler_->OnWeather(weather);
  EXPECT_TRUE(TickAt(kMonday, "10:00", 1).start);
  EXPECT_TRUE(Words().empty());
}

TEST_F(SchedulerTest, NoPositionForTheWeatherBothUnknown) {
  Make(File({{"skip_forecast", 1}, {"skip_cold", 1}, {"plans", {{{"days", {1}}, {"time", "10:00"}, {"dark", 1}}}}}));
  Facts facts = Good(At(kMonday, "10:00"));
  facts.longitude.reset();
  EXPECT_TRUE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown forecast", "weather_unknown cold"}));
}

TEST_F(SchedulerTest, AfterTheWeather) {
  // The plan is gone.
  Make(File({{"skip_cold", 1}}));
  Output out = TickAt(kMonday, "10:00");
  ASSERT_FALSE(scheduler_->SetSchedule({{"plans", json::array()}}, At(kMonday, "10:00", 5)));
  EXPECT_FALSE(TickAt(kMonday, "10:00", 15).start);
  EXPECT_EQ(Words(), (Lines{"skip_gone"}));
  EXPECT_FALSE(TickAt(kMonday, "10:00", 16).start);
  EXPECT_EQ(Words(), (Lines{"skip_gone"}));
  // The clock became unsafe.
  Make(File({{"skip_cold", 1}}));
  TickAt(kMonday, "10:00");
  Facts facts = Good(At(kMonday, "10:00", 15));
  facts.clock_ok = false;
  facts.clock_reason = "clock_jump";
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown cold", "skip_clock clock_jump"}));
  // The logic went silent.
  Make(File({{"skip_cold", 1}}));
  TickAt(kMonday, "10:00");
  facts = Good(At(kMonday, "10:00", 15));
  facts.logic_fresh = false;
  EXPECT_FALSE(Tick(facts).start);
  EXPECT_EQ(Words(), (Lines{"weather_unknown cold", "skip_offline"}));
}

TEST_F(SchedulerTest, SwitchedOffWhileTheWeatherIsAsked) {
  Make(File({{"skip_cold", 1}}));
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 0}}, At(kMonday, "10:00", 2)));
  TickAt(kMonday, "10:00", 3);
  ASSERT_FALSE(scheduler_->SetSchedule({{"enabled", 1}}, At(kMonday, "10:00", 4)));
  Weather weather;
  weather.id = out.weather->id;
  weather.ok = true;
  weather.has_temp = true;
  weather.temp_c = 20;
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:00", 5).start);
  EXPECT_TRUE(Words().empty());
}

TEST_F(SchedulerTest, TheRequestCarriesThePlan) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}, {"fresh", 1}, {"angle_offset_deg", 30}}}}}));
  const Output out = TickAt(kMonday, "10:00");
  ASSERT_TRUE(out.start);
  EXPECT_TRUE(out.start->restart);
  EXPECT_EQ(out.start->angle_offset_deg, 30.0);
}

TEST_F(SchedulerTest, AnswersInAnOddOrder) {
  // The silence counts from the answer.
  Make(File());
  Output out = TickAt(kMonday, "10:00");
  TickAt(kMonday, "10:01", 50);
  scheduler_->OnStartAnswer(out.start->run_id, true, "", nullptr);
  TickAt(kMonday, "10:03");
  EXPECT_TRUE(Words().empty());
  // A status means taken: a refusal after it is left alone.
  Make(File());
  out = TickAt(kMonday, "10:00");
  Status(out.start->run_id, Phase::kAnnouncing);
  scheduler_->OnStartAnswer(out.start->run_id, false, "BUSY", nullptr);
  EXPECT_TRUE(Words().empty());
  // A refusal ends the run: the next plan is not busy.
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:01"}}}}}));
  out = TickAt(kMonday, "10:00");
  scheduler_->OnStartAnswer(out.start->run_id, false, "BUSY", nullptr);
  scheduler_->OnStartAnswer(out.start->run_id, true, "", nullptr);
  EXPECT_TRUE(TickAt(kMonday, "10:01").start);
  // So does the end of a run, and a silence.
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:03"}}}}}));
  out = TickAt(kMonday, "10:00");
  TickAt(kMonday, "10:02", 1);
  EXPECT_TRUE(TickAt(kMonday, "10:03").start);
  Make(File({{"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:01"}}}}}));
  out = TickAt(kMonday, "10:00");
  Status(out.start->run_id, Phase::kEnded, "DARK");
  EXPECT_EQ(Words(), (Lines{"start_failed DARK"}));
  EXPECT_TRUE(TickAt(kMonday, "10:01").start);
}

TEST_F(SchedulerTest, ExactlyTheSilenceIsNoFailure) {
  Make(File());
  StartAndAccept();
  TickAt(kMonday, "10:02");
  EXPECT_TRUE(Words().empty());
}

TEST_F(SchedulerTest, ChangesMarkTheFile) {
  Make(File());
  EXPECT_TRUE(scheduler_->SetSchedule({{"min_temp", 4}}, 0));
  EXPECT_FALSE(scheduler_->TakeOutput().file_changed);
  EXPECT_TRUE(scheduler_->SetLeftovers({{"enabled", 1}}));
  EXPECT_FALSE(scheduler_->TakeOutput().file_changed);
  EXPECT_FALSE(scheduler_->SetLeftovers({{"min_m2", 3}}));
  EXPECT_TRUE(scheduler_->TakeOutput().file_changed);
  EXPECT_EQ(scheduler_->file().leftovers.min_m2, 3.0);
  // A refused change leaves a run alone.
  StartAndAccept();
  scheduler_->TakeOutput();
  EXPECT_TRUE(scheduler_->SetSchedule({{"pause", {{"until", "2026-06-15"}}}, {"min_temp", 4}}, At(kMonday, "10:01")));
  EXPECT_FALSE(scheduler_->TakeOutput().drop);
}

TEST_F(SchedulerTest, LogStaysAtAHundred) {
  json entries = json::array();
  for (int i = 0; i < 100; ++i) entries.push_back({{"t", i}, {"what", "skip_rain"}});
  scheduler_.emplace(SchedulerStart{File(), true, nullptr, json{{"schema", 1}, {"entries", entries}}, 0});
  Facts facts = Good(At(kMonday, "10:00"));
  facts.emergency = true;
  Tick(facts);
  const json kept = scheduler_->LogEntries(kLogEntries);
  ASSERT_EQ(kept.size(), kLogEntries);
  EXPECT_EQ(kept[0]["t"], 1);
  EXPECT_EQ(kept[99]["what"], "skip_emergency");
}

json Entries(int64_t from, int count) {
  json entries = json::array();
  for (int64_t t = from; t < from + count; ++t) {
    entries.push_back(EntryToJson({t, "skip_missed", nullptr, nullptr, "10:00"}));
  }
  return entries;
}

TEST(FirstUnnoticed, AllAfterAnEmptyLog) {
  // Three entries in one step after an empty log: all three are told.
  const json entries = Entries(1, 3);
  EXPECT_EQ(entries.size() - FirstUnnoticed(entries, nullptr), 3u);
  EXPECT_EQ(FirstUnnoticed(json::array(), nullptr), 0u);
}

TEST(FirstUnnoticed, ThoseAfterTheLastTold) {
  const json entries = Entries(1, 5);
  EXPECT_EQ(FirstUnnoticed(entries, entries[1]), 2u);
  EXPECT_EQ(FirstUnnoticed(entries, entries[4]), 5u);
}

TEST(FirstUnnoticed, AllWhenTheLastToldWasCut) {
  // More came than the log keeps: every entry it still has came after the last one told.
  const json entries = Entries(2, static_cast<int>(kLogEntries));
  EXPECT_EQ(FirstUnnoticed(entries, Entries(1, 1)[0]), 0u);
}

TEST_F(SchedulerTest, StoredTextsOnlyAsWritten) {
  const json entry = {{"t", 5}, {"what", "skip_rain"}};
  const auto log_size = [&](const json& log) {
    scheduler_.emplace(SchedulerStart{File(), true, nullptr, log, 0});
    return scheduler_->LogEntries(kLogEntries).size();
  };
  EXPECT_EQ(log_size(json{{"schema", 1}, {"entries", {entry}}}), 1u);
  EXPECT_EQ(log_size(json{{"entries", {entry}}}), 0u);
  EXPECT_EQ(log_size(json{{"schema", 1}}), 0u);
  EXPECT_EQ(log_size(json{{"schema", 1}, {"entries", entry}}), 0u);
  EXPECT_EQ(log_size(json::array({entry})), 0u);
  EXPECT_EQ(log_size(json{{"schema", 1}, {"entries", {{{"t", 5}}, {{"what", "x"}}, 3, {{"t", "5"}, {"what", "x"}}}}}),
            0u);
  const auto handled = [&](const json& state) {
    scheduler_.emplace(SchedulerStart{File(), true, state, nullptr, 0});
    return scheduler_->StateJson()["handled"];
  };
  EXPECT_EQ(handled(json{{"schema", 1}, {"handled", {{"2026-06-15", {"10:00", "25:00", 3}}}}}),
            (json{{"2026-06-15", {"10:00"}}}));
  EXPECT_EQ(handled(json{{"handled", {{"2026-06-15", {"10:00"}}}}}), json::object());
  EXPECT_EQ(handled(json{{"schema", 1}, {"handled", json::array()}}), json::object());
  EXPECT_EQ(handled(json{{"schema", 1}, {"handled", {{"2026-02-30", {"10:00"}}, {"2026-06-16", "10:00"}}}}),
            json::object());
  const auto missed = [&](const json& waiting) {
    scheduler_.emplace(SchedulerStart{File(), true, json{{"schema", 1}, {"waiting", waiting}}, nullptr, 0});
    return Words().size();
  };
  EXPECT_EQ(missed(json{{"date", "2026-06-15"}, {"time", "10:00"}, {"kind", "hold"}}), 1u);
  EXPECT_EQ(missed(json{{"date", "2026-06-15"}}), 0u);
  EXPECT_EQ(missed(json{{"time", 600}}), 0u);
  EXPECT_EQ(missed("10:00"), 0u);
}

TEST_F(SchedulerTest, EveryWeatherRequestHasItsOwnId) {
  Make(File({{"skip_cold", 1}, {"plans", {{{"days", {1}}, {"time", "10:00"}}, {{"days", {1}}, {"time", "10:01"}}}}}));
  const Output first = TickAt(kMonday, "10:00");
  TickAt(kMonday, "10:00", 15);
  scheduler_->StartFailed("2026-06-15T10:00", "storage");
  const Output second = TickAt(kMonday, "10:01");
  ASSERT_TRUE(first.weather && second.weather);
  EXPECT_NE(first.weather->id, second.weather->id);
  Weather weather;
  weather.id = first.weather->id;
  weather.ok = true;
  weather.has_temp = true;
  weather.temp_c = 20;
  scheduler_->OnWeather(weather);
  EXPECT_FALSE(TickAt(kMonday, "10:01", 1).start);
}

TEST_F(SchedulerTest, T5_EndAfterMidnightWhileWaiting) {
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:00"}, {"end", "00:30"}, {"dark", 1}}}}}));
  Facts facts = Good(At(kMonday, "23:00"));
  facts.battery = 50;
  Tick(facts);
  facts.wall = At(Date{2026, 6, 16}, "00:29", 59);
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 50"}));
  facts.wall = At(Date{2026, 6, 16}, "00:30");
  Tick(facts);
  EXPECT_EQ(Words(), (Lines{"waiting_battery 50", "skip_end"}));
}

// mowbite/schedule/ready: the word the log would write for the next plan, with the states of now.
TEST_F(SchedulerTest, ReadyNothingWithoutAStartToCome) {
  Make(File());
  EXPECT_FALSE(scheduler_->ReadyNow());
  Make(File(), false);
  TickAt(kMonday, "09:00");
  EXPECT_FALSE(scheduler_->ReadyNow());
  Make(File({{"enabled", 0}}));
  TickAt(kMonday, "09:00");
  EXPECT_FALSE(scheduler_->ReadyNow());
  Make(File({{"plans", json::array()}}));
  TickAt(kMonday, "09:00");
  EXPECT_FALSE(scheduler_->ReadyNow());
  Facts facts = Good(At(kMonday, "09:00"));
  facts.clock_ok = false;
  Tick(facts);
  EXPECT_FALSE(scheduler_->ReadyNow());
}

TEST_F(SchedulerTest, ReadyWordOfEachRowWithoutLogOrWait) {
  const auto ready = [this](const Facts& facts, const json& extra = json::object()) {
    Make(File(extra));
    Tick(facts);
    EXPECT_TRUE(Words().empty());
    EXPECT_TRUE(scheduler_->StateJson()["waiting"].is_null());
    const std::optional<Ready> value = scheduler_->ReadyNow();
    return value ? value->reason + (value->ok ? " ok" : "") : std::string("none");
  };
  const Facts good = Good(At(kMonday, "09:00"));
  EXPECT_EQ(ready(good), " ok");
  Facts facts = good;
  facts.clock_ok = false;
  facts.clock_reason = "never_synced";
  EXPECT_EQ(ready(facts), "skip_clock");
  EXPECT_EQ(ready(good, {{"pause", {{"until", "2026-06-15"}, {"areas", {"a", "b"}}}}}), "skip_paused");
  EXPECT_EQ(ready(good, {{"plans", {{{"days", {1}}, {"time", "10:00"}, {"areas", {"x", "c"}}}}}}), "skip_no_area");
  facts = good;
  facts.logic_fresh = false;
  EXPECT_EQ(ready(facts), "skip_offline");
  facts = good;
  facts.emergency = true;
  EXPECT_EQ(ready(facts), "skip_emergency");
  facts = good;
  facts.state = "MOWING";
  EXPECT_EQ(ready(facts), "skip_busy");
  facts = good;
  facts.docked = false;
  EXPECT_EQ(ready(facts), "skip_not_docked");
  facts = good;
  facts.rain_wet = true;
  EXPECT_EQ(ready(facts), "skip_rain");
  facts = good;
  facts.latitude.reset();
  EXPECT_EQ(ready(facts), "skip_no_position");
  EXPECT_EQ(ready(facts, {{"plans", {{{"days", {1}}, {"time", "10:00"}, {"dark", 1}}}}}), " ok");
  facts = good;
  facts.battery = 60;
  EXPECT_EQ(ready(facts), "waiting_battery");
  facts = good;
  facts.hold = true;
  EXPECT_EQ(ready(facts), "waiting_hold");
}

TEST_F(SchedulerTest, ReadyLooksAtTheSunAtTheTimeOfThePlan) {
  Make(File());
  TickAt(kMonday, "02:00");
  ASSERT_TRUE(scheduler_->ReadyNow());
  EXPECT_TRUE(scheduler_->ReadyNow()->ok);
  Make(File({{"plans", {{{"days", {1}}, {"time", "23:00"}}}}}));
  TickAt(kMonday, "12:00");
  ASSERT_TRUE(scheduler_->ReadyNow());
  EXPECT_EQ(scheduler_->ReadyNow()->reason, "skip_dark");
}

TEST_F(SchedulerTest, ReadyWhileAPlanWaitsOrStarts) {
  Make(File());
  Facts facts = Good(At(kMonday, "10:00"));
  facts.battery = 60;
  Tick(facts);
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{false, "waiting_battery"}));
  facts.battery = 90;
  facts.hold = true;
  facts.wall = At(kMonday, "10:01");
  Tick(facts);
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{false, "waiting_hold"}));
  facts.hold = false;
  facts.wall = At(kMonday, "10:02");
  const Output out = Tick(facts);
  ASSERT_TRUE(out.start);
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{true, ""}));
  scheduler_->OnStartAnswer(out.start->run_id, true, "", nullptr);
  Status(out.start->run_id, Phase::kAnnouncing);
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{true, ""}));
  Status(out.start->run_id, Phase::kMowing);
  facts.state = "MOWING";
  facts.docked = false;
  facts.wall = At(kMonday, "10:03");
  Tick(facts);
  // The next plan, tomorrow, while this one mows.
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{false, "skip_busy"}));
}

TEST_F(SchedulerTest, ReadyWhileTheWeatherIsAsked) {
  Make(File({{"skip_forecast", 1}}));
  ASSERT_TRUE(TickAt(kMonday, "10:00").weather);
  EXPECT_EQ(scheduler_->ReadyNow(), (Ready{true, ""}));
}

}  // namespace
}  // namespace mowbite_schedule
