#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "mowbite_time/quiet.h"
#include "mowbite_time/sun.h"

namespace mowbite_time {
namespace {

using Json = nlohmann::ordered_json;

constexpr char kBerlin[] = "CET-1CEST,M3.5.0,M10.5.0/3";

int64_t Utc(int year, int month, int day, int hour, int minute) {
  return DaysFromDate(Date{year, month, day}) * 86400 + hour * 3600 + minute * 60;
}

QuietFacts Facts() {
  std::string reason;
  QuietFacts facts;
  facts.tz = *TimeZone::Parse(kBerlin, &reason);
  facts.clock_ok = true;
  facts.latitude = 52.5;
  facts.longitude = 13.4;
  return facts;
}

std::string Problem(const std::string& text) {
  QuietProblem problem;
  if (QuietTimeFromJson(Json::parse(text), &problem)) return "taken";
  const Json data = QuietProblemData(problem);
  return data["field"].get<std::string>() + " " + data["reason"].get<std::string>();
}

QuietTime Hours(const std::string& from, const std::string& to, bool always = false) {
  QuietProblem problem;
  const auto quiet = QuietTimeFromJson(
      Json{{"mode", "time"}, {"from", from}, {"to", to}, {"scope", always ? "always" : "standing"}}, &problem);
  EXPECT_TRUE(quiet) << problem.field << " " << problem.reason;
  return quiet.value_or(QuietTime{});
}

TEST(Quiet, ReadsWhatItNeedsAndKeepsDefaultsForTheRest) {
  QuietProblem problem;
  const auto never = QuietTimeFromJson(Json{{"mode", "never"}}, &problem);
  ASSERT_TRUE(never);
  EXPECT_EQ(*never, QuietTime{});
  Json out = Json::object();
  QuietTimeToJson(Hours("21:30", "06:15", true), &out);
  EXPECT_EQ(out, Json::parse(R"({"mode":"time","from":"21:30","to":"06:15","scope":"always"})"));
  // Outside mode time a from that is no time keeps its default.
  const auto dark = QuietTimeFromJson(Json{{"mode", "dark"}, {"from", ""}, {"to", 7}}, &problem);
  ASSERT_TRUE(dark);
  EXPECT_EQ(dark->from, 22 * 60);
  EXPECT_EQ(dark->to, 7 * 60);
}

TEST(Quiet, RefusesWithTheFieldAndWhy) {
  EXPECT_EQ(Problem("[]"), "quiet value");
  EXPECT_EQ(Problem("{}"), "quiet.mode missing");
  EXPECT_EQ(Problem(R"({"mode":"off"})"), "quiet.mode value");
  EXPECT_EQ(Problem(R"({"mode":1})"), "quiet.mode value");
  EXPECT_EQ(Problem(R"({"mode":"time","to":"07:00"})"), "quiet.from missing");
  EXPECT_EQ(Problem(R"({"mode":"time","from":"7:00","to":"08:00"})"), "quiet.from time");
  EXPECT_EQ(Problem(R"({"mode":"time","from":"22:00","to":"24:00"})"), "quiet.to time");
  EXPECT_EQ(Problem(R"({"mode":"time","from":"22:00","to":"22:00"})"), "quiet.to same");
  EXPECT_EQ(Problem(R"({"mode":"never","scope":"moving"})"), "quiet.scope value");
  EXPECT_EQ(Problem(R"({"mode":"never","scope":true})"), "quiet.scope value");
}

TEST(Quiet, HoursOverMidnightInTheTimeZoneOfTheSchedule) {
  const QuietTime quiet = Hours("22:00", "07:00");
  // 23:00 in Berlin in winter is 22:00 UTC.
  const QuietState night = QuietAt(quiet, Facts(), Utc(2026, 12, 5, 22, 0));
  EXPECT_TRUE(night.now);
  EXPECT_EQ(night.next, Utc(2026, 12, 6, 6, 0));
  EXPECT_TRUE(night.off_reason.empty());
  const QuietState day = QuietAt(quiet, Facts(), Utc(2026, 12, 5, 11, 0));
  EXPECT_FALSE(day.now);
  EXPECT_EQ(day.next, Utc(2026, 12, 5, 21, 0));
  // The start itself is quiet, the end is not.
  EXPECT_TRUE(QuietAt(quiet, Facts(), Utc(2026, 12, 5, 21, 0)).now);
  EXPECT_FALSE(QuietAt(quiet, Facts(), Utc(2026, 12, 6, 6, 0)).now);
  // Within one day, and in summer time.
  const QuietState summer = QuietAt(Hours("01:00", "05:00"), Facts(), Utc(2026, 7, 1, 1, 0));
  EXPECT_TRUE(summer.now);
  EXPECT_EQ(summer.next, Utc(2026, 7, 1, 3, 0));
}

TEST(Quiet, NeverWithoutASafeClockAndDarkNotWithoutADatum) {
  EXPECT_EQ(QuietAt(QuietTime{}, Facts(), Utc(2026, 12, 5, 22, 0)).next, std::nullopt);
  QuietFacts unsafe = Facts();
  unsafe.clock_ok = false;
  const QuietState state = QuietAt(Hours("22:00", "07:00"), unsafe, Utc(2026, 12, 5, 22, 0));
  EXPECT_FALSE(state.now);
  EXPECT_EQ(state.next, std::nullopt);
  EXPECT_EQ(state.off_reason, "clock_unsafe");
  QuietFacts nowhere = Facts();
  nowhere.latitude.reset();
  QuietTime dark;
  dark.mode = QuietMode::kDark;
  EXPECT_EQ(QuietAt(dark, nowhere, Utc(2026, 12, 5, 22, 0)).off_reason, "no_datum");
  // Hours need no place.
  EXPECT_TRUE(QuietAt(Hours("22:00", "07:00"), nowhere, Utc(2026, 12, 5, 22, 0)).now);
}

TEST(Quiet, DarkFromSunsetToSunriseAsTheScheduleHasThem) {
  QuietTime dark;
  dark.mode = QuietMode::kDark;
  const QuietFacts facts = Facts();
  const auto day = SunOfLocalDay(facts.tz, Date{2026, 12, 5}, 52.5, 13.4);
  ASSERT_TRUE(day.rise && day.set);
  const QuietState noon = QuietAt(dark, facts, Utc(2026, 12, 5, 11, 0));
  EXPECT_FALSE(noon.now);
  EXPECT_EQ(noon.next, std::llround(*day.set));
  const QuietState night = QuietAt(dark, facts, std::llround(*day.set) + 60);
  EXPECT_TRUE(night.now);
  ASSERT_TRUE(night.next);
  EXPECT_GT(*night.next, Utc(2026, 12, 6, 6, 0));
  EXPECT_LT(*night.next, Utc(2026, 12, 6, 8, 0));
}

TEST(Quiet, AMowerStandsIdleWithoutASubStateOrPaused) {
  EXPECT_TRUE(Standing("IDLE", ""));
  EXPECT_TRUE(Standing("PAUSED", ""));
  EXPECT_FALSE(Standing("IDLE", "DRIVING"));
  EXPECT_FALSE(Standing("MOWING", ""));
  EXPECT_FALSE(Standing("DOCKING", ""));
  EXPECT_FALSE(Standing("UNDOCKING", ""));
  EXPECT_FALSE(Standing("AREA_RECORDING", "RECORDING"));
}

TEST(Quiet, TheClockTellsWhetherItHoldsAndAlwaysHasNowAndNext) {
  QuietClock clock;
  Json out = Json::object();
  clock.StatusToJson(&out);
  EXPECT_EQ(out, Json::parse(R"({"quiet_now":false,"quiet_next":null})"));
  const QuietTime night = Hours("22:00", "07:00");
  clock.Update(night, Facts(), Utc(2026, 12, 5, 22, 0));
  EXPECT_TRUE(clock.Holds(night, "IDLE", ""));
  EXPECT_FALSE(clock.Holds(night, "MOWING", ""));
  EXPECT_TRUE(clock.Holds(Hours("22:00", "07:00", true), "MOWING", ""));
  out = Json::object();
  clock.StatusToJson(&out);
  EXPECT_EQ(out, (Json{{"quiet_now", true}, {"quiet_next", Utc(2026, 12, 6, 6, 0)}}));
  // A new quiet time is looked at with the facts the clock has.
  clock.Update(QuietTime{});
  EXPECT_FALSE(clock.Holds(night, "IDLE", ""));
  QuietTime dark;
  dark.mode = QuietMode::kDark;
  QuietFacts nowhere = Facts();
  nowhere.latitude.reset();
  clock.Update(dark, nowhere, Utc(2026, 12, 5, 22, 0));
  out = Json::object();
  clock.StatusToJson(&out);
  EXPECT_EQ(out, Json::parse(R"({"quiet_now":false,"quiet_off_reason":"no_datum","quiet_next":null})"));
}

TEST(Quiet, ChoicesAndPercentsOfTheirOwn) {
  QuietProblem problem;
  const Json q = Json::parse(R"({"effect":"dim","level":0,"warnings":3})");
  EXPECT_EQ(QuietChoice(q, "effect", {"off", "dim"}, "off", &problem), "dim");
  EXPECT_EQ(QuietChoice(q, "missing", {"off", "dim"}, "off", &problem), "off");
  EXPECT_FALSE(QuietChoice(q, "warnings", {"keep", "quiet"}, "keep", &problem));
  EXPECT_EQ(problem.field + " " + problem.reason, "warnings value");
  EXPECT_EQ(QuietPercent(q, "brightness", 30, &problem), 30);
  EXPECT_FALSE(QuietPercent(q, "level", 30, &problem));
  EXPECT_EQ(problem.field + " " + problem.reason, "level value");
}

}  // namespace
}  // namespace mowbite_time
