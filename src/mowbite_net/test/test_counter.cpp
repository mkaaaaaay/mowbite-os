#include <gtest/gtest.h>

#include <set>
#include <string>

#include "mowbite_net/counter.h"

using namespace mowbite_net;

namespace {

const std::string kId(32, 'a');

std::string FixedId() {
  return kId;
}

}  // namespace

TEST(Counter, ReportsOnceADayFromTheStart) {
  CountState state;
  const auto first = CountReport(&state, "2026-12-10", FixedId, "tron", "fa3ea927", "", "");
  ASSERT_TRUE(first);
  EXPECT_EQ(json::parse(*first), (json{{"id", kId}, {"system", "mowbite-os"}, {"platform", "tron"},
                                        {"version", "fa3ea927"}, {"channel", "unknown"}, {"app", ""}}));
  EXPECT_EQ(state.day, "2026-12-10");
  // A clock not set yet reports nothing and keeps the day.
  EXPECT_FALSE(CountReport(&state, "", FixedId, "tron", "fa3ea927", "", ""));
  EXPECT_EQ(state.day, "2026-12-10");
  EXPECT_FALSE(CountReport(&state, "2026-12-10", FixedId, "tron", "fa3ea927", "", ""));
  // The next day with the same id.
  state.id = std::string(32, 'b');
  const auto next = CountReport(&state, "2026-12-11", FixedId, "tron", "fa3ea927", "preview", "");
  ASSERT_TRUE(next);
  EXPECT_EQ(json::parse(*next)["id"], std::string(32, 'b'));
  EXPECT_EQ(json::parse(*next)["channel"], "preview");
}

TEST(Counter, ValuesThatDoNotFitGoAsUnknown) {
  CountState state;
  const auto body = CountReport(&state, "2026-12-10", FixedId, "Tron 1", "fa3e 927", "pre view", "");
  ASSERT_TRUE(body);
  const json report = json::parse(*body);
  EXPECT_EQ(report["platform"], "unknown");
  EXPECT_EQ(report["version"], "unknown");
  EXPECT_EQ(report["channel"], "unknown");
  state.day.clear();
  EXPECT_EQ(json::parse(*CountReport(&state, "x", FixedId, "", std::string(41, '1'), "", ""))["version"], "unknown");
  EXPECT_LE(body->size(), 512u);
}

TEST(Counter, TheAppGoesWithItsVersion) {
  CountState state;
  EXPECT_EQ(json::parse(*CountReport(&state, "2026-12-10", FixedId, "tron", "v", "stable", "1.5.0-preview.25"))["app"],
            "1.5.0-preview.25");
  state.day.clear();
  EXPECT_EQ(json::parse(*CountReport(&state, "2026-12-10", FixedId, "tron", "v", "stable", "1.5 beta"))["app"],
            "unknown");
  EXPECT_EQ(AppVersion(R"({"version":"1.5.0-preview.25","level":6})"), "1.5.0-preview.25");
  EXPECT_EQ(AppVersion(R"({"level":6})"), "unknown");
  EXPECT_EQ(AppVersion("{"), "unknown");
}

TEST(Counter, OffDeletesTheIdAndOnMakesANewOne) {
  CountState state{true, kId, "2026-12-10"};
  EXPECT_FALSE(ApplyCountSet({{"enabled", false}}, &state));
  EXPECT_EQ(state, (CountState{false, "", ""}));
  EXPECT_FALSE(CountReport(&state, "2026-12-11", FixedId, "tron", "v", "stable", ""));
  EXPECT_FALSE(ApplyCountSet({{"enabled", true}}, &state));
  EXPECT_EQ(state, (CountState{true, "", ""}));
  // On again while on changes nothing.
  state = {true, kId, "2026-12-10"};
  EXPECT_FALSE(ApplyCountSet({{"enabled", true}}, &state));
  EXPECT_EQ(state.id, kId);
}

TEST(Counter, CountSetTakesEnabledOnly) {
  CountState state;
  EXPECT_EQ(ApplyCountSet(json(), &state)->reason, "type");
  EXPECT_EQ(ApplyCountSet(json::object(), &state)->reason, "missing");
  EXPECT_EQ(ApplyCountSet({{"enabled", 1}}, &state)->reason, "type");
  EXPECT_EQ(ApplyCountSet({{"enabled", true}, {"id", "x"}}, &state)->field, "id");
  EXPECT_FALSE(CheckCountGet(json()));
  EXPECT_FALSE(CheckCountGet(json::object()));
  EXPECT_TRUE(CheckCountGet({{"enabled", true}}));
}

TEST(Counter, TheFileGoesBackAndForth) {
  const CountState state{false, kId, "2026-12-10"};
  EXPECT_EQ(CountFromJson(CountToJson(state)), state);
  EXPECT_EQ(CountFromJson(CountToJson(CountState{})), CountState{});
  // What does not fit holds the defaults: on, no id.
  EXPECT_EQ(CountFromJson(json{{"enabled", "no"}, {"id", "ABC"}}), CountState{});
  EXPECT_EQ(CountFromJson(json()), CountState{});
}

TEST(Counter, DaysAndIds) {
  EXPECT_EQ(UtcDay(0), "");
  EXPECT_EQ(UtcDay(1767225599), "");
  EXPECT_EQ(UtcDay(1767225600), "2026-01-01");
  EXPECT_EQ(UtcDay(1796860800), "2026-12-10");
  EXPECT_EQ(UtcDay(1796860799), "2026-12-09");
  std::set<std::string> ids;
  for (int i = 0; i < 20; ++i) {
    const std::string id = NewCountId();
    EXPECT_EQ(id.size(), 32u);
    EXPECT_EQ(id.find_first_not_of("0123456789abcdef"), std::string::npos);
    ids.insert(id);
  }
  EXPECT_EQ(ids.size(), 20u);
}
