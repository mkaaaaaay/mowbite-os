#include <gtest/gtest.h>

#include <optional>
#include <string>

#include "logic_test_core.h"
#include "mowbite_api/catalog.h"
#include "mowbite_logic/logic_params.h"
#include "mowbite_logic/new_defaults.h"

using namespace mowbite_logic;

namespace {

const NewDefault& kMode = kObstacleModeDefault;

json AvoidNotice(const json& before = nullptr) {
  json notice = {{"setting", "obstacle_mode"}, {"value", 3}};
  if (!before.is_null()) notice["before"] = before;
  notice["reason"] = "OBSTACLE_MODE_AVOID";
  notice["t"] = 1798000000;
  return notice;
}

std::string Settings(int mode) {
  return json{{"obstacle_mode", mode}}.dump();
}

}  // namespace

// What stands here is what the catalog says of the setting now, with a reason the app has texts for.
TEST(NewDefaults, AreThoseOfTheCatalog) {
  for (const NewDefault& entry : kNewDefaults) {
    EXPECT_EQ(LogicParams().Get(entry.setting), entry.now) << entry.setting;
    EXPECT_NE(entry.before, entry.now) << entry.setting;
    EXPECT_TRUE(mowbite_api::Schema()["x-reasons"]["SETTING_CHANGED"].contains(entry.reason)) << entry.reason;
  }
}

TEST(NewDefaults, TheOldDefaultGoesOnce) {
  NewDefaults defaults(Settings(0), std::nullopt);
  const auto step = defaults.Due(kMode);
  ASSERT_TRUE(step.has_value());
  EXPECT_EQ(step->before, 0);
  EXPECT_TRUE(step->save);
  EXPECT_TRUE(step->changed);
  defaults.Take(kMode, AvoidNotice(0));
  EXPECT_FALSE(defaults.Due(kMode).has_value());
  EXPECT_EQ(defaults.notices().size(), 1u);
  // The next start: the user had switched it off since, and that stays.
  const NewDefaults later(Settings(0), defaults.Text());
  EXPECT_FALSE(later.Due(kMode).has_value());
  EXPECT_EQ(later.notices(), defaults.notices());
}

// Show and stop are a choice of the user, avoid holds already.
TEST(NewDefaults, AnotherValueStays) {
  for (const int mode : {1, 2, 3}) {
    const auto step = NewDefaults(Settings(mode), std::nullopt).Due(kMode);
    ASSERT_TRUE(step.has_value()) << mode;
    EXPECT_EQ(step->before, mode);
    EXPECT_FALSE(step->save) << mode;
    EXPECT_FALSE(step->changed) << mode;
  }
}

// Nothing saved: the new default holds without a write, and the mower does something else than before.
TEST(NewDefaults, NothingSavedIsAChangeWithoutAWrite) {
  for (const std::optional<std::string>& settings :
       {std::optional<std::string>(), std::optional<std::string>("{}"), std::optional<std::string>("{broken"),
        std::optional<std::string>(R"({"obstacle_mode":"off"})")}) {
    const auto step = NewDefaults(settings, std::nullopt).Due(kMode);
    ASSERT_TRUE(step.has_value());
    EXPECT_TRUE(step->before.is_null());
    EXPECT_FALSE(step->save);
    EXPECT_TRUE(step->changed);
  }
}

// A record that cannot be read never switches again what the user may have switched off, also after the next write.
TEST(NewDefaults, AnUnreadableRecordCountsAsTaken) {
  for (const char* kept : {"", "{broken", "[]", "{}", R"({"taken":[]})"}) {
    NewDefaults defaults(Settings(0), std::string(kept));
    EXPECT_FALSE(defaults.Due(kMode).has_value()) << kept;
    EXPECT_TRUE(defaults.notices().empty()) << kept;
    EXPECT_FALSE(NewDefaults(Settings(0), defaults.Text()).Due(kMode).has_value()) << kept;
  }
}

TEST(NewDefaults, TheNoticeStaysUntilItIsConfirmed) {
  NewDefaults defaults(Settings(0), std::nullopt);
  defaults.Take(kMode, AvoidNotice(0));
  NewDefaults later(Settings(3), defaults.Text());
  EXPECT_TRUE(later.Confirm("obstacle_mode", "ANOTHER").is_null());
  EXPECT_TRUE(later.Confirm("rain_mode", "OBSTACLE_MODE_AVOID").is_null());
  EXPECT_EQ(later.notices().size(), 1u);
  EXPECT_EQ(later.Confirm("obstacle_mode", "OBSTACLE_MODE_AVOID"), AvoidNotice(0));
  EXPECT_TRUE(later.notices().empty());
  EXPECT_TRUE(later.Confirm("obstacle_mode", "OBSTACLE_MODE_AVOID").is_null());
  EXPECT_FALSE(NewDefaults(Settings(0), later.Text()).Due(kMode).has_value());
}

// Chosen before the switch came: what the user saved holds, without a notice. Chosen after it: the notice goes.
TEST(NewDefaults, AChoiceOfTheUserHolds) {
  NewDefaults before(Settings(1), std::nullopt);
  EXPECT_TRUE(before.ChosenByUser("obstacle_mode").is_null());
  EXPECT_FALSE(NewDefaults(Settings(0), before.Text()).Due(kMode).has_value());
  NewDefaults after(Settings(0), std::nullopt);
  after.Take(kMode, AvoidNotice(0));
  EXPECT_TRUE(after.ChosenByUser("rain_mode").is_null());
  EXPECT_EQ(after.ChosenByUser("obstacle_mode"), AvoidNotice(0));
  EXPECT_TRUE(after.notices().empty());
}

TEST(NewDefaults, NoNoticeWithoutOne) {
  NewDefaults defaults(Settings(0), std::nullopt);
  defaults.Take(kMode, nullptr);
  EXPECT_TRUE(defaults.notices().empty());
  EXPECT_FALSE(defaults.Due(kMode).has_value());
}

// Of the notices of a file only those the interface can give.
TEST(NewDefaults, BrokenNoticesAreLeftOut) {
  json file = {{"taken", {{"obstacle_mode", 3}}}, {"notices", json::array({AvoidNotice(0), 7, json::object()})}};
  json without_reason = AvoidNotice(0);
  without_reason.erase("reason");
  file["notices"].push_back(without_reason);
  EXPECT_EQ(NewDefaults(std::nullopt, file.dump()).notices(), json::array({AvoidNotice(0)}));
}

// SETTING_CHANGED as the catalog has it; the observer of the tests checks each event against it.
TEST(NewDefaults, TheEventsTellTheNotice) {
  TestCore core{LogicConfig()};
  core.TellSetting(AvoidNotice(0), false);
  core.TellSetting(AvoidNotice(), true);
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].type, "SETTING_CHANGED");
  const json& changed = events[0].details;
  EXPECT_EQ(changed["what"], "changed");
  EXPECT_EQ(changed["setting"], "obstacle_mode");
  EXPECT_EQ(changed["value"], 3);
  EXPECT_EQ(changed["before"], 0);
  EXPECT_EQ(changed["reason"], "OBSTACLE_MODE_AVOID");
  EXPECT_EQ(changed["severity"], "info");
  EXPECT_EQ(changed["resume"], "auto");
  EXPECT_FALSE(changed.contains("t"));
  EXPECT_EQ(events[1].details["what"], "confirmed");
  EXPECT_FALSE(events[1].details.contains("before"));
}
