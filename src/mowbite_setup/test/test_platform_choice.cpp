#include <gtest/gtest.h>

#include <string>

#include "mowbite_hold/lock.h"
#include "mowbite_setup/program.h"

using namespace mowbite_setup;

namespace {

constexpr double kWall = 1700000000.0;

const char* const kChoice = R"({"catalog": 1, "steps": [
  {"id": "platform", "stage": "device", "check": "platform"}]})";

const char* const kTron = R"({"catalog": 1, "steps": [
  {"id": "platform", "stage": "device", "check": "platform"},
  {"id": "variant", "stage": "device", "check": "choice", "params": {"name": "variant", "values": ["a", "b"]},
   "value_texts": {"a": {"de": {"name": "A"}, "en": {"name": "A"}}, "b": {"de": {"name": "B"}, "en": {"name": "B"}}},
   "texts": {"de": {"name": "Bauart"}, "en": {"name": "Build"}}}]})";

json Mowers() {
  return json::array({{{"name", "tron"}, {"texts", json::object()}}, {{"name", "nx60i"}, {"texts", json::object()}}});
}

struct Bench {
  Bench(const char* list, const std::string& chosen, bool fixed = false)
      : program(*ParseSteps(json::parse(list), nullptr), chosen.empty() ? "" : "airseekers_" + chosen) {
    program.SetPlatforms(Mowers(), chosen, fixed);
    World world;
    world.state = "IDLE";
    program.OnWorld(world);
  }
  std::string Choose(const std::string& name, json* result = nullptr) {
    json out;
    const auto refusal = program.ChoosePlatform({{"platform", name}, {"version", program.version()}}, kWall, &out);
    if (result) *result = out;
    return refusal ? refusal->reason : "";
  }
  std::string StepState(const std::string& id) {
    const json state = program.State(0, {});
    for (const auto& step : state["steps"]) {
      if (step["id"] == id) return step["state"];
    }
    return "";
  }
  std::vector<json> Setup() {
    std::vector<json> out;
    for (const Event& event : program.TakeEvents()) {
      if (event.type == "SETUP") out.push_back(event.details);
    }
    return out;
  }
  Program program;
};

TEST(PlatformChoice, AMowerShowsItsDrawingWhereTheNodeHasIt) {
  json mowers = Mowers();
  mowers[0]["image"] = "mower-tron.svg";
  mowers[1]["image"] = "mower-nx60i.svg";
  Program program(*ParseSteps(json::parse(kChoice), nullptr), "");
  program.SetPlatforms(mowers, "", false);
  const json shown = program.Platforms({{"mower-tron.svg", {"abc", 120}}})["platforms"];
  EXPECT_EQ(shown[0]["image"],
            json({{"name", "mower-tron.svg"}, {"sha256", "abc"}, {"bytes", 120}, {"type", "image/svg+xml"}}));
  EXPECT_TRUE(shown[1]["image"].is_null());
}

TEST(PlatformChoice, TheStageOfTheChoiceOffersTheMowers) {
  Bench bench(kChoice, "");
  EXPECT_EQ(bench.StepState("platform"), "open");
  json shown = Mowers();
  for (json& mower : shown) mower["image"] = nullptr;
  EXPECT_EQ(bench.program.Platforms({}), json({{"platforms", shown}, {"current", ""}, {"fixed", false}}));
  EXPECT_EQ(bench.Choose("yf500"), "UNKNOWN_PLATFORM");
  EXPECT_FALSE(bench.program.TakePlatform(0));
  json result;
  EXPECT_EQ(bench.Choose("tron", &result), "");
  EXPECT_EQ(result, json({{"restart", true}}));
  EXPECT_EQ(bench.program.TakePlatform(0), "tron");
  EXPECT_FALSE(bench.program.TakePlatform(0));
  const auto events = bench.Setup();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0], json({{"what", "platform"}, {"platform", "tron"}, {"from", ""}}));
  // Nothing was measured, so nothing closes.
  EXPECT_FALSE(bench.program.TakeLock());
}

// The ticks of the stage of the choice leave the open step platform to the choice.
TEST(PlatformChoice, TheTicksLeaveTheStepToTheChoice) {
  Bench bench(kChoice, "");
  bench.program.SetWritable(true);
  for (int i = 0; i < 3; ++i) bench.program.Tick(10.0 + i, kWall + i);
  EXPECT_EQ(bench.StepState("platform"), "open");
}

TEST(PlatformChoice, OnAMowerTheStepIsOkAndTheSameChoiceDoesNothing) {
  Bench bench(kTron, "tron");
  EXPECT_EQ(bench.StepState("platform"), "ok");
  json result;
  EXPECT_EQ(bench.Choose("tron", &result), "");
  EXPECT_EQ(result, json({{"restart", false}}));
  EXPECT_FALSE(bench.program.TakePlatform(0));
  EXPECT_TRUE(bench.Setup().empty());
}

TEST(PlatformChoice, AFixedPlatformTakesNoOther) {
  Bench bench(kTron, "tron", true);
  EXPECT_EQ(bench.Choose("nx60i"), "PLATFORM_FIXED");
  EXPECT_FALSE(bench.program.TakePlatform(0));
}

TEST(PlatformChoice, OnlyAMowerAtRestChoosesAnother) {
  Bench bench(kTron, "tron");
  World world;
  world.state = "MOWING";
  bench.program.OnWorld(world);
  EXPECT_EQ(bench.Choose("nx60i"), "BUSY");
  EXPECT_FALSE(bench.program.TakePlatform(0));
}

TEST(PlatformChoice, AnotherMowerTakesEveryResultBackAndClosesTheLock) {
  Bench bench(kTron, "tron");
  Capabilities capabilities;
  capabilities.safety_measurement_date = "2026-11-24";
  bench.program.OnCapabilities(capabilities);
  ASSERT_FALSE(bench.program.Answer({{"step", "variant"}, {"version", bench.program.version()},
                                      {"values", {{"variant", "a"}}}},
                                     0, kWall));
  ASSERT_EQ(bench.StepState("variant"), "ok");
  bench.program.TakeLock();
  bench.Setup();
  EXPECT_EQ(bench.Choose("nx60i"), "");
  EXPECT_EQ(bench.program.TakePlatform(0), "nx60i");
  EXPECT_EQ(bench.StepState("variant"), "open");
  EXPECT_EQ(bench.StepState("platform"), "ok");
  const auto text = bench.program.TakeLock();
  ASSERT_TRUE(text && !text->empty());
  EXPECT_TRUE(mowbite_hold::ParseSafetyLock(*text)->causes.at(0).reset);
  const auto events = bench.Setup();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back(), json({{"what", "platform"}, {"platform", "nx60i"}, {"from", "tron"}}));
}

TEST(PlatformChoice, AChoiceThatWaitsIsTakenBack) {
  Bench bench(kTron, "tron");
  World world;
  world.state = "AREA_RECORDING";
  EXPECT_EQ(bench.Choose("nx60i"), "");
  bench.program.OnWorld(world);
  EXPECT_FALSE(bench.program.TakePlatform(0));
  bench.Setup();
  json result;
  EXPECT_EQ(bench.Choose("tron", &result), "");
  EXPECT_EQ(result, json({{"restart", false}}));
  EXPECT_EQ(bench.Setup().back(), json({{"what", "platform"}, {"platform", "tron"}, {"from", "nx60i"}}));
  world.state = "IDLE";
  bench.program.OnWorld(world);
  EXPECT_FALSE(bench.program.TakePlatform(0));
}

TEST(PlatformChoice, TheRestartWaitsForAMowerAtRest) {
  Bench bench(kTron, "tron");
  EXPECT_EQ(bench.Choose("nx60i"), "");
  World world;
  world.state = "AREA_RECORDING";
  bench.program.OnWorld(world);
  EXPECT_FALSE(bench.program.TakePlatform(0));
  world.state = "IDLE";
  bench.program.OnWorld(world);
  Hardware held;
  held.hold = true;
  bench.program.OnHardware(held, 1);
  EXPECT_FALSE(bench.program.TakePlatform(1));
  // Nothing starts before it.
  const auto refusal = bench.program.Start({{"step", "variant"}, {"version", bench.program.version()}}, 1, kWall);
  ASSERT_TRUE(refusal);
  EXPECT_EQ(refusal->reason, "BUSY");
  bench.program.OnHardware(Hardware(), 2);
  mowbite_hold::FirmwareHold hold;
  hold.closed = true;
  bench.program.SetFirmwareHold(hold);
  EXPECT_FALSE(bench.program.TakePlatform(2));
  bench.program.SetFirmwareHold({});
  EXPECT_EQ(bench.program.TakePlatform(2), "nx60i");
}

TEST(PlatformChoice, AChoiceThatIsNotWrittenIsTriedAgain) {
  for (const char* list : {kTron, kChoice}) {
    Bench bench(list, list == kTron ? "tron" : "");
    EXPECT_EQ(bench.Choose("nx60i"), "");
    ASSERT_EQ(bench.program.TakePlatform(10), "nx60i");
    bench.program.PlatformNotWritten("nx60i", 10);
    const auto refusal = bench.program.Start({{"step", "platform"}, {"version", bench.program.version()}}, 10, kWall);
    ASSERT_TRUE(refusal);
    EXPECT_EQ(refusal->reason, "STORAGE_NOT_WRITABLE");
    EXPECT_EQ(refusal->data["file"], "platform.json");
    EXPECT_NE(bench.program.BlockedNow(10).find("STORAGE_NOT_WRITABLE"), std::string::npos);
    EXPECT_FALSE(bench.program.TakePlatform(12));
    EXPECT_EQ(bench.program.TakePlatform(16), "nx60i");
    EXPECT_FALSE(bench.program.TakePlatform(30));
  }
}

TEST(PlatformChoice, LoadAndResetKeepTheStepOk) {
  Bench bench(kTron, "tron");
  const std::string text = bench.program.Text();
  Bench again(kTron, "tron");
  ASSERT_TRUE(again.program.Load(text, kWall, nullptr));
  EXPECT_EQ(again.StepState("platform"), "ok");
  ASSERT_FALSE(again.program.Reset({{"version", again.program.version()}}, kWall));
  EXPECT_EQ(again.StepState("platform"), "ok");
}

TEST(PlatformChoice, TheStepPlatformIsOnlyTheFirst) {
  json list = json::parse(kTron);
  std::swap(list["steps"][0], list["steps"][1]);
  std::string why;
  EXPECT_FALSE(ParseSteps(list, &why));
  EXPECT_NE(why.find("only the first step"), std::string::npos) << why;
}

}  // namespace
