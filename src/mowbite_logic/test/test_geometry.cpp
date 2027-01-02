#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <stdexcept>

#include "mowbite_logic/geometry.h"
#include "mowbite_logic/logic_core.h"
#include "logic_test_core.h"

namespace mowbite_logic {
namespace {

json TronValues() {
  return json{{"robot_width", 0.47}, {"robot_front", 0.60},    {"robot_rear", 0.12},     {"mower_width", 0.22},
              {"blade_ahead", 0.23}, {"blade_offset", 0.0},    {"antenna_x", 0.0},       {"antenna_y", 0.0},
              {"track", 0.395},      {"wheel_radius", 0.1125}, {"dock_contact_x", -0.10}, {"ticks_per_m", 1000.0},
              {"imu_roll", 0.0},     {"imu_pitch", 0.0},       {"wheel_width", 0.055}};
}

Geometry Tron() {
  return Geometry("tron", TronValues());
}

json Request(const Geometry& geometry, json settings, json reset = json::array()) {
  json request = {{"version", geometry.version()}};
  if (!settings.empty()) request["settings"] = std::move(settings);
  if (!reset.empty()) request["reset"] = std::move(reset);
  return request;
}

// The refusal leaves everything as it was.
void ExpectRefused(Geometry& geometry, const json& request, const std::string& reason, const std::string& key) {
  const json before = geometry.Get();
  const std::string text = geometry.Text();
  const GeometryChange change = geometry.Set(request);
  EXPECT_FALSE(change.ok) << request.dump();
  EXPECT_FALSE(change.stored);
  EXPECT_EQ(change.problem.reason, reason) << change.problem.message;
  EXPECT_EQ(change.problem.key, key);
  EXPECT_FALSE(change.problem.message.empty());
  EXPECT_EQ(geometry.Get(), before);
  EXPECT_EQ(geometry.Text(), text);
}

const json kRectangle = {{0.6, -0.235}, {0.6, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};

TEST(Geometry, GetListsEveryKeyInOrderWithItsRules) {
  const json answer = Tron().Get();
  EXPECT_EQ(answer["platform"], "tron");
  EXPECT_EQ(answer["version"], 0);
  std::vector<std::string> names;
  for (const auto& item : answer["settings"].items()) names.push_back(item.key());
  EXPECT_EQ(names, (std::vector<std::string>{"robot_width", "robot_front", "robot_rear", "robot_outline", "mower_width",
                                             "blade_ahead", "blade_offset", "antenna_x", "antenna_y", "track",
                                             "wheel_radius", "wheel_width", "dock_contact_x", "dock_footprint",
                                             "ticks_per_m", "imu_roll", "imu_pitch", "robot_shape"}));
  const json& width = answer["settings"]["robot_width"];
  EXPECT_DOUBLE_EQ(width["value"].get<double>(), 0.47);
  EXPECT_DOUBLE_EQ(width["default"].get<double>(), 0.47);
  EXPECT_FALSE(width["stored"].get<bool>());
  EXPECT_EQ(width["type"], "number");
  EXPECT_EQ(width["unit"], "m");
  EXPECT_DOUBLE_EQ(width["min"].get<double>(), 0.1);
  EXPECT_DOUBLE_EQ(width["max"].get<double>(), 1.5);
  EXPECT_TRUE(width["settable"].get<bool>());
  const json& outline = answer["settings"]["robot_outline"];
  EXPECT_EQ(outline["type"], "points");
  EXPECT_EQ(outline["value"], json::array());
  EXPECT_FALSE(outline["stored"].get<bool>());
  for (const char* name : {"wheel_radius", "wheel_width", "dock_contact_x", "dock_footprint"}) {
    EXPECT_FALSE(answer["settings"][name]["settable"].get<bool>()) << name;
  }
  for (const char* name : {"antenna_x", "track", "ticks_per_m", "imu_roll", "imu_pitch"}) {
    EXPECT_TRUE(answer["settings"][name]["settable"].get<bool>()) << name;
  }
  EXPECT_EQ(answer["settings"]["ticks_per_m"]["unit"], "1/m");
  EXPECT_EQ(answer["settings"]["imu_pitch"]["unit"], "rad");
}

TEST(Geometry, ParamsCarryEveryKeyAndTheVersion) {
  const json params = Tron().Params();
  EXPECT_DOUBLE_EQ(params["blade_ahead"].get<double>(), 0.23);
  EXPECT_DOUBLE_EQ(params["dock_contact_x"].get<double>(), -0.10);
  EXPECT_EQ(params["robot_outline"], json::array());
  EXPECT_EQ(params["dock_footprint"], json::array());
  EXPECT_EQ(params["version"], 0);
  EXPECT_EQ(params["stored"], json::array());
  EXPECT_EQ(params["confirmed"], json::array());
  EXPECT_FALSE(params.contains("robot_shape"));
  EXPECT_TRUE(params["calibration_applied"].is_null());
  EXPECT_EQ(params["calibration_fixed"], json::array());
  EXPECT_TRUE(params["wheel_set"].is_null());
  EXPECT_EQ(params.size(), 25u);
}

TEST(Geometry, ThePlatformNamesItsBladeDiscs) {
  EXPECT_EQ(Tron().Get()["blade_sizes"], json::array());
  json values = TronValues();
  values["blade_sizes"] = {{"large", 0.281}, {"small", 0.22}};
  Geometry geometry("tron", values);
  EXPECT_EQ(geometry.Get()["blade_sizes"], json::parse(R"([{"id": "small", "value": 0.22},
                                                           {"id": "large", "value": 0.281}])"));
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"mower_width", 0.281}})).ok);
  // One robot.geometry.set would refuse is none.
  values["blade_sizes"]["large"] = 0.6;
  EXPECT_THROW(Geometry("tron", values), std::invalid_argument);
}

// Which wheels are on the mower: nobody's guess, none of the dimensions, and kept over a restart.
TEST(Geometry, TheUserSaysWhichWheelsAreOnTheMower) {
  json values = TronValues();
  values["wheel_sets"] = {"new", "old"};
  Geometry geometry("tron", values);
  EXPECT_EQ(geometry.Get()["wheel_sets"], json::parse(R"([{"id": "old"}, {"id": "new"}])"));
  EXPECT_TRUE(geometry.Get()["wheel_set"].is_null());
  EXPECT_FALSE(json::parse(geometry.Text()).contains("wheel_set"));
  const json before = geometry.Get()["settings"];

  const GeometryChange change = geometry.Set({{"version", 0}, {"wheel_set", "new"}}, 5.0);
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.stored);
  EXPECT_EQ(change.changed, std::vector<std::string>{"wheel_set"});
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_EQ(geometry.Get()["wheel_set"], "new");
  EXPECT_EQ(geometry.Params()["wheel_set"], "new");
  EXPECT_EQ(geometry.Get()["settings"], before);
  EXPECT_FALSE(geometry.Set({{"version", 1}, {"wheel_set", "new"}}).stored);

  Geometry again("tron", values);
  std::string why;
  ASSERT_TRUE(again.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(again.Get()["wheel_set"], "new");

  for (const json& wrong : {json("other"), json(1), json()}) {
    const GeometryChange refused = geometry.Set({{"version", 1}, {"wheel_set", wrong}});
    EXPECT_FALSE(refused.ok);
    EXPECT_EQ(refused.problem.reason, "INVALID_VALUE");
    EXPECT_EQ(refused.problem.key, "wheel_set");
  }
  EXPECT_EQ(geometry.Set({{"version", 1}, {"wheel_set", "old"}, {"reset", {"wheel_set"}}}).problem.reason,
            "INVALID_REQUEST");
  EXPECT_EQ(geometry.Get()["wheel_set"], "new");
  ASSERT_TRUE(geometry.Set({{"version", 1}, {"reset", {"wheel_set"}}}).ok);
  EXPECT_TRUE(geometry.Get()["wheel_set"].is_null());
}

// The saved dimensions count on without a set of wheels the platform does not name.
TEST(Geometry, AWheelSetOfAnotherPlatformCountsAsNone) {
  Geometry geometry = Tron();
  EXPECT_EQ(geometry.Get()["wheel_sets"], json::array());
  EXPECT_EQ(geometry.Set({{"version", 0}, {"wheel_set", "old"}}).problem.reason, "INVALID_VALUE");
  std::string why;
  EXPECT_TRUE(geometry.Load(R"({"version": 4, "entries": {"track": 0.4}, "wheel_set": "old"})", &why));
  EXPECT_NE(why.find("wheel_set"), std::string::npos) << why;
  EXPECT_TRUE(geometry.Get()["wheel_set"].is_null());
  EXPECT_DOUBLE_EQ(geometry.Value("track"), 0.4);
  json values = TronValues();
  values["wheel_sets"] = {"old", "round"};
  EXPECT_THROW(Geometry("tron", values), std::invalid_argument);
}

TEST(Geometry, ParamsTellWhichValuesAreThoseOfThePlatform) {
  Geometry geometry = Tron();
  const auto at_platform = [&geometry](const std::string& key) {
    const json keys = geometry.Params()["at_platform"];
    return std::find(keys.begin(), keys.end(), json(key)) != keys.end();
  };
  EXPECT_TRUE(at_platform("track"));
  EXPECT_FALSE(at_platform("wheel_radius"));
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"track", 0.40}})).ok);
  EXPECT_FALSE(at_platform("track"));
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"track", 0.395}})).ok);
  EXPECT_TRUE(at_platform("track"));
}

TEST(Geometry, ParamsCarryTheLimitsAroundTheValueOfThePlatform) {
  json values = TronValues();
  values["imu_pitch"] = 0.079;
  Geometry geometry("nx60i", values);
  const auto near = [](const json& limits, double min, double max) {
    ASSERT_EQ(limits.size(), 2u);
    EXPECT_NEAR(limits[0].get<double>(), min, 1e-12);
    EXPECT_NEAR(limits[1].get<double>(), max, 1e-12);
  };
  EXPECT_EQ(geometry.Params()["limits"].size(), 2u);
  near(geometry.Params()["limits"]["imu_roll"], -0.087, 0.087);
  near(geometry.Params()["limits"]["imu_pitch"], -0.008, 0.166);
  // A value of the user does not move them.
  ASSERT_TRUE(geometry.Set({{"version", 0}, {"settings", {{"imu_pitch", 0.15}}}}, 1.0).ok);
  near(geometry.Params()["limits"]["imu_pitch"], -0.008, 0.166);
}

TEST(Geometry, ThePlatformsFileHasToBeWholeAndKeepTheRules) {
  json missing = TronValues();
  missing.erase("track");
  EXPECT_THROW(Geometry("tron", missing), std::invalid_argument);
  json text = TronValues();
  text["track"] = "0.395";
  EXPECT_THROW(Geometry("tron", text), std::invalid_argument);
  json behind = TronValues();
  behind["blade_ahead"] = 0.9;
  EXPECT_THROW(Geometry("tron", behind), std::invalid_argument);
  EXPECT_THROW(Geometry("tron", json::array()), std::invalid_argument);
  json outline = TronValues();
  outline["robot_outline"] = kRectangle;
  const Geometry with_outline("tron", outline);
  EXPECT_EQ(with_outline.Params()["robot_outline"].size(), 4u);
}

TEST(Geometry, SetChangesCountsUpAndKeepsTheOthers) {
  Geometry geometry = Tron();
  const GeometryChange change = geometry.Set(Request(geometry, {{"blade_ahead", 0.25}, {"antenna_x", 0.1}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_TRUE(change.stored);
  EXPECT_EQ(change.changed, (std::vector<std::string>{"blade_ahead", "antenna_x"}));
  EXPECT_TRUE(change.below_default.empty());
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_DOUBLE_EQ(geometry.Value("blade_ahead"), 0.25);
  EXPECT_DOUBLE_EQ(geometry.Value("antenna_x"), 0.1);
  EXPECT_DOUBLE_EQ(geometry.Value("robot_width"), 0.47);
  const json answer = geometry.Get();
  EXPECT_TRUE(answer["settings"]["blade_ahead"]["stored"].get<bool>());
  EXPECT_DOUBLE_EQ(answer["settings"]["blade_ahead"]["default"].get<double>(), 0.23);
  EXPECT_FALSE(answer["settings"]["robot_width"]["stored"].get<bool>());
  EXPECT_EQ(geometry.Params()["version"], 1);
}

TEST(Geometry, ASetThatChangesNothingKeepsTheVersion) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.25}})).ok);
  const std::string text = geometry.Text();
  const GeometryChange again = geometry.Set(Request(geometry, {{"blade_ahead", 0.25}}));
  EXPECT_TRUE(again.ok);
  EXPECT_FALSE(again.stored);
  EXPECT_TRUE(again.changed.empty());
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_EQ(geometry.Text(), text);
  const GeometryChange nothing = geometry.Set(Request(geometry, json::object(), {"robot_width"}));
  EXPECT_TRUE(nothing.ok);
  EXPECT_FALSE(nothing.stored);
}

TEST(Geometry, TheValueOfThePlatformEnteredByHandIsStoredButChangesNothing) {
  Geometry geometry = Tron();
  const GeometryChange change = geometry.Set(Request(geometry, {{"blade_ahead", 0.23}}));
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.stored);
  EXPECT_TRUE(change.changed.empty());
  EXPECT_TRUE(geometry.Get()["settings"]["blade_ahead"]["stored"].get<bool>());
  // No value changed, so the version stays; the entry is kept all the same.
  EXPECT_EQ(geometry.version(), 0);
  EXPECT_EQ(json::parse(geometry.Text())["entries"].size(), 1u);
}

TEST(Geometry, ResettingAValueThatEqualsThePlatformsKeepsTheVersion) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.23}})).ok);
  const GeometryChange change = geometry.Set(Request(geometry, json::object(), {"blade_ahead"}));
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.stored);
  EXPECT_TRUE(change.changed.empty());
  EXPECT_FALSE(geometry.Get()["settings"]["blade_ahead"]["stored"].get<bool>());
  EXPECT_EQ(geometry.version(), 0);
  EXPECT_TRUE(json::parse(geometry.Text())["entries"].empty());
}

TEST(Geometry, ResetGoesBackToThePlatformsValue) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.25}, {"robot_width", 0.5}})).ok);
  const GeometryChange change = geometry.Set(Request(geometry, json::object(), {"blade_ahead"}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.changed, (std::vector<std::string>{"blade_ahead"}));
  EXPECT_DOUBLE_EQ(geometry.Value("blade_ahead"), 0.23);
  EXPECT_DOUBLE_EQ(geometry.Value("robot_width"), 0.5);
  EXPECT_FALSE(geometry.Get()["settings"]["blade_ahead"]["stored"].get<bool>());
  EXPECT_EQ(geometry.version(), 2);
}

TEST(Geometry, RequestsThatAreWrongChangeNothing) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, json::object(), "INVALID_REQUEST", "version");
  ExpectRefused(geometry, json::array(), "INVALID_REQUEST", "version");
  ExpectRefused(geometry, json{{"version", "0"}, {"settings", {{"blade_ahead", 0.2}}}}, "INVALID_REQUEST", "version");
  ExpectRefused(geometry, json{{"version", 0}}, "INVALID_REQUEST", "");
  ExpectRefused(geometry, json{{"version", 0}, {"settings", json::object()}, {"reset", json::array()}},
                "INVALID_REQUEST", "");
  ExpectRefused(geometry, json{{"version", 0}, {"settings", json::array()}}, "INVALID_REQUEST", "");
  ExpectRefused(geometry, json{{"version", 0}, {"reset", "blade_ahead"}}, "INVALID_REQUEST", "");
  ExpectRefused(geometry, json{{"version", 0}, {"reset", json::array({1})}}, "INVALID_REQUEST", "reset");
  ExpectRefused(geometry, json{{"version", 0}, {"setting", {{"blade_ahead", 0.2}}}}, "INVALID_REQUEST", "setting");
  ExpectRefused(geometry, json{{"version", 0}, {"settings", {{"blade_ahead", 0.2}}}, {"reset", {"blade_ahead"}}},
                "INVALID_REQUEST", "blade_ahead");
}

TEST(Geometry, AStaleVersionIsRefusedWithTheCurrentOne) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.25}})).ok);
  const json before = geometry.Get();
  const GeometryChange change = geometry.Set(json{{"version", 0}, {"settings", {{"blade_ahead", 0.3}}}});
  EXPECT_FALSE(change.ok);
  EXPECT_EQ(change.problem.reason, "VERSION");
  EXPECT_EQ(change.problem.data["version"], 1);
  EXPECT_EQ(geometry.Get(), before);
}

TEST(Geometry, KeysAndValuesAreChecked) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"antenna_z", 0.1}}), "UNKNOWN_KEY", "antenna_z");
  ExpectRefused(geometry, Request(geometry, {{"wheel_radius", 0.1}}), "NOT_SETTABLE", "wheel_radius");
  ExpectRefused(geometry, Request(geometry, {{"dock_contact_x", -0.2}}), "NOT_SETTABLE", "dock_contact_x");
  ExpectRefused(geometry, Request(geometry, json::object(), {"wheel_radius"}), "NOT_SETTABLE", "wheel_radius");
  ExpectRefused(geometry, Request(geometry, json::object(), {"nope"}), "UNKNOWN_KEY", "nope");
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", "0.2"}}), "INVALID_VALUE", "blade_ahead");
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", nullptr}}), "INVALID_VALUE", "blade_ahead");
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", true}}), "INVALID_VALUE", "blade_ahead");
}

TEST(Geometry, ValuesOutsideTheRangeAreRefusedNotCut) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"robot_width", 47}}), "OUT_OF_RANGE", "robot_width");
  ExpectRefused(geometry, Request(geometry, {{"robot_width", 0.047}}), "OUT_OF_RANGE", "robot_width");
  ExpectRefused(geometry, Request(geometry, {{"robot_rear", -0.1}}), "OUT_OF_RANGE", "robot_rear");
  ExpectRefused(geometry, Request(geometry, {{"mower_width", 22}}), "OUT_OF_RANGE", "mower_width");
  const GeometryChange change = geometry.Set(Request(geometry, {{"robot_width", 47}}));
  EXPECT_DOUBLE_EQ(change.problem.data["min"].get<double>(), 0.1);
  EXPECT_DOUBLE_EQ(change.problem.data["max"].get<double>(), 1.5);
  EXPECT_NE(change.problem.message.find("robot_width"), std::string::npos);
  // The boundaries themselves pass the ranges; such a small body then leaves out the drive wheels.
  ExpectRefused(geometry,
                Request(geometry, {{"robot_width", 0.1},
                                   {"robot_front", 0.5},
                                   {"robot_rear", 0.0},
                                   {"mower_width", 0.1},
                                   {"blade_ahead", 0.1},
                                   {"antenna_x", 0.0}}),
                "WHEELS_OUTSIDE", "robot_rear");
}

TEST(Geometry, TheCalibratedValuesHaveTheirOwnRanges) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"ticks_per_m", 99}}), "OUT_OF_RANGE", "ticks_per_m");
  ExpectRefused(geometry, Request(geometry, {{"ticks_per_m", 10001}}), "OUT_OF_RANGE", "ticks_per_m");
  ExpectRefused(geometry, Request(geometry, {{"track", 0.14}}), "OUT_OF_RANGE", "track");
  ExpectRefused(geometry, Request(geometry, {{"track", 0.81}}), "OUT_OF_RANGE", "track");
  ExpectRefused(geometry, Request(geometry, {{"antenna_x", 0.61}}), "OUT_OF_RANGE", "antenna_x");
  ExpectRefused(geometry, Request(geometry, {{"antenna_y", 0.31}}), "OUT_OF_RANGE", "antenna_y");
  ExpectRefused(geometry, Request(geometry, {{"imu_roll", 0.09}}), "OUT_OF_RANGE", "imu_roll");
  ExpectRefused(geometry, Request(geometry, {{"imu_pitch", -0.09}}), "OUT_OF_RANGE", "imu_pitch");
  const GeometryChange change = geometry.Set(Request(geometry, {{"ticks_per_m", 50}}));
  EXPECT_DOUBLE_EQ(change.problem.data["min"].get<double>(), 100.0);
  EXPECT_NE(change.problem.message.find("1/m"), std::string::npos);
  const GeometryChange done = geometry.Set(
      Request(geometry, {{"ticks_per_m", 940}, {"track", 0.4}, {"imu_roll", 0.03}, {"imu_pitch", -0.087}}));
  ASSERT_TRUE(done.ok) << done.problem.message;
  EXPECT_DOUBLE_EQ(geometry.Value("track"), 0.4);
  EXPECT_DOUBLE_EQ(geometry.Value("imu_pitch"), -0.087);
  EXPECT_EQ(geometry.Params()["stored"], json::array({"track", "ticks_per_m", "imu_roll", "imu_pitch"}));
  EXPECT_TRUE(geometry.Get()["settings"]["imu_roll"]["stored"].get<bool>());
}

TEST(Geometry, TheMountingOfTheImuMayDifferFromThePlatformsByFiveDegrees) {
  // The IMU of the NX60i sits about 4.5 degrees nose up: its range lies around that.
  json values = TronValues();
  values["imu_pitch"] = 0.079;
  Geometry geometry("yardforce_nx60i", values);
  const json pitch = geometry.Get()["settings"]["imu_pitch"];
  EXPECT_DOUBLE_EQ(pitch["default"].get<double>(), 0.079);
  EXPECT_NEAR(pitch["min"].get<double>(), -0.008, 1e-12);
  EXPECT_NEAR(pitch["max"].get<double>(), 0.166, 1e-12);
  EXPECT_DOUBLE_EQ(geometry.Get()["settings"]["imu_roll"]["max"].get<double>(), 0.087);
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"imu_pitch", 0.16}})).ok);
  ExpectRefused(geometry, Request(geometry, {{"imu_pitch", -0.01}}), "OUT_OF_RANGE", "imu_pitch");
  // A file entry outside of it is not taken.
  std::string why;
  Geometry other("yardforce_nx60i", values);
  EXPECT_FALSE(other.Load(R"({"entries": {"imu_pitch": 0.17}})", &why));
  EXPECT_TRUE(other.Load(R"({"entries": {"imu_pitch": 0.0}})", &why)) << why;
}

TEST(Geometry, TheBodyIsNotLongerOrWiderThanPossible) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"robot_front", 1.5}}), "OUT_OF_RANGE", "robot_front");
  ExpectRefused(geometry, Request(geometry, {{"robot_front", 0.05}, {"robot_rear", 0.02}, {"blade_ahead", 0.0}}),
                "OUT_OF_RANGE", "robot_front");
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"robot_front", 1.38}})).ok);
}

TEST(Geometry, BladeAndAntennaSitOnTheBodyAndTheCutIsNotWiderThanIt) {
  Geometry geometry = Tron();
  // A sign slip: the blade 0.23 m behind base_link is outside of the body, which reaches back 0.12 m.
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", -0.23}}), "OUTSIDE_BODY", "blade_ahead");
  ExpectRefused(geometry, Request(geometry, {{"blade_offset", 0.3}}), "OUTSIDE_BODY", "blade_offset");
  ExpectRefused(geometry, Request(geometry, {{"antenna_x", -0.2}}), "OUTSIDE_BODY", "antenna_x");
  ExpectRefused(geometry, Request(geometry, {{"antenna_y", -0.3}}), "OUTSIDE_BODY", "antenna_y");
  ExpectRefused(geometry, Request(geometry, {{"mower_width", 0.5}}), "OUTSIDE_BODY", "mower_width");
  // The body is checked together with the rest: a smaller body that leaves the blade out is refused ...
  ExpectRefused(geometry, Request(geometry, {{"robot_front", 0.2}}), "OUTSIDE_BODY", "blade_ahead");
  // ... unless the blade moves with it, the whole circle it cuts.
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"robot_front", 0.2}, {"blade_ahead", 0.08}})).ok);
  const GeometryChange change = geometry.Set(Request(geometry, {{"antenna_x", 0.5}}));
  EXPECT_EQ(change.problem.reason, "OUTSIDE_BODY");
  EXPECT_DOUBLE_EQ(change.problem.data["max"].get<double>(), 0.2);
  EXPECT_DOUBLE_EQ(change.problem.data["min"].get<double>(), -0.12);
}

// The whole circle the blade cuts lies on the body, not only its centre.
TEST(Geometry, TheCircleOfTheBladeLiesOnTheBody) {
  Geometry geometry = Tron();
  // 0.55 + 0.11 reaches past the front at 0.60, 0.2 + 0.11 past the side at 0.235.
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", 0.55}}), "OUTSIDE_BODY", "mower_width");
  ExpectRefused(geometry, Request(geometry, {{"blade_offset", 0.2}}), "OUTSIDE_BODY", "mower_width");
  const GeometryChange change = geometry.Set(Request(geometry, {{"blade_ahead", 0.55}}));
  EXPECT_NEAR(change.problem.data["max"].get<double>(), 0.1, 1e-9);
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.49}})).ok);
  // An outline with a corner cut off at the front left: the box would take the circle, the outline does not.
  const json cut = {{0.6, -0.235}, {0.6, 0.0}, {0.3, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"robot_outline", cut}, {"blade_ahead", 0.23}})).ok);
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", 0.35}, {"blade_offset", 0.1}}), "OUTSIDE_BODY",
                "mower_width");
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.35}, {"blade_offset", -0.1}})).ok);
}

// A file saved before the circle counted stays, with all it holds. Other keys change as before, a request that
// names the blade or the body has to bring the blade back.
TEST(Geometry, ASavedFileKeepsABladeThatReachesOutOfTheBody) {
  Geometry geometry = Tron();
  std::string why;
  EXPECT_FALSE(geometry.BladeOutside());
  ASSERT_TRUE(geometry.Load(R"({"version": 4, "entries": {"blade_ahead": 0.55, "antenna_x": 0.12}})", &why)) << why;
  EXPECT_DOUBLE_EQ(geometry.Value("blade_ahead"), 0.55);
  EXPECT_DOUBLE_EQ(geometry.Value("antenna_x"), 0.12);
  const auto blade = geometry.BladeOutside();
  ASSERT_TRUE(blade);
  EXPECT_EQ(blade->reason, "OUTSIDE_BODY");
  EXPECT_EQ(blade->key, "mower_width");
  EXPECT_NEAR(blade->data["max"].get<double>(), 0.1, 1e-9);
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"antenna_x", 0.1}})).ok);
  EXPECT_TRUE(geometry.ApplyCalibration("r1", {{"antenna_y", 0.01}}, 100.0).ok);
  EXPECT_TRUE(geometry.Set({{"version", geometry.version()}, {"confirm", {"antenna_x"}}}).ok);
  EXPECT_TRUE(geometry.BladeOutside());
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", 0.54}}), "OUTSIDE_BODY", "mower_width");
  ExpectRefused(geometry, Request(geometry, {{"robot_rear", 0.13}}), "OUTSIDE_BODY", "mower_width");
  ExpectRefused(geometry, Request(geometry, {}, {"robot_outline"}), "OUTSIDE_BODY", "mower_width");
  ExpectRefused(geometry, {{"version", geometry.version()}, {"confirm", {"mower_width"}}}, "OUTSIDE_BODY",
                "mower_width");
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"antenna_x", 0.11}, {"blade_ahead", 0.49}})).ok);
  EXPECT_FALSE(geometry.BladeOutside());
  // A cut wider than the body was never saved.
  EXPECT_FALSE(geometry.Load(R"({"entries": {"mower_width": 0.5}})", &why));
}

TEST(Geometry, ARefusedPartLeavesTheValidPartsOut) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", 0.25}, {"antenna_x", 9}}), "OUT_OF_RANGE", "antenna_x");
  EXPECT_DOUBLE_EQ(geometry.Value("blade_ahead"), 0.23);
  EXPECT_EQ(geometry.version(), 0);
}

TEST(Geometry, AnOutlineTakesTheBodyFromTheRectangle) {
  Geometry geometry = Tron();
  const GeometryChange change = geometry.Set(Request(geometry, {{"robot_outline", kRectangle}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.changed, (std::vector<std::string>{"robot_outline"}));
  EXPECT_TRUE(change.below_default.empty());
  EXPECT_EQ(geometry.Params()["robot_outline"].size(), 4u);
  EXPECT_TRUE(geometry.Get()["settings"]["robot_outline"]["stored"].get<bool>());
  // The blade has to sit on the outline's box now.
  ExpectRefused(geometry, Request(geometry, {{"blade_ahead", 0.7}}), "OUTSIDE_BODY", "blade_ahead");
  // A shorter outline leaves the blade out.
  const json short_outline = {{0.2, -0.235}, {0.2, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", short_outline}}), "OUTSIDE_BODY", "blade_ahead");
  const GeometryChange reset = geometry.Set(Request(geometry, json::object(), {"robot_outline"}));
  ASSERT_TRUE(reset.ok);
  EXPECT_EQ(geometry.Params()["robot_outline"], json::array());
  EXPECT_FALSE(geometry.Get()["settings"]["robot_outline"]["stored"].get<bool>());
}

TEST(Geometry, ANumberOfTheBodyEnteredBeatsTheOutlineOfThePlatform) {
  json factory = TronValues();
  factory["robot_outline"] =
      json{{0.6, 0.15}, {0.54, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {0.54, -0.235}, {0.6, -0.15}};
  Geometry geometry("tron", factory);
  ASSERT_EQ(geometry.BodyOutline().size(), 6u);
  // The value of the platform entered again changes nothing.
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"robot_width", 0.47}})).ok);
  EXPECT_EQ(geometry.BodyOutline().size(), 6u);
  for (const auto& [key, value] : std::map<std::string, double>{
           {"robot_width", 0.55}, {"robot_front", 0.70}, {"robot_rear", 0.20}}) {
    Geometry wider("tron", factory);
    const GeometryChange change = wider.Set(Request(wider, {{key, value}}));
    ASSERT_TRUE(change.ok) << change.problem.message;
    EXPECT_EQ(std::set<std::string>(change.changed.begin(), change.changed.end()),
              (std::set<std::string>{key, "robot_outline"}));
    EXPECT_EQ(wider.Params()["robot_outline"], json::array()) << key;
    EXPECT_EQ(wider.BodyOutline().size(), 4u) << key;
    // Read from the file it counts the same way, and a reset brings the outline back.
    Geometry again("tron", factory);
    ASSERT_TRUE(again.Load(wider.Text(), nullptr));
    EXPECT_EQ(again.BodyOutline(), wider.BodyOutline()) << key;
    ASSERT_TRUE(wider.Set(Request(wider, json::object(), {key})).ok);
    EXPECT_EQ(wider.BodyOutline().size(), 6u) << key;
  }
  // The user's own outline stays with it.
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"robot_width", 0.55}, {"robot_outline", kRectangle}})).ok);
  EXPECT_EQ(geometry.Params()["robot_outline"], kRectangle);
}

TEST(Geometry, TheBodyHasToCoverTheDriveWheels) {
  // The drive wheels of the Tron from above: 0.1125 m ahead and behind the axle, 0.17 to 0.225 m to each side.
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"robot_width", 0.44}}), "WHEELS_OUTSIDE", "robot_width");
  ExpectRefused(geometry, Request(geometry, {{"robot_rear", 0.10}}), "WHEELS_OUTSIDE", "robot_rear");
  ExpectRefused(geometry, Request(geometry, {{"robot_front", 0.11}, {"blade_ahead", 0.0}}), "WHEELS_OUTSIDE",
                "robot_front");
  // A wider track from the calibration drive pushes the wheels out of the body as well.
  ExpectRefused(geometry, Request(geometry, {{"track", 0.45}}), "WHEELS_OUTSIDE", "robot_width");
  const GeometryChange refused = geometry.Set(Request(geometry, {{"robot_width", 0.44}}));
  EXPECT_DOUBLE_EQ(refused.problem.data["wheel_width"].get<double>(), 0.055);
  EXPECT_DOUBLE_EQ(refused.problem.data["track"].get<double>(), 0.395);
  EXPECT_DOUBLE_EQ(refused.problem.data["wheel_radius"].get<double>(), 0.1125);
  // Up to the edge of the wheels is enough.
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"robot_width", 0.45}, {"robot_rear", 0.1125}})).ok);
  // The real outline of the Tron covers them.
  geometry = Tron();
  const json tron = {{0.605, 0.15}, {0.54, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {0.54, -0.235}, {0.605, -0.15}};
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"robot_outline", tron}})).ok);
  // A back narrower than the wheels, as a shape from a photo.
  const json narrow_back = {{0.6, -0.235}, {0.6, 0.235}, {0.0, 0.235}, {-0.12, 0.1}, {-0.12, -0.1}, {0.0, -0.235}};
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", narrow_back}}), "WHEELS_OUTSIDE", "robot_outline");
  // A notch into the right wheel, its corners all inside.
  const json notch = {{0.6, -0.235}, {0.6, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {-0.01, -0.235}, {0.0, -0.19},
                      {0.01, -0.235}};
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", notch}}), "WHEELS_OUTSIDE", "robot_outline");
  // A platform file that leaves its wheels out does not start.
  json wide = TronValues();
  wide["track"] = 0.45;
  EXPECT_THROW(Geometry("tron", wide), std::invalid_argument);
}

TEST(Geometry, AnOutlineHasToBeAListOfPairsWithThreePointsOrMore) {
  Geometry geometry = Tron();
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", 3}}), "INVALID_VALUE", "robot_outline");
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", json::array({0.6, 0.2, 0.1})}}), "INVALID_VALUE",
                "robot_outline");
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", json::array({json::array({0.6, 0.2, 0.0})})}}),
                "INVALID_VALUE", "robot_outline");
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", json::array({json::array({0.6, "a"})})}}),
                "INVALID_VALUE", "robot_outline");
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", json{{0.6, -0.2}, {0.6, 0.2}}}}), "INVALID_VALUE",
                "robot_outline");
  ExpectRefused(geometry, Request(geometry, {{"robot_outline", json{{2.0, -0.2}, {0.6, 0.2}, {0.0, 0.2}}}}),
                "OUT_OF_RANGE", "robot_outline");
  // An empty list is the rectangle again.
  EXPECT_TRUE(geometry.Set(Request(geometry, {{"robot_outline", json::array()}})).ok);
  EXPECT_EQ(geometry.Params()["robot_outline"], json::array());
}

// The footprint of the station is the platform's: in the answers, never set by hand or from the file.
TEST(Geometry, TheFootprintOfTheStationIsThePlatforms) {
  json values = TronValues();
  const json footprint = {{-0.05, 0.3}, {-0.05, -0.3}, {-0.55, -0.3}, {-0.55, 0.3}};
  values["dock_footprint"] = footprint;
  Geometry geometry("tron", values);
  EXPECT_EQ(geometry.Params()["dock_footprint"], footprint);
  EXPECT_EQ(geometry.Params()["robot_outline"], json::array());
  const json entry = geometry.Get()["settings"]["dock_footprint"];
  EXPECT_EQ(entry["type"], "points");
  EXPECT_EQ(entry["value"], footprint);
  EXPECT_EQ(entry["default"], footprint);
  EXPECT_FALSE(entry["stored"].get<bool>());
  EXPECT_FALSE(entry["settable"].get<bool>());
  ExpectRefused(geometry, Request(geometry, {{"dock_footprint", json::array()}}), "NOT_SETTABLE", "dock_footprint");
  ExpectRefused(geometry, Request(geometry, json::object(), {"dock_footprint"}), "NOT_SETTABLE", "dock_footprint");
  // An outline set by hand leaves it as it is, and the file keeps only the outline.
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"robot_outline", kRectangle}})).ok);
  EXPECT_EQ(geometry.Params()["dock_footprint"], footprint);
  EXPECT_EQ(geometry.Params()["robot_outline"].size(), 4u);
  EXPECT_EQ(json::parse(geometry.Text())["entries"].count("dock_footprint"), 0u);
  std::string why;
  EXPECT_FALSE(geometry.Load(R"({"entries": {"dock_footprint": []}})", &why));
  EXPECT_EQ(why, "dock_footprint is the platform's alone");
}

TEST(Geometry, TheFootprintOfTheStationHasThreePointsOrNoneWithinReach) {
  json values = TronValues();
  values["dock_footprint"] = json{{-0.05, 0.3}, {-0.55, 0.3}};
  EXPECT_THROW(Geometry("tron", values), std::invalid_argument);
  values["dock_footprint"] = json{{-0.05, 0.3}, {-1.6, 0.0}, {-0.55, 0.3}};
  EXPECT_THROW(Geometry("tron", values), std::invalid_argument);
  values["dock_footprint"] = json::array({0.1, 0.2});
  EXPECT_THROW(Geometry("tron", values), std::invalid_argument);
  values["dock_footprint"] = json::array();
  EXPECT_EQ(Geometry("tron", values).Params()["dock_footprint"], json::array());
}

TEST(Geometry, TheTurningRadiusReachesTheFarthestPointOfTheBody) {
  Geometry geometry = Tron();
  // The front corners of the box: 0.60 m ahead and 0.235 m to the side.
  EXPECT_NEAR(geometry.TurningRadius(), std::hypot(0.60, 0.235), 1e-9);
  // A rear longer than the front counts the same way.
  GeometryChange change = geometry.Set(Request(geometry, {{"robot_rear", 0.70}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_NEAR(geometry.TurningRadius(), std::hypot(0.70, 0.235), 1e-9);
  // With an outline its farthest point, here the tip of the nose.
  geometry = Tron();
  change = geometry.Set(Request(
      geometry, {{"robot_outline", json{{0.6, -0.235}, {0.7, 0.0}, {0.6, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}}}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_NEAR(geometry.TurningRadius(), 0.7, 1e-9);
}

TEST(Geometry, TheBodyOutlineIsTheOutlineOrElseTheBox) {
  Geometry geometry = Tron();
  EXPECT_EQ(geometry.BodyOutline(),
            (std::vector<Point>{{0.60, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {0.60, -0.235}}));
  const json nose{{0.6, -0.235}, {0.7, 0.0}, {0.6, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};
  GeometryChange change = geometry.Set(Request(geometry, {{"robot_outline", nose}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  ASSERT_EQ(geometry.BodyOutline().size(), 5u);
  EXPECT_EQ(geometry.BodyOutline()[1], (Point{0.7, 0.0}));
}

TEST(Geometry, BodyKeysBelowThePlatformsValueAreNamed) {
  Geometry geometry = Tron();
  EXPECT_TRUE(geometry.BelowDefault().empty());
  GeometryChange change = geometry.Set(Request(geometry, {{"robot_width", 0.46}, {"robot_rear", 0.115}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.below_default, (std::vector<std::string>{"robot_width", "robot_rear"}));
  EXPECT_EQ(geometry.BelowDefault(), change.below_default);
  // Larger is fine, and it does not take the others off the list.
  change = geometry.Set(Request(geometry, {{"robot_front", 0.65}}));
  ASSERT_TRUE(change.ok);
  EXPECT_EQ(change.below_default, (std::vector<std::string>{"robot_width", "robot_rear"}));
  change = geometry.Set(Request(geometry, json::object(), {"robot_width", "robot_rear"}));
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.below_default.empty());
}

TEST(Geometry, AnOutlineBelowThePlatformsBodyIsNamed) {
  Geometry geometry = Tron();
  const json narrow = {{0.6, -0.23}, {0.6, 0.23}, {-0.12, 0.23}, {-0.12, -0.23}};
  GeometryChange change = geometry.Set(Request(geometry, {{"robot_outline", narrow}}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.below_default, (std::vector<std::string>{"robot_outline"}));
  const json wide = {{0.62, -0.25}, {0.62, 0.25}, {-0.15, 0.25}, {-0.15, -0.25}};
  change = geometry.Set(Request(geometry, {{"robot_outline", wide}}));
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.below_default.empty());
}

TEST(Geometry, TheFileGivesTheEntriesBack) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.25}, {"robot_outline", kRectangle}})).ok);
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"antenna_y", -0.05}})).ok);
  const json file = json::parse(geometry.Text());
  EXPECT_EQ(file["version"], 2);
  EXPECT_EQ(file["entries"].size(), 3u);
  EXPECT_DOUBLE_EQ(file["entries"]["blade_ahead"].get<double>(), 0.25);

  Geometry again = Tron();
  std::string why;
  ASSERT_TRUE(again.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(again.Get(), geometry.Get());
  EXPECT_EQ(again.Params(), geometry.Params());
  EXPECT_EQ(again.version(), 2);
  EXPECT_EQ(again.Text(), geometry.Text());
}

// calibration.apply: the values of a result as Set would take them, and the note of it in the file and the params.
TEST(GeometryCalibration, ApplyTakesTheValuesAndNotesThem) {
  Geometry geometry = Tron();
  const GeometryChange change =
      geometry.ApplyCalibration("calib-1", {{"track", 0.401}, {"antenna_x", 0.1}}, 1793707470.6);
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_TRUE(change.stored);
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_DOUBLE_EQ(geometry.Value("track"), 0.401);
  const json applied = geometry.calibration_applied();
  EXPECT_EQ(applied["result_id"], "calib-1");
  EXPECT_EQ(applied["t"], 1793707470);
  EXPECT_EQ(applied["keys"], (json{"track", "antenna_x"}));
  EXPECT_EQ(applied["geometry_version"], 1);
  EXPECT_EQ(applied["values"].size(), 6u);
  EXPECT_DOUBLE_EQ(applied["values"]["track"].get<double>(), 0.401);
  EXPECT_DOUBLE_EQ(applied["values"]["ticks_per_m"].get<double>(), 1000.0);
  EXPECT_EQ(geometry.Params()["calibration_applied"], applied);

  // Through the file and back.
  Geometry again = Tron();
  std::string why;
  ASSERT_TRUE(again.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(again.calibration_applied(), applied);

  // None on purpose: the version stays, the note is new.
  ASSERT_TRUE(geometry.ApplyCalibration("calib-1", json::object(), 1793707500.0).ok);
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_EQ(geometry.calibration_applied()["keys"], json::array());
  EXPECT_EQ(geometry.calibration_applied()["geometry_version"], 1);
}

TEST(GeometryCalibration, ARefusedApplyChangesNothing) {
  Geometry geometry = Tron();
  const std::string text = geometry.Text();
  const GeometryChange change = geometry.ApplyCalibration("calib-1", {{"track", 2.0}}, 1.0);
  EXPECT_FALSE(change.ok);
  EXPECT_EQ(change.problem.reason, "OUT_OF_RANGE");
  EXPECT_EQ(change.problem.key, "track");
  EXPECT_TRUE(geometry.calibration_applied().is_null());
  EXPECT_EQ(geometry.Text(), text);
}

// An old OS writes no note, a broken note is none: the entries count either way.
TEST(GeometryCalibration, ABrokenNoteIsNone) {
  Geometry geometry = Tron();
  std::string why;
  ASSERT_TRUE(geometry.Load(R"({"entries": {"track": 0.4}, "calibration_applied": {"keys": []}})", &why)) << why;
  EXPECT_DOUBLE_EQ(geometry.Value("track"), 0.4);
  EXPECT_TRUE(geometry.calibration_applied().is_null());
  EXPECT_FALSE(json::parse(geometry.Text()).contains("calibration_applied"));
}

TEST(Geometry, AFileWithoutVersionOrEntriesIsTaken) {
  Geometry geometry = Tron();
  std::string why;
  ASSERT_TRUE(geometry.Load(R"({"entries": {"antenna_x": 0.12}})", &why)) << why;
  EXPECT_DOUBLE_EQ(geometry.Value("antenna_x"), 0.12);
  EXPECT_EQ(geometry.version(), 0);
  ASSERT_TRUE(geometry.Load("{}", &why));
  EXPECT_DOUBLE_EQ(geometry.Value("antenna_x"), 0.0);
  EXPECT_FALSE(geometry.Get()["settings"]["antenna_x"]["stored"].get<bool>());
}

TEST(Geometry, AKeyOfANewerVersionIsLeftOutAndTheRestHolds) {
  Geometry geometry = Tron();
  std::string why;
  ASSERT_TRUE(geometry.Load(R"({"version": 4, "entries": {"antenna_z": 1, "blade_ahead": 0.25},
                                "confirmed": {"antenna_z": 1}})",
                            &why));
  EXPECT_EQ(why, "antenna_z is no key of the geometry");
  EXPECT_DOUBLE_EQ(geometry.Value("blade_ahead"), 0.25);
  EXPECT_EQ(geometry.version(), 4);
}

TEST(Geometry, AFileThatIsWrongChangesNothing) {
  Geometry geometry = Tron();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"blade_ahead", 0.25}})).ok);
  const json before = geometry.Get();
  const std::string text = geometry.Text();
  const std::vector<std::string> wrong = {
      "",
      "not json",
      "[]",
      R"({"version": -1})",
      R"({"version": 1.5})",
      R"({"version": "1"})",
      R"({"entries": []})",
      R"({"entries": {"wheel_radius": 0.1}})",
      R"({"entries": {"imu_pitch": 0.1}})",
      R"({"entries": {"blade_ahead": "x"}})",
      R"({"entries": {"robot_width": 47}})",
      R"({"entries": {"blade_ahead": -0.5}})",
      R"({"entries": {"robot_outline": [[1, 2]]}})",
      R"({"entries": {"robot_outline": 5}})",
  };
  for (const auto& text_in : wrong) {
    std::string why;
    EXPECT_FALSE(geometry.Load(text_in, &why)) << text_in;
    EXPECT_FALSE(why.empty()) << text_in;
    EXPECT_EQ(geometry.Get(), before) << text_in;
    EXPECT_EQ(geometry.Text(), text) << text_in;
  }
  EXPECT_FALSE(geometry.Load("not json", nullptr));
}

// A body and a bar ahead of it, as a platform draws itself.
json Shaped() {
  json values = TronValues();
  values["robot_shape"] = json::array(
      {{{"id", "body"}, {"kind", "body"}, {"points", {{0.56, 0.2}, {-0.06, 0.2}, {-0.06, -0.2}, {0.56, -0.2}}}},
       {{"id", "bar"}, {"kind", "bumper"}, {"points", {{0.6, 0.14}, {0.55, 0.22}, {0.55, -0.22}, {0.6, -0.14}}}},
       {{"id", "stop"}, {"kind", "button"}, {"points", {{0.27, 0.0}}}, {"closed", false}}});
  return values;
}

TEST(GeometryShape, ThePlatformsShapeComesWithTheAnswerAndIsNotTheUsers) {
  Geometry geometry("tron", Shaped());
  const json shape = geometry.Get()["settings"]["robot_shape"];
  EXPECT_EQ(shape["type"], "shape");
  EXPECT_EQ(shape["unit"], "m");
  EXPECT_FALSE(shape["settable"].get<bool>());
  EXPECT_FALSE(shape["stored"].get<bool>());
  EXPECT_FALSE(shape.contains("confirmed"));
  ASSERT_EQ(shape["value"].size(), 3u);
  EXPECT_EQ(shape["value"][1], (json{{"id", "bar"}, {"kind", "bumper"},
                                     {"points", {{0.6, 0.14}, {0.55, 0.22}, {0.55, -0.22}, {0.6, -0.14}}},
                                     {"closed", true}}));
  EXPECT_EQ(shape["value"][2]["closed"], false);
  EXPECT_EQ(shape["default"], shape["value"]);
  EXPECT_EQ(Tron().Get()["settings"]["robot_shape"]["value"], json::array());
  EXPECT_FALSE(geometry.Params().contains("robot_shape"));
  ExpectRefused(geometry, Request(geometry, {{"robot_shape", json::array()}}), "NOT_SETTABLE", "robot_shape");
  ExpectRefused(geometry, Request(geometry, json::object(), {"robot_shape"}), "NOT_SETTABLE", "robot_shape");
  std::string why;
  EXPECT_FALSE(geometry.Load(R"({"entries": {"robot_shape": []}})", &why));
  // A change of the outline is no change of the shape.
  const GeometryChange change = geometry.Set(Request(geometry, {{"robot_outline", kRectangle}}));
  EXPECT_EQ(change.changed, (std::vector<std::string>{"robot_outline"}));
}

TEST(GeometryShape, AShapeBeyondTheLimitsOfTheInterfaceIsRefused) {
  const auto broken = [](const std::function<void(json&)>& change) {
    json values = Shaped();
    change(values["robot_shape"]);
    try {
      Geometry("tron", values);
    } catch (const std::invalid_argument& error) {
      return std::string(error.what());
    }
    return std::string();
  };
  EXPECT_EQ(broken([](json&) {}), "");
  EXPECT_EQ(broken([](json& shape) { shape = 5; }), "robot_shape: it must be a list of parts");
  EXPECT_EQ(broken([](json& shape) { shape[1]["id"] = "body"; }), "robot_shape: the part body comes twice");
  EXPECT_EQ(broken([](json& shape) { shape[1].erase("kind"); }), "robot_shape: a part needs id, kind and points");
  EXPECT_EQ(broken([](json& shape) { shape[1]["points"] = json::array(); }), "robot_shape: the part bar has no point");
  EXPECT_EQ(broken([](json& shape) { shape[1]["points"][0] = {2.0, 0.0}; }),
            "robot_shape: a point of the part bar is farther than 1.5 m from base_link");
  EXPECT_EQ(broken([](json& shape) { shape[1]["closed"] = 1; }), "robot_shape: closed of the part bar is no boolean");
  EXPECT_EQ(broken([](json& shape) {
              for (int i = 0; i < 201; ++i) shape[0]["points"].push_back({0.1, 0.0});
            }),
            "robot_shape: the part body has more than 200 points");
  EXPECT_EQ(broken([](json& shape) {
              for (int i = 0; i < 30; ++i) {
                shape.push_back({{"id", "p" + std::to_string(i)}, {"kind", "body"}, {"points", {{0.0, 0.0}}}});
              }
            }),
            "robot_shape: more than 32 parts");
  EXPECT_EQ(broken([](json& shape) {
              for (int part = 0; part < 6; ++part) {
                json points = json::array();
                for (int i = 0; i < 200; ++i) points.push_back({0.1, 0.0});
                shape.push_back({{"id", "p" + std::to_string(part)}, {"kind", "body"}, {"points", points}});
              }
            }),
            "robot_shape: more than 1000 points");
}

TEST(GeometryShape, ABodyThatLeavesOutAPartIsToldNotRefused) {
  Geometry geometry("tron", Shaped());
  EXPECT_TRUE(geometry.OutsideShape().empty());
  // The bar reaches 0.6 m ahead and 0.22 m aside: an outline cut at 0.58 m leaves it out by 2 cm.
  const json narrow = {{0.58, -0.235}, {0.58, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};
  GeometryChange change = geometry.Set(Request(geometry, {{"robot_outline", narrow}}));
  ASSERT_TRUE(change.ok);
  ASSERT_EQ(change.outside_shape.size(), 1u);
  EXPECT_EQ(change.outside_shape[0].part, "bar");
  EXPECT_NEAR(change.outside_shape[0].by, 0.02, 1e-9);
  EXPECT_EQ(geometry.OutsideShape().size(), 1u);
  // Half a millimetre is what a ruler does not tell apart.
  const json close = {{0.5995, -0.235}, {0.5995, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}};
  change = geometry.Set(Request(geometry, {{"robot_outline", close}}));
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.outside_shape.empty());
  // Without an outline the rectangle of width, front and rear counts.
  change = geometry.Set(Request(geometry, {{"robot_front", 0.59}}, {"robot_outline"}));
  ASSERT_TRUE(change.ok) << change.problem.message;
  ASSERT_EQ(change.outside_shape.size(), 1u);
  EXPECT_NEAR(change.outside_shape[0].by, 0.01, 1e-9);
}

// The Tron's dimensions on a platform that lets the user set the keys.
Geometry Open(const json& keys = {"wheel_radius", "wheel_width", "dock_contact_x"}) {
  json factory = TronValues();
  factory["settable"] = keys;
  return Geometry("tron", factory);
}

TEST(GeometryByPlatform, OnlyWhereThePlatformListsTheKey) {
  Geometry geometry = Open({"wheel_radius"});
  const json settings = geometry.Get()["settings"];
  EXPECT_TRUE(settings["wheel_radius"]["settable"].get<bool>());
  EXPECT_TRUE(settings["wheel_radius"]["confirmed"].is_null());
  for (const char* name : {"wheel_width", "dock_contact_x", "dock_footprint", "robot_shape"}) {
    EXPECT_FALSE(settings[name]["settable"].get<bool>()) << name;
  }
  ExpectRefused(geometry, Request(geometry, {{"wheel_width", 0.05}}), "NOT_SETTABLE", "wheel_width");
  const GeometryChange change = geometry.Set(Request(geometry, {{"wheel_radius", 0.09}}), 1000.0);
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.changed, std::vector<std::string>{"wheel_radius"});
  EXPECT_DOUBLE_EQ(geometry.Value("wheel_radius"), 0.09);
  EXPECT_EQ(geometry.Params()["stored"], json::array({"wheel_radius"}));
  EXPECT_EQ(geometry.Params()["confirmed"], json::array({"wheel_radius"}));
  // The rules hold as for the others: the range, and the wheels under the body.
  ExpectRefused(geometry, Request(geometry, {{"wheel_radius", 0.6}}), "OUT_OF_RANGE", "wheel_radius");
  ExpectRefused(geometry, Request(geometry, {{"wheel_radius", 0.4}}), "WHEELS_OUTSIDE", "robot_rear");
}

TEST(GeometryByPlatform, AListWithAnotherKeyStopsTheStart) {
  for (const json& keys : {json{"track"}, json{"dock_footprint"}, json{"nothing"}, json{1}, json("wheel_radius")}) {
    EXPECT_THROW(Open(keys), std::invalid_argument) << keys.dump();
  }
}

// An older version refuses a file with a key it does not let the user set, and with it the calibrated ones.
TEST(GeometryByPlatform, TheFileKeepsThemApartForAnOlderVersion) {
  Geometry geometry = Open();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"dock_contact_x", 0.35}, {"antenna_x", 0.1}}), 1000.0).ok);
  const json file = json::parse(geometry.Text());
  EXPECT_EQ(file["entries"], (json{{"antenna_x", 0.1}}));
  EXPECT_EQ(file["confirmed"], (json{{"antenna_x", 1000.0}}));
  EXPECT_EQ(file["by_platform"]["entries"], (json{{"dock_contact_x", 0.35}}));
  EXPECT_EQ(file["by_platform"]["confirmed"], (json{{"dock_contact_x", 1000.0}}));
  Geometry loaded = Open();
  std::string why;
  ASSERT_TRUE(loaded.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(why, "");
  EXPECT_EQ(loaded.Get(), geometry.Get());
  EXPECT_FALSE(json::parse(Open().Text()).contains("by_platform"));
}

TEST(GeometryByPlatform, WhatDoesNotFitIsLeftOutAndTheRestHolds) {
  Geometry geometry = Open();
  ASSERT_TRUE(geometry.Set(Request(geometry, {{"wheel_radius", 0.09}, {"antenna_x", 0.1}}), 1000.0).ok);
  // A platform that does not let the user set it any more.
  Geometry closed = Tron();
  std::string why;
  ASSERT_TRUE(closed.Load(geometry.Text(), &why));
  EXPECT_NE(why.find("wheel_radius"), std::string::npos) << why;
  EXPECT_DOUBLE_EQ(closed.Value("wheel_radius"), Tron().Value("wheel_radius"));
  EXPECT_DOUBLE_EQ(closed.Value("antenna_x"), 0.1);
  EXPECT_EQ(closed.Params()["confirmed"], json::array({"antenna_x"}));
  // A value the body does not cover any more.
  json file = json::parse(geometry.Text());
  file["by_platform"]["entries"]["wheel_radius"] = 0.4;
  Geometry wide = Open();
  ASSERT_TRUE(wide.Load(file.dump(), &why));
  EXPECT_NE(why, "");
  EXPECT_DOUBLE_EQ(wide.Value("wheel_radius"), Tron().Value("wheel_radius"));
  EXPECT_DOUBLE_EQ(wide.Value("antenna_x"), 0.1);
  // The contacts stay on their side whatever becomes of the wheels.
  Geometry turned = Open();
  ASSERT_TRUE(turned.Set(Request(turned, {{"dock_contact_x", 0.35}, {"wheel_width", 0.05}, {"wheel_radius", 0.09}}),
                         1000.0).ok);
  json both = json::parse(turned.Text());
  both["by_platform"]["entries"]["wheel_radius"] = 0.4;
  Geometry kept = Open();
  ASSERT_TRUE(kept.Load(both.dump(), &why));
  EXPECT_NE(why, "");
  EXPECT_DOUBLE_EQ(kept.Value("dock_contact_x"), 0.35);
  EXPECT_DOUBLE_EQ(kept.Value("wheel_width"), 0.05);
  EXPECT_DOUBLE_EQ(kept.Value("wheel_radius"), Tron().Value("wheel_radius"));
  EXPECT_EQ(kept.Params()["confirmed"], (json{"wheel_width", "dock_contact_x"}));
  // What breaks a rule without them refuses the file as before.
  file["entries"]["antenna_x"] = 0.5;
  file["entries"]["robot_front"] = 0.3;
  EXPECT_FALSE(Open().Load(file.dump(), &why));
}

TEST(GeometryByPlatform, TheContactsKeepTheirSideWhileThereMayBeAStation) {
  Geometry before = Open();
  ASSERT_LT(before.Value("dock_contact_x"), 0);
  const auto problem = [&before](double x, bool without_station) {
    Geometry after = before;
    EXPECT_TRUE(after.Set(Request(after, {{"dock_contact_x", x}})).ok);
    return StationKeepsSide(before, after, without_station);
  };
  for (const double x : {0.3, 0.0}) {
    ASSERT_TRUE(problem(x, false)) << x;
    EXPECT_EQ(problem(x, false)->reason, "STATION_RECORDED");
    EXPECT_EQ(problem(x, false)->key, "dock_contact_x");
    EXPECT_FALSE(problem(x, true)) << x;
  }
  EXPECT_FALSE(problem(-0.3, false));
  // Back to the platform's value is a change of the side as well.
  ASSERT_TRUE(before.Set(Request(before, {{"dock_contact_x", 0.3}})).ok);
  Geometry reset = before;
  ASSERT_TRUE(reset.Set(Request(reset, json::object(), {"dock_contact_x"})).ok);
  EXPECT_TRUE(StationKeepsSide(before, reset, false));
  // From the front to none.
  Geometry none = before;
  ASSERT_TRUE(none.Set(Request(none, {{"dock_contact_x", 0.0}})).ok);
  EXPECT_TRUE(StationKeepsSide(before, none, false));
}

TEST(GeometryConfirmed, AKeySetOrConfirmedCarriesItsTime) {
  Geometry geometry = Tron();
  EXPECT_TRUE(geometry.Get()["settings"]["track"]["confirmed"].is_null());
  EXPECT_FALSE(geometry.Get()["settings"]["wheel_radius"].contains("confirmed"));
  GeometryChange change = geometry.Set(Request(geometry, {{"track", 0.40}}), 1000.0);
  ASSERT_TRUE(change.ok);
  EXPECT_EQ(geometry.Get()["settings"]["track"]["confirmed"], 1000.0);
  EXPECT_EQ(geometry.version(), 1);
  // Confirming alone saves and tells the others, but is no change of a value.
  json request = {{"version", 1}, {"confirm", {"antenna_x", "robot_outline"}}};
  change = geometry.Set(request, 2000.0);
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_TRUE(change.stored);
  EXPECT_TRUE(change.changed.empty());
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_EQ(geometry.Get()["settings"]["antenna_x"]["confirmed"], 2000.0);
  EXPECT_FALSE(geometry.Get()["settings"]["antenna_x"]["stored"].get<bool>());
  EXPECT_EQ(geometry.Params()["confirmed"], json::array({"robot_outline", "antenna_x", "track"}));
  // The file keeps it.
  Geometry loaded = Tron();
  std::string why;
  ASSERT_TRUE(loaded.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(loaded.Get(), geometry.Get());
  EXPECT_EQ(json::parse(geometry.Text())["confirmed"], (json{{"antenna_x", 2000.0}, {"robot_outline", 2000.0},
                                                             {"track", 1000.0}}));
  // A key back at the platform's value is no longer confirmed.
  change = geometry.Set(Request(geometry, json::object(), {"track"}), 3000.0);
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(geometry.Get()["settings"]["track"]["confirmed"].is_null());
  EXPECT_FALSE(json::parse(Tron().Text()).contains("confirmed"));

  ExpectRefused(geometry, {{"version", geometry.version()}, {"confirm", {"wheel_radius"}}}, "NOT_SETTABLE",
                "wheel_radius");
  ExpectRefused(geometry, {{"version", geometry.version()}, {"confirm", {"nothing"}}}, "UNKNOWN_KEY", "nothing");
  ExpectRefused(geometry, {{"version", geometry.version()}, {"confirm", "track"}}, "INVALID_REQUEST", "");
  ExpectRefused(geometry, {{"version", geometry.version()}, {"confirm", {"track"}}, {"reset", {"track"}}},
                "INVALID_REQUEST", "track");
  EXPECT_FALSE(loaded.Load(R"({"confirmed": {"wheel_radius": 1}})", &why));
  EXPECT_FALSE(loaded.Load(R"({"confirmed": {"track": "now"}})", &why));
}

TEST(GeometryEvent, WarnsWhenTheBodyLeavesOutAPartOfTheShape) {
  TestCore core{LogicConfig{}};
  core.SetShapeOutside(R"([{"part": "bar", "by": 0.02}])");
  core.GeometryChanged({"robot_outline"}, {}, 5);
  auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  json details = events[0].details;
  EXPECT_EQ(details["reason"], "SHAPE_OUTSIDE");
  EXPECT_EQ(details["severity"], "warning");
  EXPECT_EQ(details["outside_shape"], (json::array({{{"part", "bar"}, {"by", 0.02}}})));
  EXPECT_EQ(details["message"], "The dimensions of the mower changed: robot_outline. The body leaves out bar of the "
                                "shape of the mower: check the outline");
  // Below the platform's value as well: that reason counts, the parts are named all the same.
  core.GeometryChanged({"robot_outline"}, {"robot_outline"}, 6);
  events = core.TakeEvents();
  EXPECT_EQ(events[0].details["reason"], "BELOW_DEFAULT");
  EXPECT_EQ(events[0].details["outside_shape"].size(), 1u);
  core.SetShapeOutside("[]");
  core.GeometryChanged({"robot_outline"}, {}, 7);
  events = core.TakeEvents();
  EXPECT_FALSE(events[0].details.contains("outside_shape"));
  EXPECT_EQ(events[0].details["severity"], "info");
}

TEST(GeometryEvent, NamesWhatChangedAndStaysInfoWithoutASmallerBody) {
  TestCore core{LogicConfig{}};
  core.GeometryChanged({"blade_ahead", "antenna_x"}, {}, 3);
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, "GEOMETRY_CHANGED");
  const json& details = events[0].details;
  EXPECT_EQ(details["changed"], json::array({"blade_ahead", "antenna_x"}));
  EXPECT_EQ(details["below_default"], json::array());
  EXPECT_EQ(details["version"], 3);
  EXPECT_EQ(details["severity"], "info");
  EXPECT_FALSE(details.contains("reason"));
  EXPECT_FALSE(details.contains("resume"));
  EXPECT_EQ(details["message"], "The dimensions of the mower changed: blade_ahead, antenna_x");
  EXPECT_TRUE(details.contains("x"));
}

TEST(GeometryEvent, WarnsWithTheReasonWhenTheBodyIsBelowThePlatformsValue) {
  TestCore core{LogicConfig{}};
  core.GeometryChanged({"robot_width", "robot_rear"}, {"robot_width"}, 4);
  const auto events = core.TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  const json& details = events[0].details;
  EXPECT_EQ(details["reason"], "BELOW_DEFAULT");
  EXPECT_EQ(details["severity"], "warning");
  EXPECT_EQ(details["below_default"], json::array({"robot_width"}));
  EXPECT_FALSE(details.contains("resume"));
  EXPECT_EQ(details["message"],
            "The dimensions of the mower changed: robot_width, robot_rear. robot_width below the platform's value: "
            "check the measurement");
}

json TronWithFixed() {
  json values = TronValues();
  values["calibration_fixed"] = {"antenna_y"};
  return values;
}

// calibration_fixed: the calibrated keys the calibration drive leaves as they are, the platform's list until the
// user sets one.
TEST(GeometryFixed, NoneWithoutAListOfThePlatform) {
  const Geometry geometry = Tron();
  const json fixed = geometry.Get()["calibration_fixed"];
  EXPECT_EQ(fixed["value"], json::array());
  EXPECT_EQ(fixed["default"], json::array());
  EXPECT_EQ(fixed["stored"], false);
  EXPECT_EQ(geometry.Params()["calibration_fixed"], json::array());
  EXPECT_FALSE(json::parse(geometry.Text()).contains("calibration_fixed"));
}

TEST(GeometryFixed, ThePlatformsListCountsUntilTheUserSetsOne) {
  Geometry geometry("tron", TronWithFixed());
  EXPECT_EQ(geometry.Get()["calibration_fixed"],
            (json{{"value", {"antenna_y"}}, {"default", {"antenna_y"}}, {"stored", false}}));
  EXPECT_EQ(geometry.Params()["calibration_fixed"], json::array({"antenna_y"}));

  // In the order of the keys, each once.
  const GeometryChange change =
      geometry.Set({{"version", 0}, {"calibration_fixed", {"track", "antenna_y", "track"}}}, 5.0);
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_TRUE(change.stored);
  EXPECT_EQ(change.changed, std::vector<std::string>{"calibration_fixed"});
  EXPECT_EQ(geometry.version(), 1);
  EXPECT_EQ(geometry.Get()["calibration_fixed"],
            (json{{"value", {"antenna_y", "track"}}, {"default", {"antenna_y"}}, {"stored", true}}));
  EXPECT_EQ(geometry.Params()["calibration_fixed"], (json{"antenna_y", "track"}));
  EXPECT_EQ(json::parse(geometry.Text())["calibration_fixed"], (json{"antenna_y", "track"}));

  // Through the file and back.
  Geometry again("tron", TronWithFixed());
  std::string why;
  ASSERT_TRUE(again.Load(geometry.Text(), &why)) << why;
  EXPECT_EQ(again.Get(), geometry.Get());
  EXPECT_EQ(again.Text(), geometry.Text());

  // None on purpose is a list of its own.
  ASSERT_TRUE(geometry.Set({{"version", 1}, {"calibration_fixed", json::array()}}).ok);
  EXPECT_EQ(geometry.version(), 2);
  EXPECT_EQ(geometry.Get()["calibration_fixed"],
            (json{{"value", json::array()}, {"default", {"antenna_y"}}, {"stored", true}}));
  EXPECT_EQ(json::parse(geometry.Text())["calibration_fixed"], json::array());

  // Back to the platform's.
  const GeometryChange reset = geometry.Set({{"version", 2}, {"reset", {"calibration_fixed"}}});
  ASSERT_TRUE(reset.ok) << reset.problem.message;
  EXPECT_EQ(reset.changed, std::vector<std::string>{"calibration_fixed"});
  EXPECT_EQ(geometry.version(), 3);
  EXPECT_EQ(geometry.Get()["calibration_fixed"],
            (json{{"value", {"antenna_y"}}, {"default", {"antenna_y"}}, {"stored", false}}));
  EXPECT_FALSE(json::parse(geometry.Text()).contains("calibration_fixed"));
}

// Entering the list that counts already stores it, but is no news.
TEST(GeometryFixed, TheSameListKeepsTheVersion) {
  Geometry geometry("tron", TronWithFixed());
  const GeometryChange change = geometry.Set({{"version", 0}, {"calibration_fixed", {"antenna_y"}}});
  ASSERT_TRUE(change.ok);
  EXPECT_TRUE(change.stored);
  EXPECT_TRUE(change.changed.empty());
  EXPECT_EQ(geometry.version(), 0);
  EXPECT_EQ(geometry.Get()["calibration_fixed"]["stored"], true);
  const GeometryChange again = geometry.Set({{"version", 0}, {"calibration_fixed", {"antenna_y"}}});
  ASSERT_TRUE(again.ok);
  EXPECT_FALSE(again.stored);
}

TEST(GeometryFixed, TogetherWithValuesAllOrNothing) {
  Geometry geometry = Tron();
  const GeometryChange change =
      geometry.Set({{"version", 0}, {"settings", {{"antenna_y", 0.01}}}, {"calibration_fixed", {"antenna_y"}}}, 7.0);
  ASSERT_TRUE(change.ok) << change.problem.message;
  EXPECT_EQ(change.changed, (std::vector<std::string>{"antenna_y", "calibration_fixed"}));
  EXPECT_EQ(geometry.version(), 1);
  ExpectRefused(geometry, {{"version", 1}, {"settings", {{"track", 2.0}}}, {"calibration_fixed", json::array()}},
                "OUT_OF_RANGE", "track");
}

TEST(GeometryFixed, OnlyKeysTheCalibrationMeasures) {
  Geometry geometry = Tron();
  for (const json& list : {json("antenna_y"), json{{"antenna_y", true}}, json{1}, json{"robot_width"},
                           json{"antenna_z"}, json{"antenna_y", "wheel_radius"}, json()}) {
    ExpectRefused(geometry, {{"version", 0}, {"calibration_fixed", list}}, "INVALID_VALUE", "calibration_fixed");
  }
  ExpectRefused(geometry, {{"version", 0}, {"calibration_fixed", {"track"}}, {"reset", {"calibration_fixed"}}},
                "INVALID_REQUEST", "calibration_fixed");
  json platform = TronValues();
  platform["calibration_fixed"] = {"robot_width"};
  EXPECT_THROW(Geometry("tron", platform), std::invalid_argument);
  platform["calibration_fixed"] = "antenna_y";
  EXPECT_THROW(Geometry("tron", platform), std::invalid_argument);
}

TEST(GeometryFixed, AFileWithAWrongListChangesNothing) {
  Geometry geometry("tron", TronWithFixed());
  const std::string text = geometry.Text();
  std::string why;
  EXPECT_FALSE(geometry.Load(R"({"calibration_fixed": ["robot_width"]})", &why));
  EXPECT_NE(why.find("calibration_fixed"), std::string::npos) << why;
  EXPECT_FALSE(geometry.Load(R"({"calibration_fixed": "antenna_y"})", &why));
  EXPECT_EQ(geometry.Text(), text);
  ASSERT_TRUE(geometry.Load(R"({"calibration_fixed": []})", &why)) << why;
  EXPECT_EQ(geometry.Params()["calibration_fixed"], json::array());
}

// A value the calibration leaves alone is still the user's to set, and a calibration.apply notes it like the others.
TEST(GeometryFixed, TheValueItselfStaysSettable) {
  Geometry geometry("tron", TronWithFixed());
  ASSERT_TRUE(geometry.Set({{"version", 0}, {"settings", {{"antenna_y", 0.02}}}}).ok);
  EXPECT_DOUBLE_EQ(geometry.Value("antenna_y"), 0.02);
  ASSERT_TRUE(geometry.ApplyCalibration("calib-1", {{"track", 0.401}}, 1.0).ok);
  EXPECT_DOUBLE_EQ(geometry.calibration_applied()["values"]["antenna_y"].get<double>(), 0.02);
}

}  // namespace
}  // namespace mowbite_logic
