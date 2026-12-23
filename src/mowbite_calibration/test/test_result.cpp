#include <gtest/gtest.h>
#include <stdlib.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

#include "mowbite_calibration/result.h"

namespace mowbite_calibration {
namespace {

Ending Done() {
  Ending ending;
  ending.id = "calib-1793707200";
  ending.time = 1793707470.0;
  ending.reason = "DONE";
  ending.message = "The calibration drive ran to its end";
  ending.recording = "/data/calibration/recordings/calib-20261103T120000Z.jsonl.gz";
  ending.geometry_version = 7;
  return ending;
}

json Value(const std::string& name, double value, double old, bool ok) {
  return json{{"name", name}, {"value", value}, {"unit", "m"},   {"old", old},
              {"sigma", 0.004}, {"quality", ok ? "good" : "poor"}, {"ok", ok}, {"warning", nullptr}};
}

json Evaluation() {
  return json{{"ready", true},
              {"version", 1},
              {"based_on", {{"m", 12.0}, {"turns", 6}, {"runs", 1}}},
              {"warnings", json::array()},
              {"values", json::array({Value("ticks_per_m", 941.0, 1000.0, true),
                                      Value("wheel_distance_m", 0.396, 0.395, true),
                                      Value("antenna_offset_x", 0.097, 0.0, true),
                                      Value("antenna_offset_y", 0.001, 0.0, true),
                                      Value("imu_roll", 0.035, 0.0, true), Value("imu_pitch", -0.026, 0.0, false)})},
              {"info", {{"gyro_scale", 1.01}, {"gnss_delay_s", 0.1}}}};
}

TEST(Result, EveryValueGetsItsKeyOfTheGeometry) {
  const json result = Compose(Done(), Evaluation());
  EXPECT_EQ(result["status"], "done");
  EXPECT_EQ(result["id"], "calib-1793707200");
  EXPECT_EQ(result["recording"], Done().recording);
  EXPECT_EQ(result["geometry_version"], 7);
  EXPECT_EQ(result["reason"], "DONE");
  ASSERT_EQ(result["values"].size(), 6u);
  const std::vector<std::string> keys = {"ticks_per_m", "track", "antenna_x", "antenna_y", "imu_roll", "imu_pitch"};
  for (size_t i = 0; i < keys.size(); i++) EXPECT_EQ(result["values"][i]["key"], keys[i]);
  EXPECT_EQ(result["values"][0]["old"], 1000.0);
  EXPECT_EQ(result["info"]["gyro_scale"], 1.01);
  EXPECT_EQ(result["based_on"]["turns"], 6);
  EXPECT_EQ(result["summary"], "5 of 6 values ok");
  // The antenna moves by 9.7 cm: the station has to be recorded again.
  EXPECT_TRUE(result["station_again"].get<bool>());
  EXPECT_EQ(GeometryKey("imu_yaw"), "");
}

// The header's fixed: the names of the evaluation for the keys of robot.geometry.calibration_fixed, sorted, each once.
TEST(Result, FixedKeysByTheirNamesOfTheEvaluation) {
  EXPECT_EQ(FixedNames({}), json::array());
  EXPECT_EQ(FixedNames({"antenna_y"}), json::array({"antenna_offset_y"}));
  EXPECT_EQ(FixedNames({"track", "antenna_y", "imu_roll", "track", "ticks_per_m", "antenna_x", "imu_pitch"}),
            (json{"antenna_offset_x", "antenna_offset_y", "imu_pitch", "imu_roll", "ticks_per_m", "wheel_distance_m"}));
  // A key the evaluation has no value for is none of its names.
  EXPECT_EQ(FixedNames({"robot_width", "antenna_y"}), json::array({"antenna_offset_y"}));
  for (const auto& name : FixedNames({"track", "antenna_x", "antenna_y", "imu_roll", "imu_pitch", "ticks_per_m"})) {
    EXPECT_FALSE(GeometryKey(name.get<std::string>()).empty());
  }
}

TEST(Result, TheStationStaysWithASmallOrRejectedChangeOfTheAntenna) {
  json evaluation = Evaluation();
  evaluation["values"][2] = Value("antenna_offset_x", 0.015, 0.0, true);
  EXPECT_FALSE(Compose(Done(), evaluation)["station_again"].get<bool>());
  evaluation["values"][2] = Value("antenna_offset_x", 0.2, 0.0, false);
  EXPECT_FALSE(Compose(Done(), evaluation)["station_again"].get<bool>());
  evaluation["values"][3] = Value("antenna_offset_y", -0.03, 0.0, true);
  EXPECT_TRUE(Compose(Done(), evaluation)["station_again"].get<bool>());
  // A value without numbers is no reason.
  evaluation["values"][3]["value"] = nullptr;
  EXPECT_FALSE(Compose(Done(), evaluation)["station_again"].get<bool>());
}

TEST(Result, FieldsOfAnotherTypeCountAsMissing) {
  json evaluation = Evaluation();
  evaluation["values"][0]["name"] = 7;
  evaluation["values"][1]["ok"] = "yes";
  evaluation["values"][2]["ok"] = 1;
  json result;
  ASSERT_NO_THROW(result = Compose(Done(), evaluation));
  EXPECT_EQ(result["status"], "done");
  EXPECT_EQ(result["values"][0]["key"], nullptr);
  EXPECT_FALSE(result["station_again"].get<bool>());
  EXPECT_EQ(result["summary"], "3 of 6 values ok");
  // A ready that is no bool counts as not ready: the values that are ok make it partial.
  evaluation["ready"] = "true";
  ASSERT_NO_THROW(result = Compose(Done(), evaluation));
  EXPECT_EQ(result["status"], "partial");
}

TEST(Result, StatusWithoutEvaluationOrWithoutAWholeDrive) {
  const json missing = Compose(Done(), json());
  EXPECT_EQ(missing["status"], "not_evaluated");
  EXPECT_EQ(missing["values"], json::array());
  EXPECT_EQ(missing["recording"], Done().recording);
  EXPECT_EQ(missing["geometry_version"], 7);
  EXPECT_EQ(missing["summary"], "Not evaluated: the recording is kept for later");

  const json rejected = Compose(Done(), json{{"error", "no gps lines"}});
  EXPECT_EQ(rejected["status"], "failed");
  EXPECT_EQ(rejected["error"], "no gps lines");
  EXPECT_EQ(rejected["summary"], "The evaluation found no usable values");

  json short_data = Evaluation();
  short_data["ready"] = false;
  for (auto& value : short_data["values"]) value["ok"] = false;
  EXPECT_EQ(Compose(Done(), short_data)["status"], "failed");

  Ending stopped = Done();
  stopped.reason = "NO_RTK";
  const json ended = Compose(stopped, json());
  EXPECT_EQ(ended["status"], "failed");
  EXPECT_EQ(ended["summary"], "The drive stopped: NO_RTK");
}

// ticks_per_m 928.1 +- 5.73 where 4.64 is needed, the distance between the wheels without ticks; the
// values that are ok can be taken, one more round would likely make ticks_per_m ok.
TEST(Result, NotReadyWithValuesThatAreOkIsPartial) {
  json evaluation = Evaluation();
  evaluation["ready"] = false;
  evaluation["values"][0]["ok"] = false;
  evaluation["values"][1]["ok"] = false;
  evaluation["values"][1]["skipped"] = true;
  evaluation["one_more_round"] = json::array({"ticks_per_m"});
  evaluation["based_on"]["recordings"] = 2;
  const json result = Compose(Done(), evaluation);
  EXPECT_EQ(result["status"], "partial");
  EXPECT_EQ(result["one_more_round"], json::array({"ticks_per_m"}));
  EXPECT_EQ(result["based_on"]["recordings"], 2);
  EXPECT_EQ(result["values"][1]["skipped"], true);
  EXPECT_EQ(result["summary"],
            "3 of 5 values ok, not yet all that are needed: one more round would likely make ticks_per_m ok, "
            "imu_pitch is not ok");
}

// A value the platform cannot measure is not counted, and without a round that would help the summary names what
// is not ok: antenna_offset_y 0.010 +- 0.0248 where 0.0100 is needed, the same after every drive.
TEST(Result, TheSummaryLeavesOutSkippedValuesAndNamesTheOnesNotOk) {
  json evaluation = Evaluation();
  evaluation["ready"] = false;
  evaluation["values"][1]["ok"] = false;
  evaluation["values"][1]["skipped"] = true;
  evaluation["values"][3]["ok"] = false;
  evaluation["values"][5]["ok"] = true;
  evaluation["one_more_round"] = json::array();
  json result = Compose(Done(), evaluation);
  EXPECT_EQ(result["status"], "partial");
  EXPECT_EQ(result["summary"], "4 of 5 values ok, not yet all that are needed: antenna_offset_y is not ok");
  evaluation["values"][5]["ok"] = false;
  EXPECT_EQ(Compose(Done(), evaluation)["summary"],
            "3 of 5 values ok, not yet all that are needed: antenna_offset_y, imu_pitch are not ok");
  // Ready without the skipped one: all that count are ok.
  evaluation["ready"] = true;
  evaluation["values"][3]["ok"] = true;
  evaluation["values"][5]["ok"] = true;
  result = Compose(Done(), evaluation);
  EXPECT_EQ(result["status"], "done");
  EXPECT_EQ(result["summary"], "5 of 5 values ok");
  // A skipped that is no bool counts as measured.
  evaluation["values"][1]["skipped"] = "yes";
  EXPECT_EQ(Compose(Done(), evaluation)["summary"], "5 of 6 values ok");
}

TEST(Result, TheLimitsOfTheDimensionsGoToTheEvaluation) {
  const json limits = {{"imu_pitch", {-0.008, 0.166}}, {"imu_roll", {-0.087, 0.087}}};
  EXPECT_EQ(EvaluationLimits({{"imu_pitch", 0.079}, {"limits", limits}}), limits);
  // Neither a key the evaluation does not know nor a pair it would refuse.
  EXPECT_EQ(EvaluationLimits({{"limits", {{"blade_ahead", {0, 1}}, {"imu_roll", {0.1, 0.1}}, {"imu_pitch", "wide"}}}}),
            json::object());
  EXPECT_EQ(EvaluationLimits(json::object()), json::object());
  EXPECT_EQ(EvaluationLimits(json()), json::object());
}

TEST(Result, WrittenWhole) {
  char pattern[] = "/tmp/mowbite_result_XXXXXX";
  const std::string folder = mkdtemp(pattern);
  const std::string path = folder + "/calibration/result.json";
  std::string why;
  ASSERT_TRUE(WriteWhole(path, "{\"a\": 1}\n", &why)) << why;
  ASSERT_TRUE(WriteWhole(path, "{\"a\": 2}\n", &why)) << why;
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_EQ(text.str(), "{\"a\": 2}\n");
  // Nothing is left beside it.
  EXPECT_EQ(std::distance(std::filesystem::directory_iterator(folder + "/calibration"),
                          std::filesystem::directory_iterator()),
            1);
  EXPECT_FALSE(WriteWhole("/proc/no/such/result.json", "x", &why));
  EXPECT_FALSE(why.empty());
  std::filesystem::remove_all(folder);
}

}  // namespace
}  // namespace mowbite_calibration
