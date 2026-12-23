#include <gtest/gtest.h>
#include <stdlib.h>

#include <filesystem>
#include <fstream>
#include <iterator>

#include "mowbite_map/frame_change.h"
#include "mowbite_map/frame_files.h"
#include "mowbite_map/map_store.h"
#include "mowbite_map/sha256.h"

using namespace mowbite_map;
namespace fs = std::filesystem;

namespace {

constexpr size_t kMax = 100000;
const Datum kAachen{50.775, 6.084, 230.0};
const char kMap[] = R"({"areas": [{"id": "lawn", "properties": {"type": "mow"}, "outline":
  [{"x": 40, "y": 0}, {"x": 50, "y": 0}, {"x": 50, "y": 9}]}],
  "docking_stations": [{"id": "dock", "position": {"x": 30, "y": 0}, "heading": 0}]})";

// As the import from OpenMower writes it.
const char kUntied[] = R"({"schema": 1, "datum_lat": 50.775, "datum_long": 6.084, "datum_height": 230.0})";

class FrameFiles : public ::testing::Test {
 protected:
  FrameFiles() {
    std::string pattern = (fs::temp_directory_path() / "mowbite_frame_test_XXXXXX").string();
    dir_ = ::mkdtemp(pattern.data());
  }
  ~FrameFiles() override {
    std::error_code ec;
    fs::remove_all(dir_, ec);
  }
  void Write(const fs::path& name, const std::string& text) {
    fs::create_directories((dir_ / name).parent_path());
    std::ofstream(dir_ / name, std::ios::binary) << text;
  }
  json Read(const fs::path& name) {
    std::ifstream file(dir_ / name, std::ios::binary);
    return json::parse(std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>()), nullptr,
                       false);
  }
  void Step() {
    const FrameStep step = ChangeFrameOfFiles(dir_.string(), kMax);
    ASSERT_TRUE(step.ok) << step.text;
  }
  MapStore Store() {
    return MapStore(dir_.string(), kMax);
  }

  fs::path dir_;
};

}  // namespace

TEST_F(FrameFiles, OpensTheMapAndKeepsItsDatumTied) {
  Write("map.json", kMap);
  Write("map.json.bak", kMap);
  ASSERT_EQ(Store().SaveDatum(kAachen, Sha256Hex(kMap)), "");
  Step();
  const json map = Read("map.json");
  EXPECT_EQ(map["frame"], "utm");
  EXPECT_EQ(map["areas"][0]["outline"][1]["x"], 50.0);
  EXPECT_EQ(map["areas"][0]["frame_open"]["points"].size(), 4u);
  EXPECT_TRUE(map["areas"][0]["frame_open"]["hint"].is_null());
  EXPECT_TRUE(map["docking_stations"][0].contains("frame_open"));
  EXPECT_FALSE(fs::exists(dir_ / "map.json.bak")) << "a map of the old frame that could come back";
  EXPECT_EQ(Store().LoadDatum().map_sha256, Store().Load().sha256);
}

TEST_F(FrameFiles, AMapStillFromOpenMowerStays) {
  Write("map.json", kMap);
  Write("migrate.json", json{{"sources", {{"ros/map.json", {{"sha256", Sha256Hex(kMap)}}}}}}.dump());
  Write("map_datum.json", kUntied);
  Step();
  EXPECT_FALSE(Read("map.json")["areas"][0].contains("frame_open"));
  EXPECT_FALSE(Read("map.json")["docking_stations"][0].contains("frame_open"));
  EXPECT_EQ(Read("map.json")["areas"][0]["outline"][1]["x"], 50.0);
  EXPECT_EQ(Store().LoadDatum().map_sha256, Store().Load().sha256);
}

TEST_F(FrameFiles, AMapChangedSinceOpenMowerIsAsked) {
  Write("map.json", kMap);
  Write("migrate.json", json{{"sources", {{"ros/map.json", {{"sha256", Sha256Hex("other")}}}}}}.dump());
  Write("map_datum.json", kUntied);
  Step();
  EXPECT_EQ(Read("map.json")["areas"][0]["frame_open"]["hint"], "drawn");
}

TEST_F(FrameFiles, ADatumOfAnotherMapStaysUntied) {
  Write("map.json", kMap);
  ASSERT_EQ(Store().SaveDatum(kAachen, Sha256Hex("other")), "");
  Step();
  EXPECT_NE(Store().LoadDatum().map_sha256, Store().Load().sha256);
  EXPECT_TRUE(Read("map.json")["areas"][0].contains("frame_open"));
}

TEST_F(FrameFiles, TheMapBeforeCountsWhereMapJsonIsBroken) {
  Write("map.json", "{");
  Write("map.json.bak", kMap);
  ASSERT_EQ(Store().SaveDatum(kAachen, Sha256Hex(kMap)), "");
  Step();
  EXPECT_TRUE(Read("map.json")["areas"][0].contains("frame_open"));
  EXPECT_FALSE(fs::exists(dir_ / "map.json.bak"));
}

TEST_F(FrameFiles, TurnsThePlacesOfTheOtherFiles) {
  ASSERT_EQ(Store().SaveGardenDatum(kAachen), "");
  Write("drive-on-lock.json", R"({"locked": true, "x": 40.0, "y": 0.0})");
  Write("obstacles/list.json", R"({"next_id": 3, "entries": [{"id": 1, "x": 0.0, "y": 50.0, "r": 0.2}, 7]})");
  Write("checkpoint.json", R"({"version": 1, "job_id": "j", "area": 2, "area_id": "back", "path": 4, "index": 70,
    "fingerprint": "f", "tasks": ["front", "back"], "task": 1, "left_out": [{"path": 1}], "retry_index": 5,
    "left_out_pieces": 2, "left_out_m": 3.5})");
  Step();
  const FrameChange change(kAachen);
  const json lock = Read("drive-on-lock.json"), list = Read("obstacles/list.json"), job = Read("checkpoint.json");
  EXPECT_EQ(lock["locked"], true);
  EXPECT_NEAR(lock["y"].get<double>(), change.ToGrid({40, 0}).y, 1e-9);
  EXPECT_NEAR(list["entries"][0]["x"].get<double>(), change.ToGrid({0, 50}).x, 1e-9);
  EXPECT_EQ(list["entries"][0]["r"], 0.2);
  EXPECT_EQ(list["entries"][1], 7);
  EXPECT_EQ(job, json::parse(R"({"version": 1, "job_id": "j", "area": 2, "area_id": "back", "path": 0, "index": 0,
    "fingerprint": "", "tasks": ["front", "back"], "task": 1, "left_out_pieces": 2, "left_out_m": 3.5})"));
}

TEST_F(FrameFiles, TurnsTheTracksAndKeepsTheirOrder) {
  ASSERT_EQ(Store().SaveGardenDatum(kAachen), "");
  const std::string lines = R"({"type":"new_segment","attributes":{"blades":true},"points":[[40.0,0.0],[41.0,0.5]]}
{"type":"append_points","points":[[0.0,50.0],"odd"]}
{"type":"append_po)";
  Write("position_history/100_a.jsonl", lines);
  Write("position_history/200_b.jsonl", lines);
  Write("position_history/note.txt", "stays");
  const auto old = fs::file_time_type::clock::now() - std::chrono::hours(5);
  fs::last_write_time(dir_ / "position_history/200_b.jsonl", old);
  fs::last_write_time(dir_ / "position_history/100_a.jsonl", old - std::chrono::hours(5));
  Step();
  const FrameChange change(kAachen);
  std::ifstream in(dir_ / "position_history/100_a.jsonl");
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  const json first = json::parse(line);
  EXPECT_EQ(first["attributes"]["blades"], true);
  EXPECT_NEAR(first["points"][0][1].get<double>(), change.ToGrid({40, 0}).y, 6e-4);
  ASSERT_TRUE(std::getline(in, line));
  EXPECT_NEAR(json::parse(line)["points"][0][0].get<double>(), change.ToGrid({0, 50}).x, 6e-4);
  EXPECT_FALSE(std::getline(in, line)) << "half a line stayed";
  EXPECT_LT(fs::last_write_time(dir_ / "position_history/100_a.jsonl"),
            fs::last_write_time(dir_ / "position_history/200_b.jsonl"));
  EXPECT_LT(fs::last_write_time(dir_ / "position_history/200_b.jsonl"),
            fs::file_time_type::clock::now() - std::chrono::hours(4));
  EXPECT_TRUE(fs::exists(dir_ / "position_history/note.txt"));
}

TEST_F(FrameFiles, TurnsTheAnglesOfThePlannerButNotForAMapFromOpenMower) {
  const char settings[] = R"({"angle": 0.5, "angle_max": 1.0, "angle_offset": 0.2, "margin": 0.1, "angle_min": "x"})";
  for (const bool openmower : {false, true}) {
    Write("map.json", kMap);
    Write("map_datum.json", kUntied);
    Write("planner/mowbite_planner_settings.json", settings);
    Write("planner/mowbite_map_backups/map_1.json", kMap);
    if (openmower) Write("migrate.json", json{{"sources", {{"ros/map.json", {{"sha256", Sha256Hex(kMap)}}}}}}.dump());
    Step();
    json expected = json::parse(settings);
    if (!openmower) {
      expected["angle"] = FrameChange(kAachen).ToGridAngle(0.5);
      expected["angle_max"] = FrameChange(kAachen).ToGridAngle(1.0);
    }
    EXPECT_EQ(Read("planner/mowbite_planner_settings.json"), expected);
    EXPECT_FALSE(fs::exists(dir_ / "planner/mowbite_map_backups"));
  }
}

TEST_F(FrameFiles, WhatDockingLearnedFollowsAStationThatTurned) {
  const char learned[] = R"({"for": [30, 0, 0], "station": [[0.01, 0.02, 0]], "contact": [0.1], "moved_in_row": 2})";
  Write("map.json", kMap);
  Write("docking_learned.json", learned);
  // On the central meridian the station turns without a question.
  Write("map_datum.json", R"({"schema": 1, "datum_lat": 52.0, "datum_long": 9.0, "datum_height": 50.0})");
  Step();
  const json dock = Read("map.json")["docking_stations"][0];
  EXPECT_NE(dock["position"]["x"], 30.0);
  EXPECT_EQ(Read("docking_learned.json")["for"], json({dock["position"]["x"], dock["position"]["y"], dock["heading"]}));
  EXPECT_EQ(Read("docking_learned.json")["station"].size(), 1u);
  // Asked for, or from OpenMower: what was measured against the place in the old frame goes.
  Write("map.json", kMap);
  Write("docking_learned.json", learned);
  Write("map_datum.json", kUntied);
  Step();
  EXPECT_EQ(Read("docking_learned.json")["for"], json({30, 0, 0}));
  EXPECT_TRUE(Read("docking_learned.json")["station"].empty());
  EXPECT_EQ(Read("docking_learned.json")["contact"].size(), 1u);
}

// The app may tie such a map to a datum later: then each part has to be asked for.
TEST_F(FrameFiles, WithoutADatumAllOfTheMapIsOpen) {
  Write("map.json", kMap);
  Write("drive-on-lock.json", R"({"locked": true, "x": 40.0, "y": 0.0})");
  Step();
  EXPECT_EQ(Read("map.json")["areas"][0]["outline"][0]["x"], 40.0);
  EXPECT_TRUE(Read("map.json")["areas"][0].contains("frame_open"));
  EXPECT_TRUE(Read("map.json")["docking_stations"][0].contains("frame_open"));
  EXPECT_EQ(Read("drive-on-lock.json")["x"], 40.0);
}

TEST_F(FrameFiles, WithoutADatumTheMapOfOpenMowerStays) {
  Write("map.json", kMap);
  Write("migrate.json", json{{"sources", {{"ros/map.json", {{"sha256", Sha256Hex(kMap)}}}}}}.dump());
  Step();
  EXPECT_EQ(Read("map.json"), json::parse(kMap));
}

// Data of schema 2 without its data_schema.json, as a backup copied by hand: never turned twice.
TEST_F(FrameFiles, AMapInTheGridIsNotTurnedAgain) {
  Write("map.json", kMap);
  Write("map_datum.json", kUntied);
  Write("drive-on-lock.json", R"({"locked": true, "x": 40.0, "y": 0.0})");
  Step();
  const json once = Read("map.json"), lock = Read("drive-on-lock.json");
  Step();
  EXPECT_EQ(Read("map.json"), once);
  EXPECT_EQ(Read("drive-on-lock.json"), lock);
}

TEST_F(FrameFiles, FilesNobodyCanReadStay) {
  ASSERT_EQ(Store().SaveGardenDatum(kAachen), "");
  Write("drive-on-lock.json", "torn");
  Write("checkpoint.json", "[1]");
  Step();
  EXPECT_TRUE(Read("drive-on-lock.json").is_discarded());
  EXPECT_TRUE(Read("checkpoint.json").is_array());
}

TEST_F(FrameFiles, AMapThatCannotBeWrittenIsAnError) {
  // The larger map with frame_open does not fit any more.
  Write("map.json", kMap);
  Write("map_datum.json", kUntied);
  const FrameStep step = ChangeFrameOfFiles(dir_.string(), sizeof(kMap));
  EXPECT_FALSE(step.ok);
  EXPECT_NE(step.text.find("map.json"), std::string::npos);
}
