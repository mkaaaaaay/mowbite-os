#include <gtest/gtest.h>
#include <stdlib.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <vector>

#include "mowbite_api/catalog.h"
#include "mowbite_map/sha256.h"
#include "mowbite_map/map_service.h"
#include "mowbite_map/sha256.h"

using mowbite_map::json;
using mowbite_map::MapService;
using mowbite_map::Notice;
using mowbite_map::RpcOutcome;

namespace fs = std::filesystem;

namespace {

// The events of the service, each checked against the catalog of the interface as events/json gets it.
std::vector<mowbite_map::Event> Checked(std::vector<mowbite_map::Event> events) {
  for (const auto& event : events) {
    for (const auto& problem : mowbite_api::CheckEvent(event.type, event.details)) ADD_FAILURE() << problem;
  }
  return events;
}

class TempDir {
 public:
  TempDir() {
    std::string pattern = (fs::temp_directory_path() / "mowbite_service_test_XXXXXX").string();
    path_ = ::mkdtemp(pattern.data());
  }
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  const fs::path& path() const {
    return path_;
  }

 private:
  fs::path path_;
};

MapService::Config ConfigFor(const TempDir& dir) {
  MapService::Config config;
  config.data_dir = dir.path().string();
  return config;
}

// A garden somewhere; the datum a map is recorded in.
const mowbite_map::Datum kDatum{52.0, 9.0, 50.0};

// A service that knows its datum, with the start-up messages taken.
MapService Started(const MapService::Config& config) {
  MapService service(config);
  service.SetDatum(kDatum);
  service.TakeChanged();
  service.TakeStatusChanged();
  service.TakeNotices();
  Checked(service.TakeEvents());
  return service;
}

// A map like the app sends it: open rings are fine, the mower closes them.
json AppMap() {
  return json::parse(R"({
    "frame": "utm",
    "areas": [
      {"id": "lawn", "properties": {"name": "Front", "type": "mow", "angle": 0.35},
       "outline": [{"x": 0, "y": 0}, {"x": 10, "y": 0}, {"x": 10, "y": 6}, {"x": 0, "y": 6}]},
      {"id": "tree", "properties": {"type": "obstacle"},
       "outline": [{"x": 4, "y": 2}, {"x": 5, "y": 2}, {"x": 5, "y": 3}]}
    ],
    "docking_stations": [{"id": "dock", "position": {"x": -1.5, "y": 3.0}, "heading": 3.14}]
  })");
}

std::string ReadAll(const fs::path& path) {
  std::ifstream file(path, std::ios::binary);
  return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

void WriteAll(const fs::path& path, const std::string& text) {
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << text;
}

bool Mentions(const std::vector<Notice>& notices, Notice::Level level, const std::string& part) {
  for (const auto& notice : notices) {
    if (notice.level == level && notice.text.find(part) != std::string::npos) return true;
  }
  return false;
}

}  // namespace

TEST(MapService, AnswersItsMethodsOnly) {
  EXPECT_EQ(MapService::Methods(),
            (std::vector<std::string>{"map.replace", "map.area_properties", "map.frame.confirm", "map.backup.list",
                                      "map.backup.create", "map.backup.get", "map.backup.restore",
                                      "map.backup.delete"}));
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  EXPECT_FALSE(service.Call("map.something", json::array()).has_value());
  EXPECT_FALSE(service.Call("rpc.ping", json()).has_value());
}

TEST(MapService, ReportsWhatItStores) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  auto answer = service.Call("map.area_properties", json());
  ASSERT_TRUE(answer.has_value());
  ASSERT_TRUE(answer->ok);
  const json expected = {"name", "type", "active", "mowable", "angle", "outline_count", "outline_overlap_count",
                         "outline_offset", "mow_height_mm"};
  EXPECT_EQ(answer->result, expected);
  // The planner's settings are not stored by this map, so they are not reported (they are kept anyway).
  for (const char* later : {"mow_around", "angle_min", "angle_max"}) {
    EXPECT_EQ(std::count(answer->result.begin(), answer->result.end(), later), 0) << later;
  }
}

TEST(MapService, ReportsThePlannerPropertiesOnlyWhilePlannerSettingsIsOffered) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  const auto names = [&] { return service.Call("map.area_properties", json())->result; };
  EXPECT_EQ(names().size(), 9u);
  service.SetPlannerSettingsOffered(true);
  const json offered = {"name",          "type",           "active",        "mowable",    "angle",
                        "outline_count", "outline_overlap_count", "outline_offset", "mow_height_mm", "mow_around",
                        "angle_min",     "angle_max"};
  EXPECT_EQ(names(), offered);
  service.SetPlannerSettingsOffered(false);
  EXPECT_EQ(names().size(), 9u);
}

TEST(MapService, StartsWithAnEmptyMapWithoutAFile) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  EXPECT_TRUE(service.map().Empty());
  EXPECT_EQ(json::parse(service.map_text()),
            json::parse(R"({"frame": "utm", "areas": [], "docking_stations": []})"));
  EXPECT_TRUE(service.TakeChanged());
  EXPECT_FALSE(service.TakeChanged());
  EXPECT_TRUE(Mentions(service.TakeNotices(), Notice::Level::kInfo, "No map file yet"));
  EXPECT_FALSE(fs::exists(dir.path() / "map.json"));
}

TEST(MapService, ReplacesTheMapAndKeepsItOnDisk) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  service.TakeChanged();
  auto answer = service.Call("map.replace", json::array({AppMap()}));
  ASSERT_TRUE(answer.has_value());
  ASSERT_TRUE(answer->ok) << answer->message;
  EXPECT_EQ(answer->result, "Successfully stored map (2 areas)");
  EXPECT_TRUE(service.TakeChanged());
  EXPECT_EQ(service.map().areas.size(), 2u);
  // Rings are stored closed, the text published is the text on disk.
  EXPECT_EQ(service.map().areas[0].outline.size(), 5u);
  EXPECT_EQ(service.map_text(), ReadAll(dir.path() / "map.json"));
  EXPECT_EQ(json::parse(service.map_text())["areas"][0]["outline"].size(), 5u);
}

TEST(MapService, LoadsTheStoredMapAfterARestart) {
  TempDir dir;
  std::string text;
  {
    MapService service = Started(ConfigFor(dir));
    ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
    text = service.map_text();
  }
  MapService again(ConfigFor(dir));
  EXPECT_EQ(again.map_text(), text);
  EXPECT_EQ(again.map().areas.size(), 2u);
  EXPECT_TRUE(again.TakeChanged());
  EXPECT_TRUE(Mentions(again.TakeNotices(), Notice::Level::kInfo, "2 areas and 1 docking stations from map.json"));
}

TEST(MapService, RefusesAWrongParameterList) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  for (const json& params : {json(), json::array(), json::array({AppMap(), json::object(), 1}), json(AppMap())}) {
    auto answer = service.Call("map.replace", params);
    ASSERT_TRUE(answer.has_value());
    EXPECT_FALSE(answer->ok);
    EXPECT_EQ(answer->code, -32602);
    EXPECT_EQ(answer->message, "Missing map parameter");
  }
  // A second parameter other than {expected_sha256}, such as a second map.
  auto answer = service.Call("map.replace", json::array({AppMap(), AppMap()}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->code, -32602);
  EXPECT_NE(answer->message.find("expected_sha256"), std::string::npos) << answer->message;
}

TEST(MapService, RefusesAnInvalidMapWithTheReasonAndChangesNothing) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  service.TakeChanged();
  const std::string before = service.map_text();

  json bad = AppMap();
  bad["areas"][1]["outline"] = json::parse(R"([{"x": 0, "y": 0}, {"x": 1, "y": 0}])");
  auto answer = service.Call("map.replace", json::array({bad}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32602);
  EXPECT_EQ(answer->message, "Invalid map: areas[1] 'tree': outline needs at least 3 points");
  EXPECT_FALSE(service.TakeChanged());
  EXPECT_EQ(service.map_text(), before);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), before);

  answer = service.Call("map.replace", json::array({json::object()}));
  EXPECT_EQ(answer->message, "Invalid map: areas must be an array");
}

TEST(MapService, RefusesAMapAboveTheLimit) {
  TempDir dir;
  MapService::Config config = ConfigFor(dir);
  config.max_bytes = 300;
  MapService service = Started(config);
  auto answer = service.Call("map.replace", json::array({AppMap()}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32602);
  EXPECT_NE(answer->message.find("The map is too large"), std::string::npos) << answer->message;
  EXPECT_NE(answer->message.find("the limit is 300"), std::string::npos) << answer->message;
  EXPECT_TRUE(service.map().Empty());
  EXPECT_FALSE(fs::exists(dir.path() / "map.json"));
}

TEST(MapService, ReportsADiskThatCannotBeWrittenAndKeepsTheOldMap) {
  TempDir dir;
  WriteAll(dir.path() / "file", "not a directory");
  MapService::Config config;
  config.data_dir = (dir.path() / "file" / "sub").string();
  MapService service = Started(config);
  service.TakeChanged();
  auto answer = service.Call("map.replace", json::array({AppMap()}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32603);
  EXPECT_NE(answer->message.find("Cannot store the map: cannot create"), std::string::npos) << answer->message;
  EXPECT_TRUE(service.map().Empty());
  EXPECT_FALSE(service.TakeChanged());
}

TEST(MapService, StoresTheSameMapAgainWithoutTouchingThePreviousVersion) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  json other = AppMap();
  other["areas"][0]["properties"]["name"] = "Back";
  ASSERT_TRUE(service.Call("map.replace", json::array({other}))->ok);
  const std::string previous = ReadAll(dir.path() / "map.json.bak");
  service.TakeChanged();
  // The app saves the map it got back: identical content, nothing to write.
  ASSERT_TRUE(service.Call("map.replace", json::array({other}))->ok);
  EXPECT_FALSE(service.TakeChanged());
  EXPECT_EQ(ReadAll(dir.path() / "map.json.bak"), previous);
  EXPECT_NE(previous.find("Front"), std::string::npos);
}

TEST(MapService, KeepsPropertiesItDoesNotKnow) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  json map = AppMap();
  map["areas"][0]["properties"]["planner"] = json::parse(R"({"pattern": "stripes"})");
  map["areas"][0]["properties"]["mow_around"] = true;
  map["areas"][1]["properties"]["margin"] = 0.3;
  ASSERT_TRUE(service.Call("map.replace", json::array({map}))->ok);
  const json stored = json::parse(ReadAll(dir.path() / "map.json"));
  EXPECT_EQ(stored["areas"][0]["properties"]["planner"], map["areas"][0]["properties"]["planner"]);
  EXPECT_EQ(stored["areas"][0]["properties"]["mow_around"], true);
  EXPECT_EQ(stored["areas"][1]["properties"]["margin"], 0.3);
}

TEST(MapService, WarnsWhenItHadToUseThePreviousVersion) {
  TempDir dir;
  {
    MapService service = Started(ConfigFor(dir));
    ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
    json other = AppMap();
    other["areas"][0]["properties"]["name"] = "Back";
    ASSERT_TRUE(service.Call("map.replace", json::array({other}))->ok);
  }
  WriteAll(dir.path() / "map.json", "{broken");
  MapService service(ConfigFor(dir));
  EXPECT_EQ(service.map().areas[0].name, "Front");
  const auto notices = service.TakeNotices();
  EXPECT_TRUE(Mentions(notices, Notice::Level::kWarn, "from map.json.bak"));
  EXPECT_TRUE(Mentions(notices, Notice::Level::kWarn, "map.json is not valid JSON"));
  service.SetDatum(kDatum);
  // The same map again still repairs map.json, which does not hold it.
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), service.map_text());
}

TEST(MapService, SaysSoWhenNoFileIsUsable) {
  TempDir dir;
  WriteAll(dir.path() / "map.json", "{broken");
  MapService service(ConfigFor(dir));
  EXPECT_TRUE(service.map().Empty());
  EXPECT_TRUE(
      Mentions(service.TakeNotices(), Notice::Level::kError, "No usable map file (map.json is not valid JSON)"));
}

namespace {

std::vector<mowbite_map::Point> Square(double size) {
  return {{0, 0}, {size, 0}, {size, size}, {0, size}};
}

// Ids "id1", "id2", ... so the tests can name them.
MapService::Config NumberedIds(const TempDir& dir) {
  MapService::Config config = ConfigFor(dir);
  auto counter = std::make_shared<int>(0);
  config.new_id = [counter] { return "id" + std::to_string(++*counter); };
  return config;
}

}  // namespace

TEST(MapServiceEdits, AddsAnAreaForTheLogic) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  service.TakeChanged();
  const auto result = service.AddArea("mow", "Front", Square(5));
  ASSERT_TRUE(result.ok) << result.message;
  EXPECT_EQ(result.id, "id1");
  ASSERT_EQ(service.map().areas.size(), 1u);
  const auto& area = service.map().areas[0];
  EXPECT_EQ(area.id, "id1");
  EXPECT_EQ(area.name, "Front");
  EXPECT_EQ(area.type, "mow");
  EXPECT_TRUE(area.active);
  // The ring is closed when stored.
  ASSERT_EQ(area.outline.size(), 5u);
  EXPECT_EQ(area.outline.front().x, area.outline.back().x);
  EXPECT_TRUE(service.TakeChanged());
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), service.map_text());
}

TEST(MapServiceEdits, AddsTheObstaclesOfAnAreaInTheSameWrite) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  const std::vector<mowbite_map::Point> tree = {{1, 1}, {2, 1}, {2, 2}};
  const std::vector<mowbite_map::Point> bed = {{3, 3}, {4, 3}, {4, 4}, {3, 4}, {3, 3}};
  const auto result = service.AddArea("mow", "Back", Square(5), {tree, bed});
  ASSERT_TRUE(result.ok) << result.message;
  EXPECT_EQ(result.id, "id1");
  ASSERT_EQ(service.map().areas.size(), 3u);
  EXPECT_EQ(service.map().areas[1].id, "id2");
  EXPECT_EQ(service.map().areas[1].type, "obstacle");
  EXPECT_EQ(service.map().areas[1].outline.size(), 4u);
  EXPECT_EQ(service.map().areas[2].id, "id3");
  EXPECT_EQ(service.map().areas[2].outline.size(), 5u);
  MapService again(ConfigFor(dir));
  EXPECT_EQ(again.map().areas.size(), 3u);
}

TEST(MapServiceEdits, StoresNoneOfTheAreaWhenAnObstacleIsInvalid) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  service.TakeChanged();
  const auto result = service.AddArea("mow", "Back", Square(5), {{{1, 1}, {2, 1}}});
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.message.find("with 1 obstacles"), std::string::npos) << result.message;
  EXPECT_NE(result.message.find("outline needs at least 3 points"), std::string::npos) << result.message;
  EXPECT_TRUE(service.map().areas.empty());
  EXPECT_FALSE(service.TakeChanged());
}

namespace {

std::string Body(double width, double front, double rear, const std::string& by) {
  return json{{"robot_width", width}, {"robot_front", front}, {"robot_rear", rear}, {"robot_outline", json::array()},
              {"by", by}}
      .dump();
}

}  // namespace

TEST(MapServiceEdits, KeepsTheRecordedBodyOfEachRingAsAProperty) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  const std::string body = Body(0.47, 0.6, 0.12, "b1");
  const auto result =
      service.AddArea("mow", "Back", Square(5), {{{1, 1}, {2, 1}, {2, 2}}, {{3, 3}, {4, 3}, {4, 4}}}, body, {"", body});
  ASSERT_TRUE(result.ok) << result.message;
  const auto& areas = service.map().areas;
  ASSERT_EQ(areas.size(), 3u);
  EXPECT_EQ(areas[0].other_properties["recorded_body"], json::parse(body));
  EXPECT_FALSE(areas[1].other_properties.contains("recorded_body"));
  EXPECT_EQ(areas[2].other_properties["recorded_body"]["by"], "b1");
  const json stored = json::parse(ReadAll(dir.path() / "map.json"));
  EXPECT_DOUBLE_EQ(stored["areas"][0]["properties"]["recorded_body"]["robot_front"].get<double>(), 0.6);
  // map.replace keeps it as it keeps every property it does not know.
  ASSERT_TRUE(service.Call("map.replace", json::array({stored}))->ok);
  EXPECT_EQ(service.map().areas[0].other_properties["recorded_body"], json::parse(body));
}

TEST(MapServiceEdits, RefusesARecordedBodyThatIsNoObject) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  auto result = service.AddArea("mow", "Back", Square(5), {}, "[1, 2]");
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.code, "INVALID");
  result = service.AddArea("mow", "Back", Square(5), {{{1, 1}, {2, 1}, {2, 2}}}, "", {"", ""});
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.code, "INVALID");
  EXPECT_TRUE(service.map().areas.empty());
}

TEST(MapServiceEdits, TheRecordedBodyFollowsOnlyForItsOwnBy) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  const std::string ours = Body(0.47, 0.6, 0.12, "b1");
  const std::string theirs = Body(0.5, 0.6, 0.1, "b2");
  ASSERT_TRUE(service.AddArea("mow", "Ours", Square(5), {{{1, 1}, {2, 1}, {2, 2}}}, ours, {ours}).ok);
  ASSERT_TRUE(service.AddArea("mow", "Theirs", Square(3), {}, theirs).ok);
  ASSERT_TRUE(service.AddArea("nav", "Drawn", Square(2)).ok);
  service.TakeChanged();
  const std::string wider = Body(0.5, 0.6, 0.12, "b1");
  int areas = -1;
  auto result = service.SetRecordedBody("b1", wider, &areas);
  ASSERT_TRUE(result.ok) << result.message;
  EXPECT_EQ(areas, 2);
  EXPECT_TRUE(service.TakeChanged());
  const auto& map = service.map();
  EXPECT_EQ(map.areas[0].other_properties["recorded_body"], json::parse(wider));
  EXPECT_EQ(map.areas[1].other_properties["recorded_body"], json::parse(wider));
  EXPECT_EQ(map.areas[2].other_properties["recorded_body"], json::parse(theirs));
  EXPECT_FALSE(map.areas[3].other_properties.contains("recorded_body"));
  // None with this by: nothing is written.
  result = service.SetRecordedBody("b3", R"({"robot_width": 0.5, "by": "b3"})", &areas);
  EXPECT_TRUE(result.ok);
  EXPECT_EQ(areas, 0);
  EXPECT_FALSE(service.TakeChanged());
  // A body without the same by changes nothing.
  result = service.SetRecordedBody("b1", theirs, &areas);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.code, "INVALID");
  EXPECT_EQ(service.map().areas[0].other_properties["recorded_body"], json::parse(wider));
}

TEST(MapServiceEdits, GivesTheObstaclesIdsOfTheirOwnWhenTheSourceRepeats) {
  TempDir dir;
  MapService::Config config = ConfigFor(dir);
  auto ids = std::make_shared<std::vector<std::string>>(std::vector<std::string>{"a", "a", "b", "b", "c"});
  config.new_id = [ids] {
    std::string id = ids->front();
    if (ids->size() > 1) ids->erase(ids->begin());
    return id;
  };
  MapService service = Started(config);
  const auto result = service.AddArea("mow", "One", Square(5), {{{1, 1}, {2, 1}, {2, 2}}, {{3, 3}, {4, 3}, {4, 4}}});
  ASSERT_TRUE(result.ok) << result.message;
  ASSERT_EQ(service.map().areas.size(), 3u);
  EXPECT_EQ(service.map().areas[0].id, "a");
  EXPECT_EQ(service.map().areas[1].id, "b");
  EXPECT_EQ(service.map().areas[2].id, "c");
}

TEST(MapServiceEdits, KeepsWhatIsThereWhenAddingAndAfterARestart) {
  TempDir dir;
  json map = AppMap();
  map["areas"][0]["properties"]["planner"] = json::parse(R"({"pattern": "stripes"})");
  {
    MapService service = Started(NumberedIds(dir));
    ASSERT_TRUE(service.Call("map.replace", json::array({map}))->ok);
    const auto result = service.AddArea("nav", "Path", Square(2));
    ASSERT_TRUE(result.ok) << result.message;
    EXPECT_EQ(result.id, "id1");
  }
  MapService again(ConfigFor(dir));
  ASSERT_EQ(again.map().areas.size(), 3u);
  EXPECT_EQ(again.map().areas[2].type, "nav");
  EXPECT_EQ(again.map().areas[0].other_properties["planner"]["pattern"], "stripes");
  EXPECT_EQ(again.map().docking_stations.size(), 1u);
}

TEST(MapServiceEdits, RefusesAnAreaThatIsNotOne) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  service.TakeChanged();
  const std::string before = service.map_text();

  auto result = service.AddArea("mow", "Line", {{0, 0}, {1, 0}});
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.message.find("Invalid area 'Line' (mow): "), std::string::npos) << result.message;
  EXPECT_EQ(result.code, "INVALID");
  EXPECT_NE(result.message.find("outline needs at least 3 points"), std::string::npos) << result.message;
  EXPECT_TRUE(result.id.empty());

  result = service.AddArea("garden", "Odd", Square(2));
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.message.find("unknown type 'garden'"), std::string::npos) << result.message;

  const double nan = std::numeric_limits<double>::quiet_NaN();
  result = service.AddArea("mow", "Nan", {{0, 0}, {1, 0}, {1, nan}});
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.message.find("finite number"), std::string::npos) << result.message;

  EXPECT_FALSE(service.TakeChanged());
  EXPECT_EQ(service.map_text(), before);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), before);
}

TEST(MapServiceEdits, TakesAFreshIdWhenTheSourceRepeats) {
  TempDir dir;
  MapService::Config config = ConfigFor(dir);
  auto ids = std::make_shared<std::vector<std::string>>(std::vector<std::string>{"same", "same", "same", "other"});
  config.new_id = [ids] {
    std::string id = ids->front();
    if (ids->size() > 1) ids->erase(ids->begin());
    return id;
  };
  MapService service = Started(config);
  ASSERT_TRUE(service.AddArea("mow", "One", Square(2)).ok);
  const auto second = service.AddArea("mow", "Two", Square(3));
  ASSERT_TRUE(second.ok) << second.message;
  EXPECT_EQ(second.id, "other");
  EXPECT_EQ(service.map().areas[0].id, "same");
}

TEST(MapServiceEdits, MakesRandomIdsOfThe32CharactersOpenMowerUses) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  const auto first = service.AddArea("mow", "A", Square(2));
  const auto second = service.AddArea("mow", "B", Square(3));
  ASSERT_TRUE(first.ok && second.ok);
  EXPECT_EQ(first.id.size(), 32u);
  EXPECT_NE(first.id, second.id);
  EXPECT_EQ(first.id.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"),
            std::string::npos);
}

TEST(MapServiceEdits, RefusesAnAreaThatMakesTheMapTooLarge) {
  TempDir dir;
  TempDir probe_dir;
  MapService probe = Started(NumberedIds(probe_dir));
  ASSERT_TRUE(probe.AddArea("mow", "Small", Square(2)).ok);
  MapService::Config config = NumberedIds(dir);
  config.max_bytes = probe.map_text().size() + 50;
  MapService service = Started(config);
  ASSERT_TRUE(service.AddArea("mow", "Small", Square(2)).ok);
  const std::string before = service.map_text();
  std::vector<mowbite_map::Point> many;
  for (int i = 0; i < 40; ++i) many.push_back({static_cast<double>(i), static_cast<double>(i % 3)});
  const auto result = service.AddArea("mow", "Big", many);
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.message.find("The map is too large"), std::string::npos) << result.message;
  EXPECT_EQ(result.code, "TOO_LARGE");
  EXPECT_EQ(service.map_text(), before);
}

TEST(MapServiceEdits, SetsTheDockAsTheOnlyOne) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  ASSERT_EQ(service.map().docking_stations.size(), 1u);
  const auto result = service.SetDock({2.5, -1.0}, 1.57);
  ASSERT_TRUE(result.ok) << result.message;
  EXPECT_EQ(result.id, "id1");
  ASSERT_EQ(service.map().docking_stations.size(), 1u);
  const auto& dock = service.map().docking_stations[0];
  EXPECT_EQ(dock.id, "id1");
  EXPECT_EQ(dock.name, "Docking Station");
  EXPECT_DOUBLE_EQ(dock.position.x, 2.5);
  EXPECT_DOUBLE_EQ(dock.position.y, -1.0);
  EXPECT_DOUBLE_EQ(dock.heading, 1.57);
  EXPECT_EQ(service.map().areas.size(), 2u);
  EXPECT_EQ(json::parse(ReadAll(dir.path() / "map.json"))["docking_stations"][0]["heading"], 1.57);
}

TEST(MapServiceEdits, RefusesADockThatIsNotFinite) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  constexpr double kInf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(service.SetDock({0, 0}, kInf).ok);
  EXPECT_FALSE(service.SetDock({kInf, 0}, 0).ok);
  EXPECT_TRUE(service.map().docking_stations.empty());
}

TEST(MapServiceEdits, TellsTheLogWhatWasStored) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  service.TakeNotices();
  ASSERT_TRUE(service.AddArea("mow", "Front", Square(2)).ok);
  ASSERT_TRUE(service.SetDock({0, 0}, 0).ok);
  const auto notices = service.TakeNotices();
  EXPECT_TRUE(Mentions(notices, Notice::Level::kInfo, "Stored the area 'Front' (mow), id id1"));
  EXPECT_TRUE(Mentions(notices, Notice::Level::kInfo, "Stored the docking station, id id2"));
}

namespace {

using mowbite_map::DatumState;
using mowbite_map::Event;

// kDatum moved north by this many metres.
mowbite_map::Datum Moved(double north_m) {
  mowbite_map::Datum datum = kDatum;
  datum.lat += north_m / 111320.0;
  return datum;
}

bool HasEvent(const std::vector<Event>& events, const std::string& state) {
  for (const auto& event : events) {
    if (event.type == "MAP_DATUM" && event.details["state"] == state) return true;
  }
  return false;
}

// A map stored for kDatum in the directory, as a service of an earlier run left it.
void StoreAppMap(const TempDir& dir) {
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
}

}  // namespace

TEST(MapDatum, WaitsForTheDatumOfTheGnssAndStoresNothingBeforeIt) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  EXPECT_EQ(service.status().datum, DatumState::kUnknown);
  EXPECT_FALSE(service.status().mowing_allowed);
  EXPECT_NE(service.status().reason.find("not known yet"), std::string::npos);

  auto answer = service.Call("map.replace", json::array({AppMap()}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32000);
  EXPECT_NE(answer->message.find("The datum of the GNSS is not known yet"), std::string::npos) << answer->message;
  EXPECT_FALSE(service.AddArea("mow", "Front", Square(2)).ok);
  EXPECT_FALSE(service.SetDock({0, 0}, 0).ok);
  EXPECT_TRUE(service.map().Empty());
  EXPECT_FALSE(fs::exists(dir.path() / "map.json"));
  // An empty map needs no datum.
  EXPECT_TRUE(service.Call("map.replace", json::array({json::parse(R"({"areas": [], "docking_stations": []})")}))->ok);
}

TEST(MapDatum, AnEmptyMapHasNothingToTie) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  EXPECT_TRUE(service.TakeStatusChanged());
  service.SetDatum(kDatum);
  EXPECT_EQ(service.status().datum, DatumState::kEmpty);
  EXPECT_FALSE(service.status().mowing_allowed);
  EXPECT_TRUE(service.TakeStatusChanged());
  EXPECT_FALSE(service.TakeStatusChanged());
  EXPECT_TRUE(Checked(service.TakeEvents()).empty());
}

TEST(MapDatum, TiesAStoredMapToTheDatumInUse) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  const auto& status = service.status();
  EXPECT_EQ(status.datum, DatumState::kMatch);
  EXPECT_TRUE(status.mowing_allowed);
  EXPECT_TRUE(status.reason.empty());
  EXPECT_EQ(status.areas, 2u);
  EXPECT_EQ(status.docking_stations, 1u);
  EXPECT_TRUE(service.TakeStatusChanged());
  const json file = json::parse(ReadAll(dir.path() / "map_datum.json"));
  EXPECT_EQ(file["schema"], 1);
  EXPECT_EQ(file["datum_lat"], 52.0);
  EXPECT_EQ(file["datum_long"], 9.0);
  EXPECT_EQ(file["datum_height"], 50.0);
}

TEST(MapDatum, KeepsTheTieAcrossARestart) {
  TempDir dir;
  StoreAppMap(dir);
  MapService again(ConfigFor(dir));
  EXPECT_EQ(again.status().datum, DatumState::kUnknown);
  again.SetDatum(kDatum);
  EXPECT_EQ(again.status().datum, DatumState::kMatch);
  EXPECT_TRUE(again.status().mowing_allowed);
  EXPECT_TRUE(Checked(again.TakeEvents()).empty());
  EXPECT_TRUE(Mentions(again.TakeNotices(), Notice::Level::kInfo, "The map belongs to the datum in use"));
}

TEST(MapDatum, StopsMowingWhenTheDatumChanged) {
  TempDir dir;
  StoreAppMap(dir);
  MapService again(ConfigFor(dir));
  again.TakeNotices();
  again.SetDatum(Moved(1000.0));
  const auto& status = again.status();
  EXPECT_EQ(status.datum, DatumState::kMismatch);
  EXPECT_FALSE(status.mowing_allowed);
  EXPECT_NE(status.reason.find("recorded for the datum 52.0000000, 9.0000000"), std::string::npos) << status.reason;
  EXPECT_NE(status.reason.find("1000.00 m apart"), std::string::npos) << status.reason;
  EXPECT_TRUE(Mentions(again.TakeNotices(), Notice::Level::kError, "No mowing, the map does not fit the datum"));
  const auto events = Checked(again.TakeEvents());
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(HasEvent(events, "mismatch"));
  EXPECT_EQ(events[0].details["reason"], "MAP_MISMATCH");
  EXPECT_EQ(events[0].details["severity"], "error");
  EXPECT_EQ(events[0].details["resume"], "user");
  EXPECT_NE(events[0].details["message"].get<std::string>().find("m apart"), std::string::npos);
  // The same datum again is nothing new.
  again.SetDatum(Moved(1000.0));
  EXPECT_TRUE(Checked(again.TakeEvents()).empty());
  EXPECT_TRUE(again.TakeNotices().empty());
}

TEST(MapDatum, RefusesEveryWriteForAnotherDatumButEmptyingTheMap) {
  TempDir dir;
  StoreAppMap(dir);
  const std::string before = ReadAll(dir.path() / "map.json");
  MapService service(ConfigFor(dir));
  service.SetDatum(Moved(1000.0));

  auto answer = service.Call("map.replace", json::array({AppMap()}));
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32000);
  EXPECT_NE(answer->message.find("send an empty map to start over"), std::string::npos) << answer->message;
  const auto area = service.AddArea("mow", "More", Square(2));
  EXPECT_FALSE(area.ok);
  EXPECT_NE(area.message.find("recorded for the datum"), std::string::npos) << area.message;
  EXPECT_EQ(area.code, "DATUM");
  EXPECT_FALSE(service.SetDock({0, 0}, 0).ok);
  EXPECT_EQ(service.map().areas.size(), 2u);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), before);

  // The way out: an empty map, then a new recording that gets the datum in use.
  ASSERT_TRUE(service.Call("map.replace", json::array({json::parse(R"({"areas": [], "docking_stations": []})")}))->ok);
  EXPECT_EQ(service.status().datum, DatumState::kEmpty);
  ASSERT_TRUE(service.AddArea("mow", "New", Square(3)).ok);
  EXPECT_EQ(service.status().datum, DatumState::kMatch);
  EXPECT_TRUE(service.status().mowing_allowed);
  EXPECT_DOUBLE_EQ(json::parse(ReadAll(dir.path() / "map_datum.json"))["datum_lat"].get<double>(), Moved(1000.0).lat);
}

TEST(MapDatum, ToleratesTheNoiseOfANewSurvey) {
  TempDir dir;
  StoreAppMap(dir);
  MapService near(ConfigFor(dir));
  near.SetDatum(Moved(0.005));
  EXPECT_EQ(near.status().datum, DatumState::kMatch);
  MapService far(ConfigFor(dir));
  far.SetDatum(Moved(0.05));
  EXPECT_EQ(far.status().datum, DatumState::kMismatch);
}

TEST(MapDatum, DoesNotLookAtTheHeight) {
  TempDir dir;
  StoreAppMap(dir);
  MapService service(ConfigFor(dir));
  mowbite_map::Datum higher = kDatum;
  higher.height = 80.0;
  service.SetDatum(higher);
  EXPECT_EQ(service.status().datum, DatumState::kMatch);
}

TEST(MapDatum, AMapWithoutARecordedDatumIsNotTrusted) {
  TempDir dir;
  StoreAppMap(dir);
  fs::remove(dir.path() / "map_datum.json");
  MapService service(ConfigFor(dir));
  service.TakeNotices();
  service.SetDatum(kDatum);
  EXPECT_EQ(service.status().datum, DatumState::kUnbound);
  EXPECT_FALSE(service.status().mowing_allowed);
  EXPECT_TRUE(HasEvent(Checked(service.TakeEvents()), "unbound"));
  EXPECT_TRUE(Mentions(service.TakeNotices(), Notice::Level::kError, "The map has no recorded datum"));

  // Areas cannot be added to a map nobody can vouch for ...
  const auto area = service.AddArea("mow", "More", Square(2));
  EXPECT_FALSE(area.ok);
  EXPECT_NE(area.message.find("send it again with map.replace"), std::string::npos) << area.message;
  EXPECT_FALSE(service.SetDock({0, 0}, 0).ok);
  const auto edited = service.ReplaceChecked(AppMap().dump(), "");
  EXPECT_FALSE(edited.ok);
  EXPECT_NE(edited.message.find("send it again with map.replace"), std::string::npos) << edited.message;
  // ... but sending the whole map again ties it, even if it is the very same map.
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  EXPECT_EQ(service.status().datum, DatumState::kMatch);
  EXPECT_TRUE(fs::exists(dir.path() / "map_datum.json"));
}

TEST(MapDatum, ABrokenDatumFileCountsAsMissing) {
  TempDir dir;
  StoreAppMap(dir);
  WriteAll(dir.path() / "map_datum.json", "{broken");
  MapService service(ConfigFor(dir));
  EXPECT_TRUE(Mentions(service.TakeNotices(), Notice::Level::kWarn, "map_datum.json is not valid JSON"));
  service.SetDatum(kDatum);
  EXPECT_EQ(service.status().datum, DatumState::kUnbound);
}

TEST(MapDatum, AMapWhoseDatumWasNotWrittenAfterItIsNotTiedToTheOldOne) {
  TempDir dir;
  StoreAppMap(dir);
  {
    MapService service(ConfigFor(dir));
    service.SetDatum(Moved(1000.0));
    const json empty = json::parse(R"({"areas": [], "docking_stations": []})");
    ASSERT_TRUE(service.Call("map.replace", json::array({empty}))->ok);
    // The datum file cannot be written: the new recording of the other datum keeps no tie.
    fs::create_directory(dir.path() / "map_datum.json.tmp");
    const auto area = service.AddArea("mow", "New", Square(3));
    EXPECT_FALSE(area.ok);
    EXPECT_NE(area.message.find("not its datum"), std::string::npos) << area.message;
    EXPECT_EQ(service.map().areas.size(), 1u);
    EXPECT_EQ(service.status().datum, DatumState::kUnbound);
    EXPECT_FALSE(service.status().mowing_allowed);
  }
  // After a restart the old datum file does not belong to the map: setting the old datum back does not let it mow.
  MapService again(ConfigFor(dir));
  EXPECT_TRUE(Mentions(again.TakeNotices(), Notice::Level::kWarn, "belongs to another version of the map"));
  again.SetDatum(kDatum);
  EXPECT_EQ(again.status().datum, DatumState::kUnbound);
  again.SetDatum(Moved(1000.0));
  EXPECT_EQ(again.status().datum, DatumState::kUnbound);
  EXPECT_FALSE(again.status().mowing_allowed);
}

// Unbound after a cut write: the reason names the datum recorded before, so the user can compare before tying.
TEST(MapDatum, AnUnboundMapNamesTheDatumRecordedBefore) {
  TempDir dir;
  StoreAppMap(dir);
  {
    MapService service(ConfigFor(dir));
    service.SetDatum(kDatum);
    // The map is written, its datum not (power cut between the two).
    fs::create_directory(dir.path() / "map_datum.json.tmp");
    EXPECT_FALSE(service.AddArea("mow", "New", Square(3)).ok);
    EXPECT_EQ(service.status().datum, DatumState::kUnbound);
    EXPECT_NE(service.status().reason.find("the last one recorded was"), std::string::npos) << service.status().reason;
  }
  fs::remove(dir.path() / "map_datum.json.tmp");
  MapService again(ConfigFor(dir));
  again.SetDatum(Moved(1000.0));
  EXPECT_EQ(again.status().datum, DatumState::kUnbound);
  EXPECT_NE(again.status().reason.find("the last one recorded was"), std::string::npos) << again.status().reason;
  EXPECT_NE(again.status().reason.find("1000.00 m from the datum in use"), std::string::npos)
      << again.status().reason;
  EXPECT_TRUE(HasEvent(Checked(again.TakeEvents()), "unbound"));
  // Sent again, renamed or not, it is not tied to a datum 1 km off; nor by an edit of the planner.
  const auto refused = again.Call("map.replace", json::array({AppMap()}));
  EXPECT_FALSE(refused->ok);
  EXPECT_NE(refused->message.find("send an empty map first"), std::string::npos) << refused->message;
  EXPECT_FALSE(again.ReplaceChecked(AppMap().dump(), "").ok);
  EXPECT_FALSE(again.status().mowing_allowed);
  const json empty = json::parse(R"({"areas": [], "docking_stations": []})");
  ASSERT_TRUE(again.Call("map.replace", json::array({empty}))->ok);
  ASSERT_TRUE(again.Call("map.replace", json::array({AppMap()}))->ok);
  EXPECT_EQ(again.status().datum, DatumState::kMatch);
  EXPECT_TRUE(again.status().reason.empty());
}

TEST(MapDatum, EveryChangeOfTheMapKeepsItsTie) {
  TempDir dir;
  StoreAppMap(dir);
  {
    MapService service = Started(NumberedIds(dir));
    ASSERT_TRUE(service.AddArea("mow", "More", Square(2)).ok);
  }
  MapService again(ConfigFor(dir));
  again.SetDatum(kDatum);
  EXPECT_EQ(again.status().datum, DatumState::kMatch);
  EXPECT_EQ(again.map().areas.size(), 3u);
}

TEST(MapDatum, ADatumFileOfAnOlderVersionStillTies) {
  TempDir dir;
  StoreAppMap(dir);
  WriteAll(dir.path() / "map_datum.json", R"({"schema": 1, "datum_lat": 52.0, "datum_long": 9.0, "datum_height": 50})");
  MapService service(ConfigFor(dir));
  service.SetDatum(kDatum);
  EXPECT_EQ(service.status().datum, DatumState::kMatch);
}

TEST(MapService, ReplaceWithTheVersionReadRefusesAMapChangedMeanwhile) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  const std::string read = mowbite_map::Sha256Hex(service.map_text());
  // The logic adds an area meanwhile.
  ASSERT_TRUE(service.AddArea("mow", "More", Square(2)).ok);
  const std::string before = service.map_text();
  auto answer = service.Call("map.replace", json::array({AppMap(), {{"expected_sha256", read}}}));
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32001);
  EXPECT_EQ(service.map_text(), before);
  answer = service.Call("map.replace",
                        json::array({AppMap(), {{"expected_sha256", mowbite_map::Sha256Hex(service.map_text())}}}));
  EXPECT_TRUE(answer->ok) << answer->message;
  EXPECT_EQ(service.Call("map.replace", json::array({AppMap(), {{"expected_sha256", "abc"}}}))->code, -32602);
  EXPECT_EQ(service.Call("map.replace", json::array({AppMap(), "x"}))->code, -32602);
  EXPECT_EQ(service.Call("map.replace", json::array({AppMap(), json::object(), json::object()}))->code, -32602);
}

TEST(MapService, RefusesAnAreaNameThatIsNotUtf8) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  const auto area = service.AddArea("mow", std::string("Fr\xC3"), Square(2));
  EXPECT_FALSE(area.ok);
  EXPECT_EQ(area.code, "INVALID");
  EXPECT_TRUE(service.map().Empty());
}

TEST(MapDatum, TheFirstAreaTiesTheMap) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  ASSERT_TRUE(service.AddArea("mow", "Front", Square(2)).ok);
  EXPECT_EQ(service.status().datum, DatumState::kMatch);
  EXPECT_TRUE(fs::exists(dir.path() / "map_datum.json"));
  EXPECT_EQ(service.status().areas, 1u);
  ASSERT_TRUE(service.SetDock({1, 1}, 0).ok);
  EXPECT_EQ(service.status().docking_stations, 1u);
}

TEST(MapDatum, IgnoresAnInvalidDatum) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  service.TakeNotices();
  service.SetDatum({91.0, 0.0, 0.0});
  service.SetDatum({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
  EXPECT_EQ(service.status().datum, DatumState::kUnknown);
  EXPECT_TRUE(Mentions(service.TakeNotices(), Notice::Level::kError, "Ignoring an invalid datum"));
}

TEST(MapDatum, MapWithoutDatumFileStaysSafeWhenTheDatumCannotBeWritten) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  // A directory where the temporary datum file goes makes writing it fail, the map itself is written.
  fs::create_directory(dir.path() / "map_datum.json.tmp");
  const auto answer = service.Call("map.replace", json::array({AppMap()}));
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->ok);
  EXPECT_EQ(answer->code, -32603);
  EXPECT_NE(answer->message.find("Stored the map but not its datum"), std::string::npos) << answer->message;
  EXPECT_EQ(service.map().areas.size(), 2u);
  EXPECT_EQ(service.status().datum, DatumState::kUnbound);
  EXPECT_FALSE(service.status().mowing_allowed);
}

TEST(MapReplaceChecked, StoresTheMapWhenTheVersionIsTheOneRead) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  service.TakeChanged();
  const std::string read = mowbite_map::Sha256Hex(service.map_text());

  json planned = AppMap();
  planned["areas"][0]["properties"]["planner"] = json::parse(R"({"pattern": "stripes"})");
  const auto answer = service.ReplaceChecked(planned.dump(), read);
  ASSERT_TRUE(answer.ok) << answer.message;
  EXPECT_EQ(answer.result, "Successfully stored map (2 areas)");
  EXPECT_TRUE(service.TakeChanged());
  EXPECT_EQ(json::parse(service.map_text())["areas"][0]["properties"]["planner"]["pattern"], "stripes");
  EXPECT_EQ(service.map_text(), ReadAll(dir.path() / "map.json"));
}

TEST(MapReplaceChecked, WritesNothingWhenTheMapChangedMeanwhile) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  const std::string read = mowbite_map::Sha256Hex(service.map_text());
  // The app saved a map in between.
  json app = AppMap();
  app["areas"][0]["properties"]["name"] = "Back";
  ASSERT_TRUE(service.Call("map.replace", json::array({app}))->ok);
  service.TakeChanged();
  const std::string before = service.map_text();
  const std::string previous = ReadAll(dir.path() / "map.json.bak");

  const auto answer = service.ReplaceChecked(AppMap().dump(), read);
  EXPECT_FALSE(answer.ok);
  EXPECT_EQ(answer.code, -32001);
  EXPECT_EQ(answer.message, "map changed meanwhile");
  EXPECT_FALSE(service.TakeChanged());
  EXPECT_EQ(service.map_text(), before);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), before);
  EXPECT_EQ(ReadAll(dir.path() / "map.json.bak"), previous);
}

TEST(MapReplaceChecked, LetsOnlyTheFirstOfTwoWritersWithTheSameVersionThrough) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  const std::string read = mowbite_map::Sha256Hex(service.map_text());
  json first = AppMap();
  first["areas"][0]["properties"]["name"] = "First";
  json second = AppMap();
  second["areas"][0]["properties"]["name"] = "Second";
  EXPECT_TRUE(service.ReplaceChecked(first.dump(), read).ok);
  const auto late = service.ReplaceChecked(second.dump(), read);
  EXPECT_FALSE(late.ok);
  EXPECT_EQ(late.code, -32001);
  EXPECT_EQ(service.map().areas[0].name, "First");
}

TEST(MapReplaceChecked, SkipsTheCheckWithoutAVersion) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  json other = AppMap();
  other["areas"][0]["properties"]["name"] = "Back";
  const auto answer = service.ReplaceChecked(other.dump(), "");
  ASSERT_TRUE(answer.ok) << answer.message;
  EXPECT_EQ(service.map().areas[0].name, "Back");
}

TEST(MapReplaceChecked, TakesTheVersionOfAMapReadAfterARestart) {
  TempDir dir;
  std::string read;
  {
    MapService service = Started(ConfigFor(dir));
    ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
    read = mowbite_map::Sha256Hex(service.map_text());
  }
  MapService again = Started(ConfigFor(dir));
  EXPECT_EQ(mowbite_map::Sha256Hex(again.map_text()), read);
  EXPECT_TRUE(again.ReplaceChecked(AppMap().dump(), read).ok);
}

TEST(MapReplaceChecked, RefusesAVersionThatIsNotASha256) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  for (const std::string& version : std::vector<std::string>{"abc", std::string(64, 'A'), std::string(65, '0')}) {
    const auto answer = service.ReplaceChecked(AppMap().dump(), version);
    EXPECT_FALSE(answer.ok) << version;
    EXPECT_EQ(answer.code, -32602) << version;
    EXPECT_EQ(answer.message, "expected_sha256 is not 64 lower-case hex digits");
  }
  EXPECT_TRUE(service.map().Empty());
}

TEST(MapReplaceChecked, MakesTheChecksOfMapReplace) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  auto answer = service.ReplaceChecked("{not json", "");
  EXPECT_FALSE(answer.ok);
  EXPECT_EQ(answer.code, -32602);
  EXPECT_EQ(answer.message, "Invalid map: not valid JSON");

  json bad = AppMap();
  bad["areas"][1]["outline"] = json::parse(R"([{"x": 0, "y": 0}, {"x": 1, "y": 0}])");
  answer = service.ReplaceChecked(bad.dump(), mowbite_map::Sha256Hex(service.map_text()));
  EXPECT_FALSE(answer.ok);
  EXPECT_EQ(answer.code, -32602);
  EXPECT_EQ(answer.message, "Invalid map: areas[1] 'tree': outline needs at least 3 points");
  EXPECT_TRUE(service.map().Empty());
  EXPECT_FALSE(fs::exists(dir.path() / "map.json"));
}

TEST(MapReplaceChecked, RefusesAnotherDatumLikeMapReplace) {
  TempDir dir;
  StoreAppMap(dir);
  MapService service(ConfigFor(dir));
  service.SetDatum(Moved(1000.0));
  const auto answer = service.ReplaceChecked(AppMap().dump(), mowbite_map::Sha256Hex(service.map_text()));
  EXPECT_FALSE(answer.ok);
  EXPECT_EQ(answer.code, -32000);
  EXPECT_NE(answer.message.find("send an empty map to start over"), std::string::npos) << answer.message;
}

TEST(MapReplaceChecked, ReportsADiskThatCannotBeWritten) {
  TempDir dir;
  WriteAll(dir.path() / "file", "not a directory");
  MapService::Config config;
  config.data_dir = (dir.path() / "file" / "sub").string();
  MapService service = Started(config);
  const auto answer = service.ReplaceChecked(AppMap().dump(), "");
  EXPECT_FALSE(answer.ok);
  EXPECT_EQ(answer.code, -32603);
  EXPECT_TRUE(service.map().Empty());
}

TEST(MapServiceHold, RefusesEveryReplaceAndChangesNothing) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.Call("map.replace", json::array({AppMap()}))->ok);
  service.TakeChanged();
  const std::string before = service.map_text();
  const std::string read = mowbite_map::Sha256Hex(before);
  service.SetHold(1800000900);
  json other = AppMap();
  other["areas"][0]["properties"]["name"] = "Back";
  const auto app = service.Call("map.replace", json::array({other}));
  ASSERT_TRUE(app.has_value());
  EXPECT_FALSE(app->ok);
  EXPECT_EQ(app->code, mowbite_map::kRpcHold);
  EXPECT_EQ(app->code, -32004);
  EXPECT_EQ(app->data, json::parse(R"({"reason": "HOLD", "until": 1800000900})"));
  const auto planner = service.ReplaceChecked(other.dump(), read);
  EXPECT_FALSE(planner.ok);
  EXPECT_EQ(planner.code, -32004);
  EXPECT_EQ(planner.data["reason"], "HOLD");
  EXPECT_FALSE(service.TakeChanged());
  EXPECT_EQ(service.map_text(), before);
  EXPECT_EQ(ReadAll(dir.path() / "map.json"), before);
  // Reading goes on.
  EXPECT_TRUE(service.Call("map.area_properties", json())->ok);
  // After the hold the change goes through.
  service.SetHold(0);
  EXPECT_TRUE(service.ReplaceChecked(other.dump(), read).ok);
  EXPECT_TRUE(service.TakeChanged());
}

TEST(MapServiceHold, OtherErrorsCarryNoData) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  const auto answer = service.Call("map.replace", json::array());
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->code, mowbite_map::kRpcInvalidParams);
  EXPECT_TRUE(answer->data.is_null());
}

// drawn marks a ring the app drew (hard edges for the planner): it comes only with map.replace, every later write
// keeps it, and an area recorded by driving never has it.
TEST(MapServiceEdits, DrawnStaysWithItsRingAndRecordingNeverSetsIt) {
  TempDir dir;
  MapService service = Started(NumberedIds(dir));
  json map = AppMap();
  map["areas"][0]["properties"]["drawn"] = true;
  map["areas"][0]["properties"]["recorded_body"] = json::parse(Body(0.47, 0.6, 0.12, "b1"));
  ASSERT_TRUE(service.Call("map.replace", json::array({map}))->ok);
  const std::string ours = Body(0.47, 0.6, 0.12, "b1");
  ASSERT_TRUE(service.AddArea("mow", "Driven", Square(4), {{{1, 1}, {2, 1}, {2, 2}}}, ours, {ours}).ok);
  int areas = -1;
  ASSERT_TRUE(service.SetRecordedBody("b1", Body(0.5, 0.6, 0.12, "b1"), &areas).ok);
  ASSERT_TRUE(service.SetDock({0.5, 0.5}, 1.0).ok);
  const json stored = json::parse(ReadAll(dir.path() / "map.json"));
  EXPECT_EQ(stored["areas"][0]["properties"]["drawn"], true);
  for (size_t i = 1; i < stored["areas"].size(); i++) {
    EXPECT_FALSE(stored["areas"][i]["properties"].contains("drawn")) << i;
  }
  EXPECT_EQ(json::parse(service.map_text())["areas"][0]["properties"]["drawn"], true);
}

TEST(GardenDatum, AnEmptyMapTakesTheMeasuredDatumAndKeepsItAcrossARestart) {
  TempDir dir;
  {
    MapService service(ConfigFor(dir));
    EXPECT_FALSE(service.garden_datum());
    EXPECT_FALSE(service.TakeGardenChanged());
    const auto answer = service.TakeGardenDatum(kDatum);
    EXPECT_TRUE(answer.success);
    EXPECT_EQ(answer.state, "set");
    ASSERT_TRUE(service.garden_datum());
    EXPECT_EQ(service.garden_datum()->lat, kDatum.lat);
    EXPECT_TRUE(service.TakeGardenChanged());
    EXPECT_FALSE(service.TakeGardenChanged());
    // The map stays without a datum of its own until it has something.
    EXPECT_FALSE(fs::exists(dir.path() / "map_datum.json"));
  }
  const json file = json::parse(ReadAll(dir.path() / "datum.json"));
  EXPECT_EQ(file["schema"], 1);
  EXPECT_EQ(file["datum_lat"], 52.0);
  EXPECT_EQ(file["datum_long"], 9.0);
  EXPECT_EQ(file["datum_height"], 50.0);
  EXPECT_FALSE(file.contains("map_sha256"));
  MapService again(ConfigFor(dir));
  ASSERT_TRUE(again.garden_datum());
  EXPECT_EQ(again.garden_datum()->lon, kDatum.lon);
  EXPECT_TRUE(again.TakeGardenChanged());
}

TEST(GardenDatum, AStoredDatumNearbyStaysAndOneFarAwayIsReplaced) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  ASSERT_TRUE(service.TakeGardenDatum(kDatum).success);
  service.TakeGardenChanged();
  const auto near = service.TakeGardenDatum(Moved(900));
  EXPECT_TRUE(near.success);
  EXPECT_EQ(near.state, "kept");
  EXPECT_NE(near.message.find("900.00 m away"), std::string::npos) << near.message;
  EXPECT_EQ(service.garden_datum()->lat, kDatum.lat);
  EXPECT_FALSE(service.TakeGardenChanged());
  const auto far = service.TakeGardenDatum(Moved(1100));
  EXPECT_EQ(far.state, "set");
  EXPECT_NEAR(service.garden_datum()->lat, Moved(1100).lat, 1e-12);
  EXPECT_TRUE(service.TakeGardenChanged());
}

TEST(GardenDatum, NeverMovesUnderAMapWithSomethingInIt) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  ASSERT_TRUE(service.SetDock({1, 2}, 0).ok);
  service.TakeGardenChanged();
  const auto answer = service.TakeGardenDatum(Moved(5000));
  EXPECT_TRUE(answer.success);
  EXPECT_EQ(answer.state, "kept");
  EXPECT_NE(answer.message.find("datum they were recorded in stays"), std::string::npos) << answer.message;
  EXPECT_FALSE(service.garden_datum());
  EXPECT_FALSE(service.TakeGardenChanged());
  EXPECT_FALSE(fs::exists(dir.path() / "datum.json"));
}

TEST(GardenDatum, RefusesAnInvalidDatumAndOneDuringAHold) {
  TempDir dir;
  MapService service(ConfigFor(dir));
  mowbite_map::Datum bad = kDatum;
  bad.lat = 91;
  EXPECT_EQ(service.TakeGardenDatum(bad).code, "INVALID");
  service.SetHold(2000000000);
  const auto held = service.TakeGardenDatum(kDatum);
  EXPECT_FALSE(held.success);
  EXPECT_EQ(held.code, "HOLD");
  service.SetHold(0);
  EXPECT_TRUE(service.TakeGardenDatum(kDatum).success);
}

TEST(GardenDatum, ABrokenFileIsNamedAndCountsAsNone) {
  TempDir dir;
  {
    std::ofstream out(dir.path() / "datum.json");
    out << R"({"schema": 1, "datum_lat": "x"})";
  }
  MapService service(ConfigFor(dir));
  EXPECT_FALSE(service.garden_datum());
  EXPECT_TRUE(Mentions(service.TakeNotices(), Notice::Level::kError, "datum.json holds no valid datum"));
}

namespace {

// Grid north lies 2.26 degrees off true north there.
const mowbite_map::Datum kAachen{50.775, 6.084, 230.0};

// The map of a mower after the step to the grid: the lawn and the station wait for the answer, the tree does not.
class OpenFrame : public ::testing::Test {
 protected:
  OpenFrame() {
    json map = AppMap();
    for (json& p : map["areas"][0]["outline"]) p["x"] = p["x"].get<double>() + 40.0;
    map["docking_stations"][0]["position"] = {{"x", 40.0}, {"y", 0.0}};
    map["areas"][0]["frame_open"] = {{"moved_m", 0}, {"hint", "driven"}, {"points", json::array()}};
    map["docking_stations"][0]["frame_open"] = {{"moved_m", 0}, {"hint", nullptr}};
    WriteAll(dir_.path() / "map.json", map.dump());
    WriteAll(dir_.path() / "map_datum.json",
             R"({"schema": 1, "datum_lat": 50.775, "datum_long": 6.084, "datum_height": 230.0})");
    service_ = std::make_unique<MapService>(ConfigFor(dir_));
    service_->SetDatum(kAachen);
    service_->SetAtRest(true);
  }
  json Stored() {
    return json::parse(service_->map_text());
  }
  RpcOutcome Confirm(const std::string& id, const std::string& as) {
    return *service_->Call("map.frame.confirm", json{{"id", id},
                                                     {"as", as},
                                                     {"expected_sha256", mowbite_map::Sha256Hex(service_->map_text())}});
  }
  RpcOutcome Replace(const json& map) {
    return *service_->Call("map.replace", json::array({map}));
  }
  TempDir dir_;
  std::unique_ptr<MapService> service_;
};

}  // namespace

TEST(MapService, RefusesAMapOfAnotherFrame) {
  TempDir dir;
  MapService service = Started(ConfigFor(dir));
  for (const json& frame : {json(), json("tangent"), json(1)}) {
    json map = AppMap();
    map["frame"] = frame;
    const auto answer = service.Call("map.replace", json::array({map}));
    ASSERT_FALSE(answer->ok) << frame;
    EXPECT_EQ(answer->data["reason"], "MAP_FRAME");
  }
  json map = AppMap();
  map.erase("frame");
  EXPECT_FALSE(service.Call("map.replace", json::array({map}))->ok);
  EXPECT_FALSE(service.ReplaceChecked(map.dump(), "").ok);
  EXPECT_TRUE(service.map().Empty());
}

TEST_F(OpenFrame, KeepsTheMowerFromDrivingAndShowsBothPlaces) {
  EXPECT_EQ(service_->status().datum, mowbite_map::DatumState::kMatch);
  EXPECT_FALSE(service_->status().mowing_allowed);
  EXPECT_FALSE(service_->status().reason.empty());
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"lawn", "dock"}));
  const json lawn = Stored()["areas"][0], dock = Stored()["docking_stations"][0];
  EXPECT_EQ(lawn["outline"][0]["y"], 0.0);
  EXPECT_NEAR(lawn["frame_open"]["points"][0]["y"].get<double>(), -40.0 * std::sin(0.03942), 0.01);
  EXPECT_NEAR(lawn["frame_open"]["moved_m"].get<double>(), 1.99, 0.03);
  EXPECT_EQ(lawn["frame_open"]["hint"], "driven");
  EXPECT_FALSE(lawn["properties"].contains("frame_open"));
  EXPECT_NEAR(dock["frame_open"]["heading"].get<double>(), 3.14 - 0.03942, 1e-4);
  EXPECT_TRUE(dock["frame_open"].contains("position"));
  EXPECT_FALSE(dock["frame_open"].contains("points"));
}

TEST_F(OpenFrame, DrivenTurnsThePartAndDrawnLeavesIt) {
  const json open = Stored();
  const RpcOutcome lawn = Confirm("lawn", "driven");
  ASSERT_TRUE(lawn.ok) << lawn.message;
  EXPECT_EQ(lawn.result, json({{"open", {"dock"}}}));
  EXPECT_EQ(Stored()["areas"][0]["outline"], open["areas"][0]["frame_open"]["points"]);
  EXPECT_NEAR(Stored()["areas"][0]["properties"]["angle"].get<double>(), 0.35 - 0.03942, 1e-4);
  EXPECT_FALSE(Stored()["areas"][0].contains("frame_open"));
  EXPECT_FALSE(service_->status().mowing_allowed);
  const RpcOutcome dock = Confirm("dock", "drawn");
  ASSERT_TRUE(dock.ok) << dock.message;
  EXPECT_EQ(dock.result, json({{"open", json::array()}}));
  EXPECT_EQ(Stored()["docking_stations"][0]["position"], open["docking_stations"][0]["position"]);
  EXPECT_FALSE(Stored()["docking_stations"][0].contains("frame_open"));
  EXPECT_TRUE(service_->status().mowing_allowed);
  // Stored before the answer.
  MapService again(ConfigFor(dir_));
  EXPECT_EQ(again.map_text(), service_->map_text());
}

TEST_F(OpenFrame, RefusesAnAnswerThatDoesNotFit) {
  const std::string before = service_->map_text();
  EXPECT_EQ(Confirm("nobody", "driven").data["reason"], "UNKNOWN_AREA");
  EXPECT_EQ(Confirm("tree", "driven").data["reason"], "NOT_OPEN");
  EXPECT_EQ(Confirm("lawn", "maybe").code, mowbite_map::kRpcInvalidParams);
  EXPECT_EQ(service_->Call("map.frame.confirm", json{{"id", "lawn"}, {"as", "driven"}})->code,
            mowbite_map::kRpcInvalidParams);
  EXPECT_EQ(service_->Call("map.frame.confirm",
                           json{{"id", "lawn"}, {"as", "driven"}, {"expected_sha256", std::string(64, 'a')}})->code,
            mowbite_map::kRpcMapChanged);
  service_->SetAtRest(false);
  EXPECT_EQ(Confirm("lawn", "driven").data["reason"], "BUSY");
  service_->SetAtRest(true);
  service_->SetHold(1);
  EXPECT_EQ(Confirm("lawn", "driven").code, mowbite_map::kRpcHold);
  EXPECT_EQ(service_->map_text(), before);
}

TEST_F(OpenFrame, ReplacingTheMapSettlesNothing) {
  json map = Stored();
  // The field lost on the way, the outline changed: open all the same, worked out for the new outline.
  map["areas"][0].erase("frame_open");
  map["areas"][0]["outline"][0]["x"] = 60.0;
  map["areas"][0]["outline"].erase(4);
  ASSERT_TRUE(Replace(map).ok);
  ASSERT_TRUE(Stored()["areas"][0].contains("frame_open"));
  EXPECT_EQ(Stored()["areas"][0]["frame_open"]["hint"], "driven");
  EXPECT_NEAR(Stored()["areas"][0]["frame_open"]["points"][0]["x"].get<double>(), 60.0, 0.1);
  EXPECT_EQ(service_->status().frame_open.size(), 2u);
  // Removed is settled.
  map = Stored();
  map["areas"].erase(0);
  ASSERT_TRUE(Replace(map).ok);
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"dock"}));
}

TEST_F(OpenFrame, AnOlderCopyOpensOnlyWhatItMoves) {
  const json old = Stored();
  ASSERT_TRUE(Confirm("lawn", "drawn").ok);
  ASSERT_TRUE(Confirm("dock", "driven").ok);
  // From a second phone: the lawn lies where the stored one does, the station where it was before the answer.
  ASSERT_TRUE(Replace(old).ok);
  EXPECT_FALSE(Stored()["areas"][0].contains("frame_open"));
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"dock"}));
  // An id the map does not have comes with its question.
  json map = Stored();
  map["areas"][0] = old["areas"][0];
  map["areas"][0]["id"] = "from a file";
  ASSERT_TRUE(Replace(map).ok);
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"from a file", "dock"}));
}

// The map from after the answer comes back over the one from before it: nothing is asked again or turned twice.
TEST_F(OpenFrame, ABackupFromAfterTheAnswerStaysSettled) {
  const json before = Stored();
  for (const char* answer : {"driven", "drawn"}) {
    ASSERT_TRUE(Confirm("lawn", answer).ok);
    if (!service_->status().frame_open.empty()) {
      ASSERT_TRUE(Confirm("dock", "drawn").ok);
    }
    // A corner moves after the answer.
    json after = Stored();
    after["areas"][0]["outline"][1]["x"] = after["areas"][0]["outline"][1]["x"].get<double>() + 1.0;
    ASSERT_TRUE(Replace(after).ok);
    after = Stored();
    ASSERT_TRUE(service_->status().mowing_allowed);
    ASSERT_TRUE(Replace(before).ok);
    // The lawn is open again; the station lies where the stored one does.
    ASSERT_EQ(service_->status().frame_open, (std::vector<std::string>{"lawn"})) << answer;
    const json list = service_->Call("map.backup.list", json::object())->result["backups"];
    ASSERT_FALSE(list.empty());
    const RpcOutcome back = *service_->Call(
        "map.backup.restore",
        json{{"id", list[0]["id"]}, {"expected_sha256", mowbite_map::Sha256Hex(service_->map_text())}});
    ASSERT_TRUE(back.ok) << back.message;
    EXPECT_EQ(Stored(), after) << answer;
    EXPECT_TRUE(service_->status().mowing_allowed);
    EXPECT_EQ(Confirm("lawn", "driven").data["reason"], "NOT_OPEN");
    ASSERT_TRUE(Replace(before).ok);
  }
}

// The same from a phone, also with a corner changed since; a map that lost the field but lies as before stays open
// (ReplacingTheMapSettlesNothing).
TEST_F(OpenFrame, ACopyFromAfterTheAnswerStaysSettled) {
  const json before = Stored();
  ASSERT_TRUE(Confirm("lawn", "driven").ok);
  ASSERT_TRUE(Confirm("dock", "driven").ok);
  json after = Stored();
  after["areas"][0]["outline"][1]["x"] = after["areas"][0]["outline"][1]["x"].get<double>() + 1.0;
  ASSERT_TRUE(Replace(before).ok);
  ASSERT_EQ(service_->status().frame_open.size(), 2u);
  ASSERT_TRUE(Replace(after).ok);
  EXPECT_TRUE(service_->status().frame_open.empty());
  EXPECT_EQ(Stored()["areas"][0]["outline"], after["areas"][0]["outline"]);
  EXPECT_EQ(Stored()["docking_stations"][0]["position"], after["docking_stations"][0]["position"]);
}

TEST_F(OpenFrame, ARecordingSettlesOnlyItsOwnPart) {
  ASSERT_TRUE(service_->AddArea("mow", "new", {{0, 0}, {5, 0}, {5, 5}}).ok);
  EXPECT_EQ(service_->status().frame_open.size(), 2u);
  EXPECT_GT(Stored()["areas"][0]["frame_open"]["points"].size(), 3u);
  ASSERT_TRUE(service_->SetDock({1, 1}, 0.0).ok);
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"lawn"}));
}

TEST_F(OpenFrame, TheMowerOnTheStationTellsWhereItIs) {
  const json place = Stored()["docking_stations"][0]["frame_open"]["position"];
  const mowbite_map::Point driven{place["x"].get<double>() + 0.03, place["y"].get<double>()};
  ASSERT_TRUE(service_->DockFrameOpen());
  // Too rough to tell the places apart, at neither of them, not at rest, or changing its mind.
  for (int i = 0; i < 30; ++i) service_->OnDocked(driven, 0.4, 0.0);
  for (int i = 0; i < 30; ++i) service_->OnDocked({40.0, 0.8}, 0.02, 0.0);
  for (int i = 0; i < 30; ++i) service_->OnDocked(i % 9 ? driven : mowbite_map::Point{40.0, 0.0}, 0.02, 0.0);
  service_->SetAtRest(false);
  for (int i = 0; i < 30; ++i) service_->OnDocked(driven, 0.02, 0.0);
  EXPECT_TRUE(service_->DockFrameOpen());
  service_->SetAtRest(true);
  for (int i = 0; i + 1 < mowbite_map::kDockLooks; ++i) service_->OnDocked(driven, 0.02, 0.0);
  EXPECT_TRUE(service_->DockFrameOpen());
  service_->OnDocked(driven, 0.02, 0.0);
  EXPECT_FALSE(service_->DockFrameOpen());
  EXPECT_EQ(Stored()["docking_stations"][0]["position"], place);
  EXPECT_EQ(service_->status().frame_open, (std::vector<std::string>{"lawn"}));
}

// After a start the heading is unknown: base_link comes out anywhere within twice the lever of the antenna.
TEST_F(OpenFrame, AnUnknownHeadingNeverTakesTheWrongPlace) {
  const double lever = 0.3;
  for (const double x : {2.0, 5.0, 9.0, 15.0, 30.0}) {
    for (int degrees = 0; degrees < 360; degrees += 15) {
      json map = Stored();
      map["docking_stations"][0]["position"] = {{"x", x}, {"y", 0.0}};
      map["docking_stations"][0]["id"] = "dock" + std::to_string(degrees);
      map["docking_stations"][0]["frame_open"] = {{"hint", nullptr}};
      ASSERT_TRUE(Replace(map).ok);
      ASSERT_TRUE(service_->DockFrameOpen());
      const json driven = Stored()["docking_stations"][0]["frame_open"]["position"];
      const double heading = degrees * M_PI / 180.0;
      const mowbite_map::Point seen{driven["x"].get<double>() + lever * (std::cos(heading) - 1.0),
                                    driven["y"].get<double>() + lever * std::sin(heading)};
      for (int i = 0; i < mowbite_map::kDockLooks; ++i) service_->OnDocked(seen, 0.01, 2.0 * lever);
      if (!service_->DockFrameOpen()) {
        EXPECT_EQ(Stored()["docking_stations"][0]["position"], driven) << x << " m, " << degrees << " degrees";
      }
    }
  }
}

TEST_F(OpenFrame, ABreakBetweenTheLooksBeginsAnew) {
  const json place = Stored()["docking_stations"][0]["frame_open"]["position"];
  const mowbite_map::Point driven{place["x"].get<double>(), place["y"].get<double>()};
  for (int i = 0; i + 1 < mowbite_map::kDockLooks; ++i) service_->OnDocked(driven, 0.02, 0.0);
  service_->NotDocked();
  service_->OnDocked(driven, 0.02, 0.0);
  EXPECT_TRUE(service_->DockFrameOpen());
}

TEST(MapService, PartsOpenWithoutADatumGetTheirPlacesOnceItIsKnown) {
  TempDir dir;
  json map = AppMap();
  map["areas"][0]["frame_open"] = {{"hint", nullptr}};
  WriteAll(dir.path() / "map.json", map.dump());
  MapService service(ConfigFor(dir));
  EXPECT_TRUE(json::parse(service.map_text())["areas"][0]["frame_open"]["points"].empty());
  service.TakeChanged();
  service.SetDatum({50.775, 6.084, 230.0});
  EXPECT_TRUE(service.TakeChanged());
  EXPECT_FALSE(json::parse(service.map_text())["areas"][0]["frame_open"]["points"].empty());
  EXPECT_FALSE(service.status().mowing_allowed);
  // Tied to the datum by the app, the question stays.
  ASSERT_TRUE(service.Call("map.replace", json::array({json::parse(service.map_text())}))->ok);
  EXPECT_EQ(service.status().frame_open, std::vector<std::string>{"lawn"});
  EXPECT_FALSE(service.status().mowing_allowed);
}

TEST_F(OpenFrame, AStationThatWasDrawnRightStays) {
  const json place = Stored()["docking_stations"][0]["position"];
  for (int i = 0; i < mowbite_map::kDockLooks; ++i) service_->OnDocked({40.0, 0.02}, 0.02, 0.0);
  EXPECT_FALSE(service_->DockFrameOpen());
  EXPECT_EQ(Stored()["docking_stations"][0]["position"], place);
}
