#include <gtest/gtest.h>
#include <openssl/evp.h>
#include <stdlib.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>

#include "mowbite_map/map_service.h"
#include "mowbite_map/sha256.h"

namespace mowbite_map {
namespace {

namespace fs = std::filesystem;

const Datum kDatum{52.0, 6.1, 50.0};

json Garden(double width) {
  return {{"frame", "utm"},
          {"areas",
           {{{"id", "lawn"},
             {"properties", {{"type", "mow"}}},
             {"outline",
              {{{"x", 0}, {"y", 0}}, {{"x", width}, {"y", 0}}, {{"x", width}, {"y", 6}}, {{"x", 0}, {"y", 6}}}}}}},
          {"docking_stations", json::array()}};
}

std::string Decoded(const std::string& base64) {
  std::string out(base64.size() / 4 * 3 + 1, '\0');
  const int size = EVP_DecodeBlock(reinterpret_cast<unsigned char*>(out.data()),
                                   reinterpret_cast<const unsigned char*>(base64.data()),
                                   static_cast<int>(base64.size()));
  const auto padding = std::count(base64.begin(), base64.end(), '=');
  out.resize(static_cast<size_t>(std::max<long>(0, size - padding)));
  return out;
}

class Backups : public ::testing::Test {
 protected:
  Backups() {
    std::string pattern = (fs::temp_directory_path() / "mowbite_backup_test_XXXXXX").string();
    config_.data_dir = ::mkdtemp(pattern.data());
    config_.now = [this] { return ++clock_; };
    Restart();
  }
  ~Backups() override {
    std::error_code ec;
    fs::permissions(Folder(), fs::perms::owner_all, ec);
    fs::remove_all(config_.data_dir, ec);
  }
  void Restart() {
    service_ = std::make_unique<MapService>(config_);
    service_->SetDatum(kDatum);
    service_->SetAtRest(true);
  }
  fs::path Folder() const {
    return fs::path(config_.data_dir) / "map_backups";
  }
  RpcOutcome Call(const std::string& method, const json& params = json::object()) {
    return *service_->Call(method, params);
  }
  void Send(double width) {
    const RpcOutcome answer = Call("map.replace", json::array({Garden(width)}));
    ASSERT_TRUE(answer.ok) << answer.message;
  }
  json List() {
    return Call("map.backup.list").result["backups"];
  }
  RpcOutcome Restore(const std::string& id) {
    return Call("map.backup.restore", {{"id", id}, {"expected_sha256", Sha256Hex(service_->map_text())}});
  }
  double Width() {
    return service_->map().areas.at(0).outline.at(1).x;
  }

  int64_t clock_ = 1000;
  MapService::Config config_;
  std::unique_ptr<MapService> service_;
};

TEST_F(Backups, KeepsTheMapBeforeEachChangeWithWhatChangedIt) {
  Send(10);
  EXPECT_TRUE(List().empty());
  const std::string first = service_->map_text();
  Send(11);
  Send(11);
  ASSERT_TRUE(service_->SetDock({1, 1}, 0).ok);
  ASSERT_TRUE(service_->AddArea("mow", "More", {{20, 0}, {25, 0}, {25, 5}}).ok);
  ASSERT_TRUE(service_->ReplaceChecked(Garden(12).dump(), "").ok);
  const json list = List();
  ASSERT_EQ(list.size(), 4u);
  // The newest first.
  EXPECT_EQ(list[0]["before"], "planner");
  EXPECT_EQ(list[1]["before"], "recording");
  EXPECT_EQ(list[2]["before"], "dock");
  EXPECT_EQ(list[3]["before"], "app");
  EXPECT_EQ(list[3]["kind"], "auto");
  EXPECT_TRUE(list[3]["name"].is_null());
  EXPECT_EQ(list[3]["sha256"], Sha256Hex(first));
  EXPECT_EQ(list[3]["size"], first.size());
  EXPECT_EQ(list[3]["areas"], 1);
  EXPECT_EQ(list[1]["docking_stations"], 1);
  EXPECT_EQ(list[3]["datum"], json({{"lat", 52.0}, {"lon", 6.1}}));
  EXPECT_EQ(list[3]["fits"], true);
  Restart();
  EXPECT_EQ(List(), list);
}

TEST_F(Backups, PicturesOnTheMapCountAsNoAreas) {
  json garden = Garden(10);
  const auto add = [&](const std::string& id, const json& properties) {
    garden["areas"].push_back({{"id", id}, {"properties", properties}, {"outline", garden["areas"][0]["outline"]}});
  };
  add("tree", {{"type", "decor"}, {"pin", true}});
  add("pond", {{"type", "decor"}});
  add("bed", {{"type", "decor"}, {"pin", false}});
  add("path", {{"type", "nav"}, {"pin", true}});
  ASSERT_TRUE(service_->ReplaceChecked(garden.dump(), "").ok);
  Send(12);
  EXPECT_EQ(List()[0]["areas"], 4);
}

TEST_F(Backups, AutomaticOnesMakeRoomThoseOfTheUserStay) {
  Send(10);
  const std::string mine = Call("map.backup.create", {{"name", "Vor dem Umbau"}}).result["id"];
  for (int i = 0; i < 40; ++i) Send(20 + i);
  json list = List();
  EXPECT_EQ(list.size(), 31u);
  EXPECT_EQ(list.back()["id"], mine);
  EXPECT_EQ(list.back()["name"], "Vor dem Umbau");
  EXPECT_TRUE(list.back()["before"].is_null());
  EXPECT_EQ(std::distance(fs::directory_iterator(Folder()), fs::directory_iterator()), 31);
}

TEST_F(Backups, TheSizeHoldsAndLeavesRoomForAutomaticOnes) {
  config_.backups.bytes = 3000;
  config_.backups.manual_bytes = 1500;
  Restart();
  Send(10);
  int kept = 0;
  RpcOutcome answer;
  while ((answer = Call("map.backup.create", {{"name", "x"}})).ok) ASSERT_LT(++kept, 50);
  EXPECT_EQ(answer.code, kRpcRefused);
  EXPECT_EQ(answer.data["reason"], "BACKUPS_FULL");
  EXPECT_GT(kept, 0);
  for (int i = 0; i < 10; ++i) Send(20 + i);
  uintmax_t bytes = 0;
  for (const auto& file : fs::directory_iterator(Folder())) bytes += file.file_size();
  EXPECT_LE(bytes, 3000u);
  EXPECT_GT(List().size(), static_cast<size_t>(kept));
  EXPECT_TRUE(Call("map.backup.list").result["failed"].is_null());
}

TEST_F(Backups, AtMostFiftyByHand) {
  Send(10);
  for (int i = 0; i < 50; ++i) ASSERT_TRUE(Call("map.backup.create", {{"name", "n"}}).ok);
  EXPECT_EQ(Call("map.backup.create", {{"name", "n"}}).data["reason"], "BACKUPS_FULL");
  ASSERT_TRUE(Call("map.backup.delete", {{"id", List()[7]["id"]}}).ok);
  EXPECT_TRUE(Call("map.backup.create", {{"name", "n"}}).ok);
}

TEST_F(Backups, RestoresTheOldestAutomaticOneOfAFullSet) {
  for (int i = 0; i <= 30; ++i) Send(20 + i);
  const json oldest = List().back();
  ASSERT_EQ(List().size(), 30u);
  ASSERT_TRUE(Restore(oldest["id"]).ok);
  EXPECT_DOUBLE_EQ(Width(), 20);
  const json list = List();
  EXPECT_EQ(list.size(), 30u);
  EXPECT_EQ(list[0]["before"], "restore");
  // The way back.
  ASSERT_TRUE(Restore(list[0]["id"]).ok);
  EXPECT_DOUBLE_EQ(Width(), 50);
  EXPECT_FALSE(Restore(oldest["id"]).ok);
}

TEST_F(Backups, RestoresOnlyWhatFitsAndOnlyAtRest) {
  Send(10);
  Send(11);
  const std::string id = List()[0]["id"];
  EXPECT_EQ(Restore("000001-00000000").data["reason"], "UNKNOWN_BACKUP");
  EXPECT_EQ(Restore("../map").data["reason"], "UNKNOWN_BACKUP");
  EXPECT_EQ(Call("map.backup.restore", {{"id", id}, {"expected_sha256", std::string(64, '0')}}).code, kRpcMapChanged);
  EXPECT_EQ(Call("map.backup.restore", {{"id", id}}).code, kRpcInvalidParams);
  service_->SetAtRest(false);
  EXPECT_EQ(Restore(id).data["reason"], "BUSY");
  service_->SetAtRest(true);
  service_->SetHold(2000);
  for (const char* method : {"map.backup.create", "map.backup.restore", "map.backup.delete"}) {
    EXPECT_EQ(Call(method, {{"id", id}, {"name", "x"}}).code, kRpcHold) << method;
  }
  EXPECT_TRUE(Call("map.backup.list").ok);
  service_->SetHold(0);
  service_->SetDatum({52.1, 6.1, 50.0});
  EXPECT_EQ(List()[0]["fits"], false);
  EXPECT_EQ(Restore(id).data["reason"], "BACKUP_DATUM");
  EXPECT_DOUBLE_EQ(Width(), 11);
}

TEST_F(Backups, GivesTheTextInPieces) {
  Send(10);
  const std::string text = service_->map_text();
  const std::string id = Call("map.backup.create", {{"name", "a"}}).result["id"];
  std::string all;
  while (all.size() < text.size()) {
    const json piece = Call("map.backup.get", {{"id", id}, {"offset", all.size()}, {"size", 100}}).result;
    const std::string data = Decoded(piece["data"]);
    ASSERT_FALSE(data.empty());
    EXPECT_EQ(piece["sha256"], Sha256Hex(data));
    EXPECT_EQ(piece["map_sha256"], Sha256Hex(text));
    EXPECT_EQ(piece["size"], text.size());
    all += data;
  }
  EXPECT_EQ(all, text);
  EXPECT_EQ(Call("map.backup.get", {{"id", id}, {"offset", text.size()}}).result["data"], "");
  for (const json& bad : {json{{"offset", -1}}, json{{"offset", text.size() + 1}}, json{{"size", 0}},
                          json{{"size", 262145}}, json{{"offset", "0"}}}) {
    json params = bad;
    params["id"] = id;
    EXPECT_EQ(Call("map.backup.get", params).code, kRpcInvalidParams) << bad;
  }
}

TEST_F(Backups, TellsAFailedOneAndRestoresNothingThen) {
  Send(10);
  Send(11);
  const std::string id = List()[0]["id"];
  // A folder in the place of the next file fails also for root.
  const std::string next = "000002-" + Sha256Hex(service_->map_text()).substr(0, 8) + ".json";
  fs::create_directories(Folder() / next / "x");
  const RpcOutcome refused = Restore(id);
  EXPECT_EQ(refused.data["reason"], "BACKUP_FAILED") << refused.message;
  EXPECT_DOUBLE_EQ(Width(), 11);
  // A change of the user goes on.
  Send(12);
  EXPECT_DOUBLE_EQ(Width(), 12);
  const json failed = Call("map.backup.list").result["failed"];
  EXPECT_GT(failed["t"], 1000);
  EXPECT_NE(failed["message"], "");
  fs::remove_all(Folder() / next);
  Send(13);
  EXPECT_TRUE(Call("map.backup.list").result["failed"].is_null());
  EXPECT_TRUE(Restore(id).ok);
}

TEST_F(Backups, DamagedFilesNeverBecomeTheMap) {
  Send(10);
  Send(11);
  Send(12);
  const std::string newer = List()[0]["id"], older = List()[1]["id"];
  const auto path = Folder() / (newer + ".json");
  std::string text;
  {
    std::ifstream in(path, std::ios::binary);
    text.assign(std::istreambuf_iterator<char>(in), {});
  }
  text[text.size() - 20] ^= 1;
  std::ofstream(path, std::ios::binary) << text;
  EXPECT_FALSE(Restore(newer).ok);
  EXPECT_DOUBLE_EQ(Width(), 12);
  // Cut off or without its line: gone at the next start, with a line in the log; the number is not given again.
  std::ofstream(path, std::ios::binary) << text.substr(0, text.size() - 5);
  std::ofstream(Folder() / "000009-0123abcd.json") << "{}";
  std::ofstream(Folder() / "000010-0123abcd.json.tmp") << "half";
  std::ofstream(Folder() / "notes.txt") << "mine";
  Restart();
  const json list = List();
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0]["id"], older);
  EXPECT_FALSE(fs::exists(path));
  EXPECT_FALSE(fs::exists(Folder() / "000010-0123abcd.json.tmp"));
  EXPECT_TRUE(fs::exists(Folder() / "notes.txt"));
  const std::string next = Call("map.backup.create", {{"name", "a"}}).result["id"];
  EXPECT_EQ(next.substr(0, 7), "000010-");
}

TEST_F(Backups, WhatANewerSystemKeptStays) {
  Send(10);
  const std::string id = Call("map.backup.create", {{"name", "mine"}}).result["id"];
  const fs::path file = Folder() / (id + ".json");
  const fs::path newer = Folder() / "000400-0123abcd.json";
  std::ofstream(newer) << R"({"schema": 2, "more": true})" << "\n{}";
  Restart();
  EXPECT_TRUE(fs::exists(newer));
  EXPECT_EQ(List().size(), 1u);
  // Its number is not given again.
  Send(11);
  EXPECT_EQ(Call("map.backup.create", {{"name", "next"}}).result["id"].get<std::string>().substr(0, 6), "000401");
  EXPECT_TRUE(fs::exists(file));
}

TEST_F(Backups, OneThatCannotBeReadNowStays) {
  Send(10);
  const std::string id = Call("map.backup.create", {{"name", "mine"}}).result["id"];
  const fs::path file = Folder() / (id + ".json");
  fs::permissions(file, fs::perms::none);
  if (std::ifstream(file).good()) GTEST_SKIP() << "root reads every file";
  Restart();
  EXPECT_TRUE(List().empty());
  ASSERT_TRUE(fs::exists(file));
  fs::permissions(file, fs::perms::owner_all);
  Restart();
  EXPECT_EQ(List()[0]["id"], id);
}

TEST_F(Backups, NamesAndEmptyMaps) {
  EXPECT_EQ(Call("map.backup.create", {{"name", "a"}}).data["reason"], "NO_MAP");
  Send(10);
  std::string umlauts;
  for (int i = 0; i < 60; ++i) umlauts += "ü";
  EXPECT_TRUE(Call("map.backup.create", {{"name", umlauts}}).ok);
  for (const json& bad : {json(""), json(umlauts + "ü"), json(), json(7), json("\xff")}) {
    EXPECT_EQ(Call("map.backup.create", {{"name", bad}}).code, kRpcInvalidParams);
  }
}

}  // namespace
}  // namespace mowbite_map
