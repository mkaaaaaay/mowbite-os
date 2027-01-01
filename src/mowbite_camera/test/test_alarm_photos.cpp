#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "mowbite_camera/alarm_photos.h"
#include "test_util.h"

using namespace mowbite_camera;
namespace fs = std::filesystem;

namespace {

constexpr double kWall = 1800000000.0;
constexpr int64_t kSince = 1799999990;

std::string Jpeg(size_t size, char fill = 'x') {
  std::string bytes(size, fill);
  bytes[0] = '\xFF';
  bytes[1] = '\xD8';
  return bytes;
}

Json Taken(const Json& every, const Json& since = kSince) {
  return {{"state", "taken"}, {"since", since}, {"photos", every}};
}

// The photos on a disk that is done at once, unless it holds them back.
struct Camera {
  TempDir dir;
  AlarmPhotosConfig config;
  std::vector<std::string> warned;
  std::vector<std::pair<std::string, std::string>> held;
  bool slow = false;
  bool broken = false;
  std::unique_ptr<AlarmPhotos> photos;
  double now = 100;

  Camera() {
    config.dir = (dir.path() / "alarm_photos").string();
    Start();
  }
  void Start(double wall = kWall) {
    photos = std::make_unique<AlarmPhotos>(
        config, [this](const std::string& text) { warned.push_back(text); },
        [this](const std::string& path, const std::string& bytes) { held.emplace_back(path, bytes); });
    photos->Load(wall);
    Write();
  }
  void Write() {
    for (const auto& [path, bytes] : std::exchange(held, {})) {
      std::string error = "broken";
      const bool ok = !broken && AlarmPhotos::DiskWork(path, bytes, &error);
      photos->OnDisk(path, ok, error);
    }
    if (!held.empty()) Write();
  }
  void Picture(const std::string& id, size_t size = 1000) {
    photos->OnPicture(id, Jpeg(size), now, kWall + now);
    if (!slow) Write();
  }
  // So many rounds of two cameras, one each s.
  void Rounds(int rounds, double gap = 5, size_t size = 1000) {
    for (int i = 0; i < rounds; ++i, now += gap) {
      Picture("oa_left", size);
      Picture("rear", size);
    }
  }
  size_t Files() const {
    std::error_code code;
    size_t files = 0;
    for ([[maybe_unused]] const auto& file : fs::directory_iterator(config.dir, code)) ++files;
    return files;
  }
  Json List(const Json& params = Json::object()) {
    const auto answer = photos->Call("alarm.photos.list", params);
    EXPECT_TRUE(answer.ok) << answer.message;
    return answer.result;
  }
};

TEST(AlarmPhotos, EachCameraGivesOneAtOnceAndThenEachSoManySeconds) {
  Camera c;
  EXPECT_FALSE(c.photos->Wanted());
  c.Picture("oa_left");
  EXPECT_EQ(c.Files(), 0u);
  c.photos->OnAlarm(Taken(5), kWall);
  ASSERT_TRUE(c.photos->Wanted());
  EXPECT_TRUE(c.photos->Due("oa_left", c.now));
  for (int i = 0; i < 20; ++i, c.now += 0.5) {
    c.Picture("oa_left");
    if (i == 3) c.Picture("rear");
  }
  // 10 s: at 0 and 5 s, and the camera that came later once.
  EXPECT_EQ(c.photos->photos().size(), 3u);
  EXPECT_EQ(c.Files(), 3u);
  EXPECT_FALSE(c.photos->Due("rear", 102));
  c.photos->OnAlarm({{"state", "none"}, {"since", nullptr}, {"photos", nullptr}}, kWall);
  EXPECT_FALSE(c.photos->Wanted());
  c.now += 60;
  c.Picture("oa_left");
  EXPECT_EQ(c.Files(), 3u);
}

TEST(AlarmPhotos, TheOwnerAloneReadsThemAndOnlyAJpegIsKept) {
  Camera c;
  c.photos->OnAlarm(Taken(5), kWall);
  c.photos->OnPicture("rear", "no picture", c.now, kWall);
  c.now += 5;
  c.Picture("rear", 300 * 1024);
  c.now += 5;
  c.photos->OnPicture("../etc", Jpeg(100), c.now, kWall);
  c.Write();
  EXPECT_EQ(c.Files(), 0u);
  EXPECT_EQ(c.warned.size(), 2u);
  c.Picture("rear");
  ASSERT_EQ(c.photos->photos().size(), 1u);
  const fs::path path = fs::path(c.config.dir) / c.photos->photos()[0].Name();
  EXPECT_EQ(fs::status(path).permissions(), fs::perms::owner_read | fs::perms::owner_write);
}

TEST(AlarmPhotos, ListedByAlarmNewestFirstAndInPages) {
  Camera c;
  c.photos->OnAlarm(Taken(5, kSince - 5000), kWall);
  c.Rounds(2);
  c.photos->OnAlarm(Taken(nullptr), kWall);
  c.photos->OnAlarm(Taken(5), kWall);
  c.Rounds(3);
  Json list = c.List();
  ASSERT_EQ(list["alarms"].size(), 2u);
  EXPECT_EQ(list["alarms"][0]["alarm"], kSince);
  EXPECT_EQ(list["alarms"][0]["photos"], 6);
  EXPECT_EQ(list["alarms"][0]["bytes"], 6000);
  EXPECT_LT(list["alarms"][0]["first_t"], list["alarms"][0]["last_t"]);
  EXPECT_EQ(list["alarms"][1]["photos"], 4);
  EXPECT_EQ(list["photos"].size(), 6u);
  EXPECT_EQ(list["more"], false);
  EXPECT_EQ(list["limit"]["days"], 30);
  // Two pages of four and two, none twice.
  list = c.List({{"limit", 4}});
  ASSERT_EQ(list["photos"].size(), 4u);
  EXPECT_EQ(list["more"], true);
  const Json last = list["photos"][3];
  list = c.List({{"limit", 4}, {"before", last["name"]}});
  ASSERT_EQ(list["photos"].size(), 2u);
  EXPECT_LE(list["photos"][0]["t"], last["t"]);
  EXPECT_NE(list["photos"][0]["name"], last["name"]);
  EXPECT_EQ(list["more"], false);
  EXPECT_EQ(c.List({{"alarm", kSince - 5000}})["photos"].size(), 4u);
  EXPECT_EQ(c.List({{"alarm", 7}})["photos"].size(), 0u);
  EXPECT_FALSE(c.photos->Call("alarm.photos.list", {{"before", "../x"}}).ok);
  EXPECT_FALSE(c.photos->Call("alarm.photos.list", {{"limit", 0}}).ok);
}

TEST(AlarmPhotos, GivenOutInPiecesAndGoneAfterDelete) {
  Camera c;
  c.photos->OnAlarm(Taken(5), kWall);
  c.Rounds(2, 5, 70000);
  const std::string name = c.List()["photos"][0]["name"];
  const auto first = c.photos->Call("alarm.photos.image", {{"name", name}});
  ASSERT_TRUE(first.ok) << first.message;
  EXPECT_EQ(first.result["size"], 70000);
  EXPECT_EQ(first.result["sha256"].get<std::string>().size(), 64u);
  const auto rest = c.photos->Call("alarm.photos.image", {{"name", name}, {"offset", 65536}});
  ASSERT_TRUE(rest.ok);
  EXPECT_LT(rest.result["data"].get<std::string>().size(), first.result["data"].get<std::string>().size());
  EXPECT_EQ(c.photos->Call("alarm.photos.image", {{"name", "../../alarm.json"}}).data["reason"], "PHOTO_GONE");
  c.photos->TakeEvents();
  EXPECT_EQ(c.photos->Call("alarm.photos.delete", {{"alarm", 7}}).result["removed"], 0);
  EXPECT_TRUE(c.photos->TakeEvents().empty());
  EXPECT_EQ(c.photos->Call("alarm.photos.delete", {{"alarm", kSince}, {"client", "phone"}}).result["removed"], 4);
  c.Write();
  EXPECT_EQ(c.Files(), 0u);
  const std::vector<Json> told = c.photos->TakeEvents();
  ASSERT_EQ(told.size(), 1u);
  EXPECT_EQ(told[0]["what"], "deleted");
  EXPECT_EQ(told[0]["client"], "phone");
  EXPECT_EQ(c.photos->Call("alarm.photos.image", {{"name", name}}).data["event"], "ALARM_PHOTO_REFUSED");
  // The alarm still stands: it goes on.
  c.Rounds(1);
  EXPECT_EQ(c.Files(), 2u);
}

TEST(AlarmPhotos, ToldOncePerAlarmAlsoOverARestart) {
  Camera c;
  c.photos->OnAlarm(Taken(5), kWall);
  c.Rounds(3);
  std::vector<Json> told = c.photos->TakeEvents();
  ASSERT_EQ(told.size(), 1u);
  EXPECT_EQ(told[0]["what"], "begun");
  EXPECT_EQ(told[0]["alarm"], kSince);
  c.Start();
  EXPECT_EQ(c.photos->photos().size(), 6u);
  c.photos->OnAlarm(Taken(5), kWall);
  c.Rounds(1);
  EXPECT_EQ(c.photos->photos().size(), 8u);
  EXPECT_TRUE(c.photos->TakeEvents().empty());
}

// Without a safe clock the alarm has no since.
TEST(AlarmPhotos, WithoutSinceTheFirstPhotosNameTheAlarm) {
  Camera c;
  c.photos->OnAlarm(Taken(5, nullptr), 5000.7);
  c.Rounds(1);
  c.photos->OnAlarm(Taken(60, nullptr), 6000);
  c.Rounds(1, 60);
  ASSERT_EQ(c.List()["alarms"].size(), 1u);
  EXPECT_EQ(c.List()["alarms"][0]["alarm"], 5000);
}

TEST(AlarmPhotos, ShortOfRoomEarlierAlarmsGoThenTheMiddleOfTheNewest) {
  Camera c;
  c.config.bytes = 20000;
  c.config.first = 6;
  c.Start();
  c.photos->OnAlarm(Taken(5, kSince - 5000), kWall);
  c.Rounds(5);
  c.photos->OnAlarm(Taken(5), kWall);
  const double begun = c.now;
  c.Rounds(4);
  EXPECT_EQ(c.List()["alarms"].size(), 2u);
  c.Rounds(20);
  const auto& photos = c.photos->photos();
  ASSERT_EQ(photos.size(), 20u);
  EXPECT_EQ(c.Files(), 20u);
  for (const AlarmPhoto& photo : photos) EXPECT_EQ(photo.alarm, kSince);
  // The first three rounds and the latest seven.
  const auto at = [&](size_t i) { return static_cast<double>(photos[i].t_ms) / 1000.0 - kWall - begun; };
  EXPECT_NEAR(at(0), 0, 0.01);
  EXPECT_NEAR(at(5), 10, 0.01);
  EXPECT_NEAR(at(6), 17 * 5, 0.01);
  EXPECT_NEAR(at(19), 23 * 5, 0.01);
}

TEST(AlarmPhotos, TheDaysEndThemAndStrangeFilesGo) {
  Camera c;
  c.photos->OnAlarm(Taken(5), kWall);
  c.Rounds(1);
  std::ofstream(c.config.dir + "/1_2_rear.jpg.tmp") << "half";
  std::ofstream(c.config.dir + "/01_2_rear.jpg") << "no name of ours";
  std::ofstream(c.config.dir + "/5_6_rear.jpg");
  c.Start();
  EXPECT_EQ(c.Files(), 2u);
  c.photos->Tick(kWall + 29 * 86400.0);
  c.Write();
  EXPECT_EQ(c.Files(), 2u);
  c.photos->Tick(kWall + 31 * 86400.0);
  c.Write();
  EXPECT_EQ(c.Files(), 0u);
}

TEST(AlarmPhotos, ASlowOrBrokenDiskFillsNoMemory) {
  Camera c;
  c.slow = true;
  c.photos->OnAlarm(Taken(3), kWall);
  c.Rounds(20, 3);
  EXPECT_EQ(c.held.size(), c.config.writing);
  EXPECT_FALSE(c.warned.empty());
  c.broken = true;
  c.Write();
  EXPECT_TRUE(c.photos->photos().empty());
  c.broken = c.slow = false;
  c.Rounds(1, 3);
  EXPECT_EQ(c.photos->photos().size(), 2u);
}

TEST(AlarmPhotos, WithoutAFolderThereAreNone) {
  Camera c;
  c.config.dir.clear();
  c.Start();
  c.photos->OnAlarm(Taken(5), kWall);
  EXPECT_FALSE(c.photos->Wanted());
  c.Rounds(2);
  EXPECT_TRUE(c.photos->photos().empty());
}

}  // namespace
