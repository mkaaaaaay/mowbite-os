#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_obstacles/emergency_photos.h"

namespace mowbite_obstacles {
namespace {

namespace fs = std::filesystem;

class TempDir {
 public:
  TempDir() {
    path_ = fs::temp_directory_path() /
            ("emergency_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(path_);
  }
  ~TempDir() { fs::remove_all(path_); }
  std::string path() const { return path_.string(); }

 private:
  fs::path path_;
};

std::string Jpeg(size_t size = 1000) {
  std::string jpeg(size, 'x');
  jpeg[0] = static_cast<char>(0xFF);
  jpeg[1] = static_cast<char>(0xD8);
  return jpeg;
}

Json Emergency(const std::string& id, double t, bool begins = true) {
  return {{"id", id}, {"t", t}, {"type", "EMERGENCY"}, {"emergency", begins}, {"reason", 2}};
}

ShotAnswer Shot(double stamp, const std::string& source = "stereo", size_t size = 1000) {
  ShotAnswer answer;
  answer.ok = true;
  answer.source = source;
  answer.stamp = stamp;
  answer.width = 640;
  answer.height = 480;
  answer.jpeg = Jpeg(size);
  return answer;
}

ShotAnswer Refused(const std::string& reason) {
  ShotAnswer answer;
  answer.reason = reason;
  return answer;
}

class EmergencyTest : public ::testing::Test {
 protected:
  void SetUp() override {
    config_.dir = (fs::path(dir_.path()) / "emergency_photos").string();
    Make();
  }

  void Make(bool queued = false) {
    disk_queue_.clear();
    photos_ = std::make_unique<EmergencyPhotos>(
        config_, [this](const std::string& text) { warnings_.push_back(text); },
        queued ? EmergencyPhotos::Disk([this](const std::string& path, std::string bytes) {
          disk_queue_.emplace_back(path, std::move(bytes));
        })
               : EmergencyPhotos::Disk(),
        [this](const std::string& source, double stamp) -> std::optional<bool> {
          const auto it = people_.find(source);
          if (it == people_.end()) return std::nullopt;
          return it->second(stamp);
        });
    photos_->SetOffered(true);
    photos_->SetEnabled(true);
  }

  // Writes what a queued disk holds, in order, and what that queues.
  void RunDisk() {
    while (!disk_queue_.empty()) {
      auto queue = std::exchange(disk_queue_, {});
      for (const auto& [path, bytes] : queue) {
        std::string error;
        const bool ok = EmergencyPhotos::DiskWork(path, bytes, &error);
        photos_->OnDisk(path, ok, error);
      }
    }
  }

  // A whole emergency: event, the answer ahead, the photo saved.
  void Take(const std::string& id, double t) {
    const auto ask = photos_->OnEvent(Emergency(id, t), t);
    ASSERT_TRUE(ask.has_value());
    EXPECT_FALSE(photos_->OnAnswer(ask->serial, Shot(t - 0.05), t + 0.01).has_value());
  }

  std::vector<std::string> Events(const std::string& type) {
    std::vector<std::string> ids;
    for (const auto& [kind, details] : photos_->TakeEvents()) {
      if (kind == type) ids.push_back(details.at("emergency_id").get<std::string>());
    }
    return ids;
  }

  TempDir dir_;
  EmergencyConfig config_;
  std::unique_ptr<EmergencyPhotos> photos_;
  std::vector<std::string> warnings_;
  std::vector<std::pair<std::string, std::string>> disk_queue_;
  // Per camera: whether the frames around a stamp show no person; a camera without an entry has no frames yet.
  std::map<std::string, std::function<std::optional<bool>(double)>> people_{
      {"stereo", [](double) { return std::optional<bool>(true); }}};
};

TEST_F(EmergencyTest, TheStartOfAnEmergencyAsksForTheMomentBeforeItAheadAndKeepsThePhoto) {
  photos_->OnSpeed(99.9, 0.3);
  const auto ask = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  ASSERT_TRUE(ask.has_value());
  EXPECT_EQ(ask->emergency_id, "E1");
  EXPECT_DOUBLE_EQ(ask->before, 100.0);
  EXPECT_EQ(ask->direction, "ahead");
  photos_->OnAnswer(ask->serial, Shot(99.95), 100.02);
  ASSERT_EQ(photos_->photos().size(), 1u);
  const EmergencyPhoto& photo = photos_->photos()[0];
  EXPECT_EQ(photo.name, "E1.jpg");
  EXPECT_EQ(photo.camera_id, "stereo");
  EXPECT_TRUE(fs::exists(fs::path(config_.dir) / "E1.jpg"));
  EXPECT_EQ(fs::status(fs::path(config_.dir) / "E1.jpg").permissions() & fs::perms::others_read, fs::perms::none);
  const auto events = photos_->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].first, "EMERGENCY_PHOTO");
  const Json& details = events[0].second;
  EXPECT_EQ(details["emergency_id"], "E1");
  EXPECT_EQ(details["camera_id"], "stereo");
  EXPECT_EQ(details["image"]["name"], "E1.jpg");
  EXPECT_EQ(details["image"]["bytes"], 1000);
  EXPECT_EQ(details["image"]["type"], "image/jpeg");
  EXPECT_EQ(details["image"]["sha256"], photo.sha256);
  EXPECT_EQ(details["severity"], "info");
}

TEST_F(EmergencyTest, OnlyTheStartOfAnEmergencyWithAPlainIdCounts) {
  EXPECT_FALSE(photos_->OnEvent(Emergency("E1", 100.0, false), 100.0));
  EXPECT_FALSE(photos_->OnEvent(Emergency("../x", 100.0), 100.0));
  EXPECT_FALSE(photos_->OnEvent(Json{{"id", "E2"}, {"t", 100.0}, {"type", "STATE"}, {"emergency", true}}, 100.0));
  EXPECT_FALSE(photos_->OnEvent(Json{{"id", "E3"}, {"type", "EMERGENCY"}, {"emergency", true}}, 100.0));
  // Nothing a broken event holds throws or asks.
  EXPECT_FALSE(photos_->OnEvent(Json{{"id", "E5"}, {"t", 100.0}, {"type", 5}, {"emergency", true}}, 100.0));
  EXPECT_FALSE(photos_->OnEvent(Json{{"id", 5}, {"t", 100.0}, {"type", "EMERGENCY"}, {"emergency", true}}, 100.0));
  EXPECT_FALSE(photos_->OnEvent(Emergency("E6", -1.0), 100.0));
  EXPECT_FALSE(photos_->OnEvent(Emergency("E7", 1e300), 100.0));
  EXPECT_FALSE(photos_->OnEvent(Json::array(), 100.0));
  ASSERT_TRUE(photos_->OnEvent(Emergency("E4", 100.0), 100.0));
  // The same event again asks nothing more.
  EXPECT_FALSE(photos_->OnEvent(Emergency("E4", 100.0), 100.0));
}

TEST_F(EmergencyTest, BackingUpAsksBehindAndAnOffCameraBehindAsksAhead) {
  photos_->OnSpeed(99.8, 0.2);
  photos_->OnSpeed(99.95, -0.2);
  // A speed after the start does not count.
  photos_->OnSpeed(100.05, 0.3);
  const auto ask = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  ASSERT_TRUE(ask);
  EXPECT_EQ(ask->direction, "behind");
  const auto again = photos_->OnAnswer(ask->serial, Refused("OFF"), 100.01);
  ASSERT_TRUE(again);
  EXPECT_EQ((std::pair{again->direction, again->emergency_id}), (std::pair<std::string, std::string>{"ahead", "E1"}));
  EXPECT_DOUBLE_EQ(again->before, 100.0);
  photos_->OnAnswer(again->serial, Shot(99.9), 100.02);
  EXPECT_EQ(photos_->photos().size(), 1u);
}

TEST_F(EmergencyTest, NoFrameAheadEndsIt) {
  const auto ask = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  EXPECT_FALSE(photos_->OnAnswer(ask->serial, Refused("NO_FRAME"), 100.01));
  EXPECT_FALSE(photos_->OnAnswer(ask->serial, Shot(99.9), 100.02));
  EXPECT_TRUE(photos_->photos().empty());
}

TEST_F(EmergencyTest, AnImageOutsideTheWindowNoJpegOrTooLargeIsNotKept) {
  for (const auto& [id, answer] : std::vector<std::pair<std::string, ShotAnswer>>{
           {"A", Shot(100.2)}, {"B", Shot(98.8)}, {"C", Shot(99.9, "../x")}, {"D", Shot(99.9, "stereo", 300 * 1024)}}) {
    const auto ask = photos_->OnEvent(Emergency(id, 100.0), 100.0);
    ASSERT_TRUE(ask);
    photos_->OnAnswer(ask->serial, answer, 100.01);
  }
  ShotAnswer png = Shot(99.9);
  png.jpeg[0] = 'P';
  const auto ask = photos_->OnEvent(Emergency("E", 100.0), 100.0);
  photos_->OnAnswer(ask->serial, png, 100.01);
  EXPECT_TRUE(photos_->photos().empty());
  EXPECT_EQ(warnings_.size(), 5u);
}

// Master 15.12. (1): a camera that never answers holds nothing up; its question goes after answer_wait and the next
// emergency is asked at once.
TEST_F(EmergencyTest, AQuestionWithoutAnswerGoesAndHoldsNothingUp) {
  const auto first = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  ASSERT_TRUE(first);
  const auto second = photos_->OnEvent(Emergency("E2", 100.5), 100.5);
  ASSERT_TRUE(second);
  photos_->Tick(100.0 + config_.answer_wait + 0.01);
  // E1 is late now, E2 not yet.
  EXPECT_FALSE(photos_->OnAnswer(first->serial, Shot(99.9), 102.1));
  photos_->OnAnswer(second->serial, Shot(100.4), 102.1);
  ASSERT_EQ(photos_->photos().size(), 1u);
  EXPECT_EQ(photos_->photos()[0].emergency_id, "E2");
}

TEST_F(EmergencyTest, NoMoreQuestionsAreKeptThanHeld) {
  std::vector<ShotAsk> asks;
  for (size_t i = 0; i <= config_.held; ++i) {
    asks.push_back(*photos_->OnEvent(Emergency("E" + std::to_string(i), 100.0 + i * 0.1), 100.0 + i * 0.1));
  }
  // The oldest gave way.
  photos_->OnAnswer(asks[0].serial, Shot(99.9), 101.0);
  EXPECT_TRUE(photos_->photos().empty());
  photos_->OnAnswer(asks.back().serial, Shot(100.0 + config_.held * 0.1 - 0.1), 101.0);
  EXPECT_EQ(photos_->photos().size(), 1u);
}

// Master 15.12. (3): with obstacle_photos_people off a photo with a person is never written, not even for a moment.
TEST_F(EmergencyTest, AnImageWithAPersonIsNeverWritten) {
  Make(true);
  std::optional<bool> decided;
  people_["stereo"] = [&decided](double) { return decided; };
  const auto ask = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  photos_->OnAnswer(ask->serial, Shot(99.9), 100.01);
  // The frames after it have not come: nothing on the way to the disk.
  photos_->Tick(100.5);
  EXPECT_TRUE(disk_queue_.empty());
  // A person within the window.
  decided = false;
  photos_->TryHeld(101.0);
  EXPECT_TRUE(disk_queue_.empty());
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E1.jpg"));
  EXPECT_TRUE(photos_->TakeEvents().empty());
  // Free of people it is written.
  const auto next = photos_->OnEvent(Emergency("E2", 110.0), 110.0);
  decided = std::nullopt;
  photos_->OnAnswer(next->serial, Shot(109.9), 110.01);
  EXPECT_TRUE(disk_queue_.empty());
  decided = true;
  photos_->TryHeld(111.0);
  ASSERT_EQ(disk_queue_.size(), 1u);
  EXPECT_EQ(fs::path(disk_queue_[0].first).filename(), "E2.jpg");
}

TEST_F(EmergencyTest, AnImageWhoseFramesDoNotComeInTimeGoesUnwritten) {
  Make(true);
  people_.erase("stereo");
  const auto ask = photos_->OnEvent(Emergency("E1", 100.0), 100.0);
  photos_->OnAnswer(ask->serial, Shot(99.9), 100.01);
  photos_->Tick(100.01 + config_.people_wait + 0.01);
  people_["stereo"] = [](double) { return std::optional<bool>(true); };
  photos_->TryHeld(105.0);
  EXPECT_TRUE(disk_queue_.empty());
}

TEST_F(EmergencyTest, TheEventComesOnlyOnceThePhotoIsWritten) {
  Make(true);
  Take("E1", 100.0);
  EXPECT_TRUE(Events("EMERGENCY_PHOTO").empty());
  EXPECT_EQ(photos_->Call("emergency.image", {{"name", "E1.jpg"}}).data["reason"], EmergencyPhotos::kGone);
  RunDisk();
  EXPECT_EQ(Events("EMERGENCY_PHOTO"), std::vector<std::string>{"E1"});
  EXPECT_TRUE(photos_->Call("emergency.image", {{"name", "E1.jpg"}}).ok);
}

TEST_F(EmergencyTest, ThePhotoComesInPiecesAndAGoneOneHasItsOwnReason) {
  Take("E1", 100.0);
  const RpcOutcome first = photos_->Call("emergency.image", {{"name", "E1.jpg"}, {"size", 600}});
  ASSERT_TRUE(first.ok) << first.message;
  EXPECT_EQ(first.result["size"], 1000);
  EXPECT_EQ(first.result["offset"], 0);
  EXPECT_EQ(first.result["type"], "image/jpeg");
  EXPECT_EQ(first.result["sha256"], photos_->photos()[0].sha256);
  const RpcOutcome rest = photos_->Call("emergency.image", {{"name", "E1.jpg"}, {"offset", 600}});
  ASSERT_TRUE(rest.ok);
  EXPECT_EQ(rest.result["offset"], 600);
  const RpcOutcome gone = photos_->Call("emergency.image", {{"name", "E9.jpg"}});
  EXPECT_FALSE(gone.ok);
  EXPECT_EQ(gone.code, mowbite_bridge::kInvalidRequest);
  EXPECT_EQ(gone.data["event"], "EMERGENCY_IMAGE_REFUSED");
  EXPECT_EQ(gone.data["reason"], "PHOTO_GONE");
  EXPECT_EQ(photos_->Call("emergency.image", {{"name", 3}}).code, mowbite_bridge::kInvalidParams);
  EXPECT_EQ(photos_->Call("emergency.image", {{"name", "E1.jpg"}, {"size", 0}}).code, mowbite_bridge::kInvalidParams);
  EXPECT_EQ(photos_->Call("emergency.list", Json::object()).code, mowbite_bridge::kMethodNotFound);
}

TEST_F(EmergencyTest, SwitchedOffEveryPhotoGoesAndNoneIsTaken) {
  Make(true);
  Take("E1", 100.0);
  Take("E2", 200.0);
  RunDisk();
  // One more on its way to the disk as it is switched off.
  Take("E3", 300.0);
  photos_->SetEnabled(false);
  RunDisk();
  EXPECT_TRUE(photos_->photos().empty());
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E1.jpg"));
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E2.jpg"));
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E3.jpg"));
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "list.json"));
  EXPECT_EQ(photos_->Call("emergency.image", {{"name", "E1.jpg"}}).data["reason"], "PHOTO_GONE");
  EXPECT_FALSE(photos_->OnEvent(Emergency("E4", 400.0), 400.0));
  Events("EMERGENCY_PHOTO");
  // On again: the next emergency has its photo.
  photos_->SetEnabled(true);
  Take("E5", 500.0);
  RunDisk();
  EXPECT_EQ(Events("EMERGENCY_PHOTO"), std::vector<std::string>{"E5"});
}

TEST_F(EmergencyTest, NothingIsTakenBeforeTheSettingOrWithoutTheCapability) {
  photos_ = std::make_unique<EmergencyPhotos>(config_, [](const std::string&) {}, nullptr, nullptr);
  photos_->SetOffered(true);
  EXPECT_FALSE(photos_->OnEvent(Emergency("E1", 100.0), 100.0));
  photos_->SetEnabled(true);
  photos_->SetOffered(false);
  EXPECT_FALSE(photos_->OnEvent(Emergency("E2", 100.0), 100.0));
  photos_->SetOffered(true);
  EXPECT_TRUE(photos_->OnEvent(Emergency("E3", 100.0), 100.0));
}

TEST_F(EmergencyTest, AtMostTheLimitsTheOldestGoFirst) {
  config_.photos = 3;
  config_.bytes = 10000;
  Make();
  for (int i = 1; i <= 4; ++i) Take("E" + std::to_string(i), 100.0 * i);
  ASSERT_EQ(photos_->photos().size(), 3u);
  EXPECT_EQ(photos_->photos()[0].emergency_id, "E2");
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E1.jpg"));
  // A large one pushes out by bytes.
  const auto ask = photos_->OnEvent(Emergency("E5", 500.0), 500.0);
  photos_->OnAnswer(ask->serial, Shot(499.9, "stereo", 9500), 500.01);
  ASSERT_EQ(photos_->photos().size(), 1u);
  EXPECT_EQ(photos_->photos()[0].emergency_id, "E5");
}

TEST_F(EmergencyTest, AfterTheDaysAPhotoGoes) {
  Take("E1", 100.0);
  Take("E2", 100.0 + 50 * 86400.0);
  photos_->Tick(100.0 + 91 * 86400.0);
  ASSERT_EQ(photos_->photos().size(), 1u);
  EXPECT_EQ(photos_->photos()[0].emergency_id, "E2");
}

TEST_F(EmergencyTest, TheListIsReadAgainAndStrayFilesGo) {
  Take("E1", 100.0);
  Take("E2", 200.0);
  photos_->Flush();
  std::ofstream(fs::path(config_.dir) / "stray.jpg") << "x";
  std::ofstream(fs::path(config_.dir) / "E2.jpg.tmp") << "x";
  fs::remove(fs::path(config_.dir) / "E1.jpg");
  Make();
  photos_->Load(300.0);
  ASSERT_EQ(photos_->photos().size(), 1u);
  EXPECT_EQ(photos_->photos()[0].emergency_id, "E2");
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "stray.jpg"));
  EXPECT_FALSE(fs::exists(fs::path(config_.dir) / "E2.jpg.tmp"));
  EXPECT_TRUE(photos_->Call("emergency.image", {{"name", "E2.jpg"}}).ok);
}

TEST_F(EmergencyTest, AWriteOfAnotherFolderIsNotItsOwn) {
  EXPECT_FALSE(photos_->OnDisk((fs::path(dir_.path()) / "obstacles" / "o1.jpg").string(), true, ""));
  EXPECT_TRUE(photos_->OnDisk((fs::path(config_.dir) / "list.json").string(), true, ""));
}

}  // namespace
}  // namespace mowbite_obstacles
