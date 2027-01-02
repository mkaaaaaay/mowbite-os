#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_obstacles/obstacle_service.h"

namespace mowbite_obstacles {
namespace {

namespace fs = std::filesystem;

class TempDir {
 public:
  TempDir() {
    path_ = fs::temp_directory_path() /
            ("obstacles_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(path_);
  }
  ~TempDir() { fs::remove_all(path_); }
  std::string path() const { return path_.string(); }

 private:
  fs::path path_;
};

std::string ReadFile(const fs::path& path) {
  std::ifstream file(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(file), {});
}

Frame At(double stamp, std::vector<Find> finds = {}) {
  Frame frame;
  frame.source = "stereo";
  frame.stamp = stamp;
  frame.sight = true;
  frame.view = {0.466, 0.0, 0.75, -0.75, 0.4, 4.0, 4.0};
  frame.finds = std::move(finds);
  return frame;
}

Find Ball(double x = 2.0) {
  Find find;
  find.kind = Kind::kObject;
  find.class_name = "ball";
  find.score = 0.9;
  find.x = x;
  find.radius = 0.1;
  find.box_x = 300;
  find.box_y = 200;
  find.box_w = 20;
  find.box_h = 20;
  return find;
}

// A thing known by its shape alone.
Find Lump(double x = 2.0) {
  Find find = Ball(x);
  find.kind = Kind::kUnknown;
  find.class_name.clear();
  find.score = 1.0;
  return find;
}

class ServiceTest : public ::testing::Test {
 protected:
  using Job = std::pair<std::string, std::string>;

  ServiceTest() { Make(); }

  void Make(ObstacleService::Disk disk = nullptr, size_t images = ServiceConfig().images) {
    ServiceConfig config;
    config.dir = (fs::path(dir.path()) / "obstacles").string();
    config.images = images;
    service = std::make_unique<ObstacleService>(
        config, [this](const std::string& text) { warnings.push_back(text); }, std::move(disk));
    service->Load(1.0e9);
    tracker = Tracker();
    tracker.SetSources({"stereo"});
  }

  void Feed(double t, std::vector<Find> finds = {}) { FeedFrame(At(t, std::move(finds))); }

  void FeedFrame(const Frame& frame) {
    const double t = frame.stamp;
    tracker.OnPose({t, 0.0, 0.0, 0.0, 0.0}, t);
    service->OnSensorFrame(frame);
    service->OnFrame(tracker, tracker.OnFrame(frame, t), t);
  }

  Json Call(const std::string& method, const Json& params = Json::object()) {
    const RpcOutcome outcome = service->Call(method, params);
    if (!outcome.ok) return Json{{"error", outcome.code}, {"message", outcome.message}};
    return outcome.result;
  }

  // A service whose work for the disk waits in jobs until the test does it.
  void MakeQueued(size_t images = ServiceConfig().images) {
    Make([this](const std::string& path, std::string bytes) { jobs.emplace_back(path, std::move(bytes)); }, images);
    service->SetMode(1);
    service->SetPhotos(true);
    service->SetPhotosPeople(true);
  }

  void Work(size_t job) {
    std::string error;
    const bool ok = ObstacleService::DiskWork(jobs[job].first, jobs[job].second, &error);
    service->OnDisk(jobs[job].first, ok, error);
  }

  std::string PhotoPath(const std::string& name) const {
    return (fs::path(dir.path()) / "obstacles" / name).string();
  }

  std::vector<std::string> Types() {
    std::vector<std::string> types;
    for (const auto& [type, details] : service->TakeEvents()) types.push_back(type);
    return types;
  }

  TempDir dir;
  std::vector<std::string> warnings;
  std::vector<Job> jobs;
  std::unique_ptr<ObstacleService> service;
  Tracker tracker;
};

constexpr double kT = 1.0e9;

TEST_F(ServiceTest, OffKeepsNothing) {
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"].size(), 0u);
  EXPECT_TRUE(Types().empty());
  EXPECT_FALSE(service->PhotosWanted());
}

TEST_F(ServiceTest, ShowListsAConfirmedThingAndTellsOnce) {
  service->SetMode(1);
  Feed(kT, {Ball()});
  EXPECT_TRUE(Types().empty());
  Feed(kT + 0.2, {Ball()});
  Feed(kT + 0.4, {Ball()});
  EXPECT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SEEN"});
  const Json list = Call("vision.obstacles.list");
  EXPECT_EQ(list["mode"], "show");
  EXPECT_EQ(list["photos"], false);
  EXPECT_EQ(list["limit"]["entries"], 200);
  ASSERT_EQ(list["obstacles"].size(), 1u);
  EXPECT_EQ(list["obstacles"][0]["kind"], "OBJECT");
  EXPECT_DOUBLE_EQ(list["obstacles"][0]["last_t"].get<double>(), kT + 0.4);
}

TEST_F(ServiceTest, TheModeIsAtMostThatOfThePlatform) {
  service->SetMode(3);
  EXPECT_EQ(service->mode(), Mode::kShow);
  service->SetModeMax(2);
  EXPECT_EQ(service->mode(), Mode::kStop);
  const Json list = Call("vision.obstacles.list");
  EXPECT_EQ(list["mode"], "stop");
  EXPECT_EQ(list["mode_max"], "stop");
  service->SetModeMax(3);
  EXPECT_EQ(service->mode(), Mode::kAvoid);
  EXPECT_EQ(Call("vision.obstacles.list")["mode_max"], "avoid");
  service->SetModeMax(0);
  EXPECT_EQ(service->mode(), Mode::kOff);
  service->SetModeMax(1);
  service->SetMode(0);
  EXPECT_EQ(service->mode(), Mode::kOff);
}

TEST_F(ServiceTest, TheListNamesTheSensitivityAndTheLevelsOfThePlatform) {
  Json list = Call("vision.obstacles.list");
  EXPECT_EQ(list["sensitivity"], "normal");
  EXPECT_EQ(list["sensitivities"], Json::array());
  // Not offered: the setting acts as normal.
  service->SetSensitivity(0);
  EXPECT_EQ(Call("vision.obstacles.list")["sensitivity"], "normal");
  service->SetSensitivities({"relaxed", "loud", "careful"});
  list = Call("vision.obstacles.list");
  EXPECT_EQ(list["sensitivity"], "careful");
  EXPECT_EQ(list["sensitivities"], (Json{"careful", "relaxed"}));
  service->SetSensitivity(1);
  EXPECT_EQ(Call("vision.obstacles.list")["sensitivity"], "normal");
  service->SetSensitivities({});
  service->SetSensitivity(2);
  EXPECT_EQ(Call("vision.obstacles.list")["sensitivity"], "normal");
}

TEST_F(ServiceTest, AnEntryKeepsTheMostTheMowerDidAboutIt) {
  service->SetMode(1);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  const uint32_t track = tracker.tracks().begin()->first;
  service->OnAction(track, "would_stop");
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["action"], "would_stop");
  service->OnAction(track, "slowed");
  service->OnAction(track, "no_such_action");
  service->OnAction(track + 99, "stopped");
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["action"], "would_stop");
  service->OnAction(track, "stopped");
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["action"], "stopped");
}

TEST_F(ServiceTest, AThingKnownByItsShapeIsListedWithItsPhotoAndNoEvent) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  Feed(kT, {Lump()});
  Feed(kT + 0.2, {Lump()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "a photo"});
  service->Tick(kT + 5.0);
  EXPECT_TRUE(Types().empty());
  const Json list = Call("vision.obstacles.list")["obstacles"];
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0]["kind"], "UNKNOWN");
  EXPECT_EQ(list[0]["class"], "");
  EXPECT_FALSE(list[0]["image"].is_null());
}

TEST_F(ServiceTest, AThingKnownByItsShapeInTheWayCountsWhileItMows) {
  service->SetMode(1);
  Feed(kT, {Lump()});
  Feed(kT + 0.2, {Lump()});
  const uint32_t track = tracker.tracks().begin()->first;
  service->OnRobotState("UNDOCKING", "job");
  service->OnInWay(track);
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["action"], "seen");
  service->OnRobotState("MOWING", "job");
  service->OnInWay(track);
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["action"], "would_stop");
}

TEST_F(ServiceTest, ACircleDrivenAroundStandsInTheEntryUntilItGoes) {
  service->SetMode(1);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  const uint32_t track = tracker.tracks().begin()->first;
  Types();
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["keep_out_r"].is_null());
  service->OnAction(track, "avoided", 0.5, 1.25, "lawn", "Lawn");
  Json entry = Call("vision.obstacles.list")["obstacles"][0];
  EXPECT_EQ(entry["action"], "avoided");
  EXPECT_EQ(entry["keep_out_r"], 0.5);
  EXPECT_EQ(entry["left_out"], 1.25);
  const auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].first, "OBSTACLE_AVOIDED");
  EXPECT_EQ(events[0].second["obstacle_id"], entry["id"]);
  EXPECT_EQ(events[0].second["area_id"], "lawn");
  EXPECT_EQ(events[0].second["keep_out_r"], 0.5);
  EXPECT_EQ(events[0].second["x"], entry["x"]);
  EXPECT_EQ(events[0].second["severity"], "info");
  // A circle made anew around it: in the entry, not told again.
  service->OnAction(track, "avoided", 0.55, 1.5, "lawn", "Lawn");
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["keep_out_r"], 0.55);
  EXPECT_TRUE(Types().empty());
  // The track ended; the circle goes all the same, without an event.
  service->OnEnded({track});
  service->OnAction(track, "avoided");
  entry = Call("vision.obstacles.list")["obstacles"][0];
  EXPECT_TRUE(entry["keep_out_r"].is_null());
  EXPECT_TRUE(entry["left_out"].is_null());
  EXPECT_EQ(entry["action"], "avoided");
  EXPECT_TRUE(Types().empty());
}

// The same object under a new track: told once, and its entry keeps the circle made last.
TEST_F(ServiceTest, ACircleMadeAnewUnderAnotherTrackIsNotToldAgain) {
  service->SetMode(1);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  const uint32_t track = tracker.tracks().begin()->first;
  service->OnAction(track, "avoided", 0.5, 1.25, "lawn", "Lawn");
  double t = kT + 0.4;
  while (!tracker.tracks().empty() && t < kT + 60) Feed(t += 0.2);
  Feed(t + 0.2, {Ball()});
  Feed(t + 0.4, {Ball()});
  const uint32_t anew = tracker.tracks().begin()->first;
  ASSERT_NE(anew, track);
  ASSERT_EQ(Call("vision.obstacles.list")["obstacles"].size(), 1u);
  Types();
  service->OnAction(anew, "avoided", 0.55, 1.5, "lawn", "Lawn");
  EXPECT_TRUE(Types().empty());
  service->OnAction(track, "avoided");
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["keep_out_r"], 0.55);
  service->OnAction(anew, "avoided");
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["keep_out_r"].is_null());
}

TEST_F(ServiceTest, ThePhotoOfTheFrameComesWithTheEventAndStays) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  EXPECT_TRUE(service->PhotosWanted());
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  EXPECT_TRUE(Types().empty()) << "OBSTACLE_SEEN waits for the photo";
  const std::string jpeg = "\xff\xd8 a jpeg \xff\xd9";
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, jpeg});
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].second["image"], true);
  EXPECT_EQ(events[0].second["severity"], "info");
  EXPECT_EQ(events[0].second["resume"], "auto");
  const Json entry = Call("vision.obstacles.list")["obstacles"][0];
  ASSERT_TRUE(entry["image"].is_object());
  EXPECT_EQ(entry["image"]["name"], "o1.jpg");
  EXPECT_EQ(entry["image"]["bytes"], jpeg.size());
  EXPECT_EQ(entry["image"]["box"]["w"], 20.0);
  EXPECT_EQ(ReadFile(fs::path(dir.path()) / "obstacles" / "o1.jpg"), jpeg);

  const Json piece = Call("vision.obstacles.image", {{"name", "o1.jpg"}, {"offset", 2}, {"size", 3}});
  EXPECT_EQ(piece["size"], jpeg.size());
  EXPECT_EQ(piece["offset"], 2);
  EXPECT_EQ(piece["data"], "IGEg");
  EXPECT_EQ(piece["type"], "image/jpeg");
  EXPECT_EQ(piece["sha256"], entry["image"]["sha256"]);
  EXPECT_EQ(Call("vision.obstacles.image", {{"name", "o1.jpg"}, {"offset", jpeg.size()}})["data"], "");
}

// With a disk of its own the service does no file work in the thread of its caller, so a slow disk holds up no
// status: the photo waits there and is listed once it is written.
TEST_F(ServiceTest, APhotoIsHandedToTheDiskAndListedOnceWritten) {
  MakeQueued();
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  ASSERT_EQ(jobs.size(), 1u);
  EXPECT_EQ(jobs[0], (Job{PhotoPath("o1.jpg"), "jpeg"}));
  EXPECT_FALSE(fs::exists(PhotoPath("o1.jpg")));
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["image"].is_null());
  EXPECT_EQ(Call("vision.obstacles.image", {{"name", "o1.jpg"}})["error"], -32602);
  EXPECT_TRUE(Types().empty());
  // On its way it is not handed over again.
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  EXPECT_EQ(jobs.size(), 1u);
  Work(0);
  EXPECT_EQ(Types(), (std::vector<std::string>{"OBSTACLE_SEEN"}));
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"][0]["image"]["name"], "o1.jpg");
  EXPECT_EQ(ReadFile(PhotoPath("o1.jpg")), "jpeg");
  EXPECT_TRUE(warnings.empty());
}

TEST_F(ServiceTest, APhotoTheDiskCouldNotWriteIsNotListedAndTriedAgain) {
  MakeQueued();
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  ASSERT_EQ(jobs.size(), 1u);
  service->OnDisk(jobs[0].first, false, "no space");
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_EQ(warnings[0], "Cannot keep the photo of obstacle 1: no space");
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["image"].is_null());
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  EXPECT_EQ(jobs.size(), 2u);
}

TEST_F(ServiceTest, APhotoWrittenAfterItsEntryWentIsRemoved) {
  MakeQueued();
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  ASSERT_EQ(jobs.size(), 1u);
  EXPECT_EQ(Call("vision.obstacles.clear", {{"id", 1}})["removed"], 1);
  Work(0);
  EXPECT_TRUE(fs::exists(PhotoPath("o1.jpg")));
  ASSERT_EQ(jobs.back(), (Job{PhotoPath("o1.jpg"), ""}));
  Work(jobs.size() - 1);
  EXPECT_FALSE(fs::exists(PhotoPath("o1.jpg")));
  EXPECT_TRUE(warnings.empty());
}

// A disk that does not keep up: no more photos wait in memory than there are images.
TEST_F(ServiceTest, PhotosOnTheirWayAreLimited) {
  MakeQueued(1);
  Feed(kT, {Ball(1.2), Ball(3.0)});
  Feed(kT + 0.2, {Ball(1.2), Ball(3.0)});
  ASSERT_EQ(Call("vision.obstacles.list")["obstacles"].size(), 2u);
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  ASSERT_EQ(jobs.size(), 1u);
  Work(0);
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  // The other photo, and the list is not among the jobs before its time.
  ASSERT_EQ(jobs.size(), 2u);
  EXPECT_NE(jobs[1].first, jobs[0].first);
}

TEST_F(ServiceTest, WithoutAPhotoTheEventComesLate) {
  service->SetMode(1);
  service->SetPhotos(true);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->Tick(kT + 2.9);
  EXPECT_TRUE(Types().empty());
  service->Tick(kT + 3.3);
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].second["image"], false);
}

TEST_F(ServiceTest, AnImageOfAnotherFrameIsNoPhoto) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.1, 640, 480, "x"});
  service->OnImage(tracker, {"rear", kT + 0.2, 640, 480, "x"});
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["image"].is_null());
}

TEST_F(ServiceTest, ImagesAreTakenOnlyWhileWanted) {
  service->SetMode(1);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  EXPECT_TRUE(Call("vision.obstacles.list")["obstacles"][0]["image"].is_null());
  EXPECT_FALSE(fs::exists(fs::path(dir.path()) / "obstacles" / "o1.jpg"));
}

TEST_F(ServiceTest, TheListOutlivesARestartAndStrayPhotosGo) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  service->Flush();
  std::ofstream(fs::path(dir.path()) / "obstacles" / "stray.jpg") << "x";
  const Json before = Call("vision.obstacles.list")["obstacles"];
  Make();
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"], before);
  EXPECT_FALSE(fs::exists(fs::path(dir.path()) / "obstacles" / "stray.jpg"));
  EXPECT_TRUE(fs::exists(fs::path(dir.path()) / "obstacles" / "o1.jpg"));
}

TEST_F(ServiceTest, AnEntryWhosePhotoIsGoneLosesIt) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  service->Flush();
  fs::remove(fs::path(dir.path()) / "obstacles" / "o1.jpg");
  Make();
  const Json list = Call("vision.obstacles.list")["obstacles"];
  ASSERT_EQ(list.size(), 1u);
  EXPECT_TRUE(list[0]["image"].is_null());
}

TEST_F(ServiceTest, ClearRemovesEntriesWithTheirPhotos) {
  service->SetMode(1);
  service->SetPhotos(true);
  service->SetPhotosPeople(true);
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "jpeg"});
  service->TakeEvents();
  EXPECT_EQ(Call("vision.obstacles.clear", {{"id", 5}})["error"], -32602);
  EXPECT_EQ(Call("vision.obstacles.clear", {{"id", "1"}})["error"], -32602);
  EXPECT_EQ(Call("vision.obstacles.clear", {{"id", 1}})["removed"], 1);
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].first, "OBSTACLES_CLEARED");
  EXPECT_EQ(events[0].second["obstacle_id"], 1);
  EXPECT_FALSE(fs::exists(fs::path(dir.path()) / "obstacles" / "o1.jpg"));
  EXPECT_EQ(Call("vision.obstacles.image", {{"name", "o1.jpg"}})["error"], -32602);
  EXPECT_EQ(Call("vision.obstacles.clear")["removed"], 0);
  EXPECT_TRUE(service->TakeEvents()[0].second["obstacle_id"].is_null());
}

TEST_F(ServiceTest, BadParametersAreRefused) {
  EXPECT_EQ(Call("vision.obstacles.list", {{"since", "x"}})["error"], -32602);
  EXPECT_EQ(Call("vision.obstacles.image", {{"name", "../list.json"}})["error"], -32602);
  EXPECT_EQ(Call("vision.obstacles.image", Json::object())["error"], -32602);
  EXPECT_EQ(Call("camera.list")["error"], -32601);
}

TEST_F(ServiceTest, TheSightIsToldOnceItSettles) {
  service->SetMode(1);
  service->SetSight(false, "TOO_DARK", "stereo", kT);
  service->Tick(kT + 1.0);
  EXPECT_TRUE(Types().empty());
  EXPECT_EQ(Call("vision.obstacles.list")["sight"]["reason"], "TOO_DARK");
  service->Tick(kT + 2.1);
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].first, "OBSTACLE_SIGHT");
  EXPECT_EQ(events[0].second["ok"], false);
  EXPECT_EQ(events[0].second["reason"], "TOO_DARK");
  // A short flicker back is not told.
  service->SetSight(true, "", "", kT + 3.0);
  service->SetSight(false, "TOO_DARK", "stereo", kT + 3.5);
  service->Tick(kT + 6.0);
  EXPECT_TRUE(Types().empty());
}

// The sensor rests while the mower only stands, and wakes again: no loss of sight. One that stays blind then is.
TEST_F(ServiceTest, AStandbyIsNoLossOfSight) {
  service->SetMode(1);
  service->SetSight(false, "STANDBY", "stereo", kT);
  service->Tick(kT + 100.0);
  EXPECT_EQ(service->SightText(), "STANDBY");
  service->SetSight(true, "", "", kT + 101.0);
  service->Tick(kT + 110.0);
  EXPECT_TRUE(Types().empty());
  service->SetSight(false, "STANDBY", "stereo", kT + 111.0);
  service->Tick(kT + 120.0);
  service->SetSight(false, "COVERED", "stereo", kT + 121.0);
  service->Tick(kT + 124.0);
  const auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].second["reason"], "COVERED");
}

TEST_F(ServiceTest, TheSensorShowsTheSightOrOff) {
  EXPECT_EQ(service->SightText(), "off");
  service->SetMode(1);
  EXPECT_EQ(service->SightText(), "ok");
  service->SetSight(false, "SELF_TEST", "stereo", kT);
  EXPECT_EQ(service->SightText(), "SELF_TEST");
  service->SetMode(0);
  EXPECT_EQ(service->SightText(), "off");
}

// job_id of an entry: the job robot_state names at its last sighting; without one an entry keeps its job.
TEST_F(ServiceTest, AnEntryNamesTheJobItWasLastSeenIn) {
  service->SetMode(1);
  const auto job_of = [this](int id) {
    const Json list = Call("vision.obstacles.list")["obstacles"];
    for (const Json& entry : list) {
      if (entry["id"] == id) return entry["job_id"];
    }
    return Json("no entry");
  };
  service->OnRobotState("IDLE");
  Feed(kT, {Ball(2.0)});
  Feed(kT + 0.2, {Ball(2.0)});
  EXPECT_TRUE(job_of(1).is_null());
  // Off the station for a job, and home after it.
  service->OnRobotState("UNDOCKING", "job-a");
  Feed(kT + 0.4, {Ball(2.0)});
  EXPECT_EQ(job_of(1), "job-a");
  service->OnRobotState("PAUSED", "job-a");
  service->OnRobotState("DOCKING", "job-a");
  Feed(kT + 0.6, {Ball(2.0), Ball(3.0)});
  Feed(kT + 0.8, {Ball(2.0), Ball(3.0)});
  EXPECT_EQ(job_of(2), "job-a");
  // Docking by command, and leaving the station for a drive.
  service->OnRobotState("IDLE");
  service->OnRobotState("DOCKING");
  Feed(kT + 1.0, {Ball(2.0), Ball(1.2)});
  Feed(kT + 1.2, {Ball(2.0), Ball(1.2)});
  service->OnRobotState("UNDOCKING");
  Feed(kT + 1.4, {Ball(2.0), Ball(1.2)});
  service->OnRobotState("IDLE");
  service->OnRobotState("MOWING", "job-b");
  EXPECT_TRUE(job_of(3).is_null());
  EXPECT_EQ(job_of(1), "job-a");
  // The next job sees one of them again.
  Feed(kT + 1.6, {Ball(2.0)});
  EXPECT_EQ(job_of(1), "job-b");
  EXPECT_EQ(job_of(2), "job-a");
  EXPECT_TRUE(job_of(3).is_null());
  // The list keeps it over a restart.
  service->Flush();
  const Json before = Call("vision.obstacles.list")["obstacles"];
  Make();
  EXPECT_EQ(Call("vision.obstacles.list")["obstacles"], before);
}

// A job that starts without sight tells it once more as a warning after sight_settle, with the reason and source of the
// list.
TEST_F(ServiceTest, AJobStartingWithoutSightIsToldAgain) {
  service->SetMode(1);
  service->SetSight(false, "COVERED", "stereo", kT);
  service->Tick(kT + 2.1);
  ASSERT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SIGHT"});
  for (const char* state : {"IDLE", "UNDOCKING", "MOWING"}) service->OnRobotState(state);
  service->Tick(kT + 4.0);
  EXPECT_TRUE(Types().empty());
  service->Tick(kT + 4.2);
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].first, "OBSTACLE_SIGHT");
  EXPECT_EQ(events[0].second,
            (Json{{"ok", false}, {"reason", "COVERED"}, {"source", "stereo"}, {"at_start", true},
                  {"severity", "warning"}, {"resume", "auto"}}));
  EXPECT_TRUE(mowbite_api::CheckEvent("OBSTACLE_SIGHT", events[0].second).empty());
  // A pause and its end, docking and driving home start nothing.
  for (const char* state : {"PAUSED", "MOWING", "DOCKING", "IDLE", "DOCKING"}) service->OnRobotState(state);
  service->Tick(kT + 9.0);
  EXPECT_TRUE(Types().empty());
  // From the lawn into mowing with another reason.
  service->SetSight(false, "SELF_TEST", "stereo", kT + 9.0);
  service->Tick(kT + 11.5);
  EXPECT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SIGHT"});
  service->OnRobotState("IDLE");
  service->OnRobotState("MOWING");
  service->Tick(kT + 14.0);
  events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].second["reason"], "SELF_TEST");
  EXPECT_EQ(events[0].second["at_start"], true);
}

// On the station the heading comes with the start: seeing soon after is no start without sight, and a job that ended
// before tells nothing either.
TEST_F(ServiceTest, AJobThatSeesSoonAfterItsStartTellsNothing) {
  service->SetMode(1);
  service->SetSight(false, "NO_POSE", "stereo", kT);
  service->Tick(kT + 2.1);
  ASSERT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SIGHT"});
  service->OnRobotState("IDLE");
  service->OnRobotState("UNDOCKING");
  service->SetSight(true, "", "", kT + 2.5);
  service->Tick(kT + 2.6);
  service->SetSight(false, "COVERED", "stereo", kT + 2.7);
  service->Tick(kT + 4.5);
  EXPECT_TRUE(Types().empty());

  service->Tick(kT + 5.0);
  EXPECT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SIGHT"});
  service->OnRobotState("IDLE");
  service->OnRobotState("MOWING");
  service->OnRobotState("IDLE");
  service->Tick(kT + 9.0);
  EXPECT_TRUE(Types().empty());
}

TEST_F(ServiceTest, NoWordAtTheStartWithSightOrWithTheObstaclesOff) {
  service->SetMode(1);
  service->OnRobotState("IDLE");
  service->OnRobotState("MOWING");
  service->Tick(kT + 3.0);
  EXPECT_TRUE(Types().empty());
  service->SetMode(0);
  service->SetSight(false, "COVERED", "stereo", kT + 3.0);
  service->OnRobotState("IDLE");
  service->OnRobotState("UNDOCKING");
  service->Tick(kT + 9.0);
  EXPECT_TRUE(Types().empty());
  // The first state after a restart of the node is no start.
  Make();
  service->SetMode(1);
  service->SetSight(false, "COVERED", "stereo", kT);
  service->OnRobotState("MOWING");
  service->Tick(kT + 1.0);
  EXPECT_TRUE(Types().empty());
  service->Tick(kT + 3.0);
  EXPECT_EQ(Types(), std::vector<std::string>{"OBSTACLE_SIGHT"});
}

TEST_F(ServiceTest, ANewEntryIsWrittenSoonAFollowingOneSeldom) {
  service->SetMode(1);
  const fs::path file = fs::path(dir.path()) / "obstacles" / "list.json";
  Feed(kT, {Ball()});
  Feed(kT + 0.2, {Ball()});
  service->Tick(kT + 0.3);
  const std::string first = ReadFile(file);
  EXPECT_NE(first.find("\"ball\""), std::string::npos);
  // The entry only follows its track: kept after a minute, not after five seconds.
  Feed(kT + 0.4, {Ball(2.3)});
  service->Tick(kT + 5.4);
  EXPECT_EQ(ReadFile(file), first);
  service->Tick(kT + 60.4);
  const std::string followed = ReadFile(file);
  EXPECT_NE(followed, first);
  // A new entry again after five seconds.
  Feed(kT + 60.6, {Ball(4.0)});
  Feed(kT + 60.8, {Ball(4.0)});
  service->Tick(kT + 61.0);
  EXPECT_EQ(ReadFile(file), followed);
  service->Tick(kT + 65.5);
  EXPECT_NE(ReadFile(file), followed);
}

Find Person(double x = 2.5) {
  Find find = Ball(x);
  find.kind = Kind::kPerson;
  find.class_name = "person";
  return find;
}

class PeopleTest : public ServiceTest {
 protected:
  PeopleTest() {
    service->SetMode(1);
    service->SetPhotos(true);
    Feed(kT, {Ball()});
    Feed(kT + 0.2, {Ball()});
    Types();
  }

  bool Kept() {
    return !Call("vision.obstacles.list")["obstacles"][0]["image"].is_null() &&
           fs::exists(fs::path(dir.path()) / "obstacles" / "o1.jpg");
  }
};

TEST_F(PeopleTest, PhotosOfPeopleAreOffUntilSet) {
  EXPECT_FALSE(service->PhotosPeople());
  service->SetPhotosPeople(true);
  EXPECT_TRUE(service->PhotosPeople());
}

TEST_F(PeopleTest, AnImageCountsOnceASecondOfFramesAfterItShowedNoPerson) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  EXPECT_FALSE(Kept());
  Feed(kT + 0.7, {Ball()});
  Feed(kT + 1.1, {Ball()});
  EXPECT_FALSE(Kept());
  Feed(kT + 1.25, {Ball()});
  EXPECT_TRUE(Kept());
  auto events = service->TakeEvents();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].second["image"], true);
}

TEST_F(PeopleTest, APersonWithinASecondOfTheImageOnTheSameCameraDropsIt) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  Feed(kT + 1.0, {Ball(), Person()});
  Feed(kT + 1.5, {Ball()});
  Feed(kT + 2.5, {Ball()});
  EXPECT_FALSE(Kept());
  // The next image is a second after the person.
  service->OnImage(tracker, {"stereo", kT + 2.5, 640, 480, "y"});
  Feed(kT + 3.6, {Ball()});
  EXPECT_TRUE(Kept());
  EXPECT_EQ(ReadFile(fs::path(dir.path()) / "obstacles" / "o1.jpg"), "y");
}

TEST_F(PeopleTest, APersonBeforeTheImageDropsItAsWell) {
  Feed(kT + 0.4, {Ball(), Person()});
  Feed(kT + 0.9, {Ball()});
  service->OnImage(tracker, {"stereo", kT + 0.9, 640, 480, "x"});
  Feed(kT + 1.5, {Ball()});
  Feed(kT + 2.0, {Ball()});
  EXPECT_FALSE(Kept());
}

TEST_F(PeopleTest, APersonWithoutAPlaceCounts) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  Frame frame = At(kT + 0.5, {Ball()});
  frame.unplaced.push_back({Kind::kPerson, 0.3, 0.1});
  FeedFrame(frame);
  Feed(kT + 1.3, {Ball()});
  EXPECT_FALSE(Kept());
}

TEST_F(PeopleTest, APersonTooFarAwayForEitherListCounts) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  Frame frame = At(kT + 0.5, {Ball()});
  frame.person = true;
  FeedFrame(frame);
  Feed(kT + 1.3, {Ball()});
  EXPECT_FALSE(Kept());
}

TEST_F(PeopleTest, AFrameWithoutSightInTheWindowDropsIt) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  Frame blind = At(kT + 0.6);
  blind.sight = false;
  blind.reason = "TOO_DARK";
  FeedFrame(blind);
  Feed(kT + 1.3, {Ball()});
  EXPECT_FALSE(Kept());
}

TEST_F(PeopleTest, APersonOfAnotherCameraDoesNotCount) {
  service->OnImage(tracker, {"stereo", kT + 0.2, 640, 480, "x"});
  Frame rear = At(kT + 0.5, {Person()});
  rear.source = "rear";
  service->OnSensorFrame(rear);
  Feed(kT + 1.3, {Ball()});
  EXPECT_TRUE(Kept());
}

TEST_F(PeopleTest, WithPeopleAllowedAnImageCountsAtOnce) {
  service->SetPhotosPeople(true);
  Feed(kT + 0.3, {Ball(), Person()});
  service->OnImage(tracker, {"stereo", kT + 0.3, 640, 480, "x"});
  EXPECT_TRUE(Kept());
}

class LabelTest : public ServiceTest {
 protected:
  LabelTest() {
    service->SetMode(1);
    Feed(kT, {Ball()});
    Feed(kT + 0.2, {Ball()});
    service->Tick(kT + 5.0);
    id = Call("vision.obstacles.list")["obstacles"][0]["id"];
  }

  Json Label(Json params) {
    params["id"] = id;
    return Call("vision.obstacles.label", params);
  }

  Json Listed() { return Call("vision.obstacles.list")["obstacles"][0]["label"]; }

  Json id;
};

TEST_F(LabelTest, AnEntryHasNoLabelUntilTheOwnerGivesOne) {
  EXPECT_TRUE(Listed().is_null());
  const Json right = Label({{"verdict", "right"}});
  EXPECT_EQ(right["label"]["verdict"], "right");
  EXPECT_TRUE(right["label"]["class"].is_null());
  EXPECT_EQ(right["label"]["t"], kT + 5.0);
  EXPECT_EQ(Listed(), right["label"]);
}

TEST_F(LabelTest, WrongNamesWhatItReallyIs) {
  EXPECT_EQ(Label({{"verdict", "wrong"}, {"class", "hedgehog"}})["label"]["class"], "hedgehog");
  const Json other = Label({{"verdict", "wrong"}, {"class", "other"}, {"other", "watering can"}});
  EXPECT_EQ(other["label"]["other"], "watering can");
  EXPECT_EQ(Listed()["class"], "other");
  EXPECT_EQ(Label({{"verdict", "wrong"}, {"class", "nothing"}})["label"]["other"], nullptr);
}

TEST_F(LabelTest, NoneTakesTheLabelBack) {
  Label({{"verdict", "right"}});
  EXPECT_TRUE(Label({{"verdict", "none"}})["label"].is_null());
  EXPECT_TRUE(Listed().is_null());
}

TEST_F(LabelTest, WhatDoesNotFitIsRefused) {
  for (const Json& params : {Json{{"verdict", "maybe"}}, Json{{"verdict", "wrong"}},
                             Json{{"verdict", "wrong"}, {"class", "unicorn"}},
                             Json{{"verdict", "wrong"}, {"class", "other"}},
                             Json{{"verdict", "wrong"}, {"class", "other"}, {"other", std::string(61, 'a')}},
                             Json{{"verdict", "wrong"}, {"class", "ball"}, {"other", "a ball"}},
                             Json{{"verdict", "right"}, {"class", 3}}}) {
    EXPECT_EQ(Label(params)["error"], -32602) << params;
  }
  EXPECT_EQ(Call("vision.obstacles.label", {{"id", 99}, {"verdict", "right"}})["error"], -32602);
  EXPECT_TRUE(Listed().is_null());
}

TEST_F(LabelTest, TheLabelOutlivesARestart) {
  Label({{"verdict", "wrong"}, {"class", "other"}, {"other", "watering can"}});
  service->Flush();
  const Json before = Listed();
  Make();
  EXPECT_EQ(Listed(), before);
}

}  // namespace
}  // namespace mowbite_obstacles
