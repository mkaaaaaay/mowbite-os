#include <gtest/gtest.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_map/sha256.h"
#include "mowbite_sound/sound_service.h"
#include "mowbite_sound/wav.h"
#include "temp_dir.h"

using namespace mowbite_sound;
namespace fs = std::filesystem;

namespace {

struct FakeSink : Sink {
  void Play(const Cue& cue) override {
    calls.push_back("play " + cue.situation);
    cues.push_back(cue);
  }
  void Stop() override { calls.push_back("stop"); }
  bool Ready(const Cue&) const override { return ready; }
  bool AlarmEndsTheSound() const override { return alarm_ends; }
  double Test(double gain) override {
    calls.push_back("test");
    test_gain = gain;
    return 0.6;
  }
  double LoginTone(const std::string& tone, double gain) override {
    calls.push_back("login " + tone);
    test_gain = gain;
    return 0.2;
  }
  std::vector<std::string> calls;
  std::vector<Cue> cues;
  bool Failed() const override {
    return failed;
  }
  bool ready = true;
  bool failed = false;
  bool alarm_ends = false;
  double test_gain = 0;
};

constexpr char kSha[] = "0000000000000000000000000000000000000000000000000000000000000000";

SoundFile Vendor(const std::string& code) {
  return {"vendor", code, 1000, kSha, 1.5};
}

// Every situation with a file.
std::map<std::string, SoundFile> AllFiles() {
  std::map<std::string, SoundFile> files;
  for (const auto& situation : mowbite_api::SoundSituations()) files[situation.name] = Vendor("9");
  return files;
}

struct Fixture {
  explicit Fixture(int volume = 60, bool ask_speaker = false) {
    config.dir = dir.path;
    config.max_volume = 0.8;
    config.volume = volume;
    config.ask_speaker = ask_speaker;
    service = std::make_unique<SoundService>(config, &sink);
    service->SetFiles(AllFiles());
    // The first values after the start only set the scene.
    service->OnRobotState("IDLE", false, 0, false, 0.5, 0);
    service->OnDriverEmergency(false, 0, 0);
  }
  Json Event(const std::string& type, Json details = Json::object()) {
    details["type"] = type;
    return details;
  }
  TempDir dir;
  SoundConfig config;
  FakeSink sink;
  std::unique_ptr<SoundService> service;
};

}  // namespace

TEST(SoundService, MethodsAndLiftBitsAreThoseOfTheCatalog) {
  for (const auto& method : SoundService::Methods()) EXPECT_EQ(mowbite_api::NodeOf(method), "mowbite_sound") << method;
  uint32_t lift = 0;
  for (const auto& bit : mowbite_api::EmergencyBits()) {
    if (bit.name == "LIFT" || bit.name == "LIFT_MULTIPLE") lift |= 1u << bit.bit;
  }
  EXPECT_EQ(kLiftBits, lift);
}

TEST(SoundService, RefusalsCarryTheRatingOfTheCatalog) {
  Fixture f;
  f.service->SetFiles({});
  const auto no_file = f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0);
  ASSERT_TRUE(no_file && !no_file->ok);
  EXPECT_EQ(no_file->code, mowbite_bridge::kInvalidRequest);
  EXPECT_EQ(no_file->data["event"], "SOUND_REFUSED");
  EXPECT_EQ(no_file->data["reason"], "NO_FILE");
  for (const char* code : {"NO_FILE", "EMERGENCY"}) {
    const auto rating = mowbite_api::RateReason("SOUND_REFUSED", code);
    EXPECT_STREQ(rating.severity, "info") << code;
    EXPECT_STREQ(rating.resume, "user") << code;
  }
  const auto* group = mowbite_api::FindReasonGroup("SOUND_REFUSED");
  ASSERT_NE(group, nullptr);
  for (const auto& field : group->fields) {
    if (field.required) {
      EXPECT_TRUE(no_file->data.contains(field.name)) << field.name;
    }
  }
}

TEST(SoundService, EventsAndStatesBecomeSituations) {
  Fixture f;
  f.service->OnEvent(f.Event("STATE", {{"state", "UNDOCKING"}}), 1);
  f.service->OnEvent(f.Event("STATE", {{"state", "MOWING"}}), 2);
  f.service->OnEvent(f.Event("STATE", {{"state", "PAUSED"}}), 3);
  // Back from a pause is no start.
  f.service->OnEvent(f.Event("STATE", {{"state", "MOWING"}}), 4);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 5);
  f.service->OnEvent(f.Event("STATE", {{"state", "DOCKING"}}), 6);
  f.service->OnEvent(f.Event("DOCKING", {{"reason", "RAIN"}}), 7);
  f.service->OnEvent(f.Event("DOCKING", {{"reason", "BATTERY_CRITICAL"}}), 8);
  f.service->OnEvent(f.Event("DOCKING", {{"reason", "MANUAL"}}), 9);
  f.service->OnEvent(f.Event("DOCKING_FAILED", {{"reason", "dock_failed"}}), 10);
  f.service->OnEvent(f.Event("STATE", {{"state", "AREA_RECORDING"}}), 11);
  f.service->OnEvent(f.Event("BLADES", {{"enabled", true}}), 12);
  f.service->OnEvent(Json("not an object"), 13);
  f.service->OnEvent(f.Event("SCHEDULE_START", {{"seconds", 10}}), 14);
  f.service->OnEvent(f.Event("SCHEDULE_START_CANCELED", {{"source", "rpc"}}), 15);
  f.service->OnEvent(f.Event("STATE", {{"state", "MANUAL_MOWING"}}), 16);
  f.service->OnEvent(f.Event("BACKWARDS_START", {{"seconds", 2}}), 17);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play MOWING_START", "play MOWING_PAUSED", "play MOWING_COMPLETE",
                                                     "play DOCKING_START", "play RAIN_DETECTED", "play LOW_BATTERY",
                                                     "play DOCKING_FAILED", "play AREA_RECORDING_MODE",
                                                     "play SCHEDULE_START", "play MANUAL_MOWING_START",
                                                     "play BACKWARDS_START"}));
}

TEST(SoundService, AJobThatGoesOnIsAnnouncedLikeAPlan) {
  Fixture f;
  f.service->OnEvent(f.Event("CONTINUE_START", {{"after", "charge"}, {"seconds", 10}}), 1);
  f.service->OnEvent(f.Event("CONTINUE_CANCELED", {{"source", "rpc"}}), 2);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play SCHEDULE_START"}));
}

TEST(SoundService, ACommandFromAwayIsAnnouncedLikeAPlan) {
  Fixture f;
  f.service->OnEvent(f.Event("REMOTE_START", {{"command", "mowing.start"}, {"seconds", 10}}), 1);
  f.service->OnEvent(f.Event("REMOTE_CANCELED", {{"source", "rpc"}}), 2);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play SCHEDULE_START"}));
}

TEST(SoundService, EveryAnnouncementOfADriveIsHeard) {
  Fixture f;
  f.service->OnEvent(f.Event("REMOTE_START", {{"command", "mowing.start"}, {"seconds", 10}}), 1);
  f.service->OnEvent(f.Event("REMOTE_CANCELED", {{"source", "rpc"}}), 2);
  f.service->OnEvent(f.Event("REMOTE_START", {{"command", "docking.start"}, {"seconds", 10}}), 3);
  f.service->OnEvent(f.Event("DRIVE_ON_START", {{"seconds", 3}}), 4);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>(3, "play SCHEDULE_START")));
  f.sink.calls.clear();
  f.service->OnEvent(f.Event("BACKWARDS_START", {{"seconds", 2}}), 4);
  f.service->OnEvent(f.Event("BACKWARDS_START", {{"seconds", 2}}), 9);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>(2, "play BACKWARDS_START")));
}

// Someone may be bent over a mower that stood for minutes: its announcement sounds until it drives.
TEST(SoundService, TheDriveHomeFromAStandSoundsEveryTenSeconds) {
  Fixture f;
  f.service->OnEvent(f.Event("STATE", {{"state", "PAUSED"}}), 1);
  const auto run = [&f](double from, double to) {
    const size_t before = f.sink.calls.size();
    for (double t = from; t < to; t += 0.5) f.service->OnRobotState("PAUSED", false, 0, false, 0.5, t);
    return std::vector<std::string>(f.sink.calls.begin() + static_cast<std::ptrdiff_t>(before), f.sink.calls.end());
  };
  f.service->OnEvent(f.Event("HOME_START", {{"seconds", 30}}), 20);
  EXPECT_EQ(f.sink.calls.back(), "play SCHEDULE_START");
  EXPECT_EQ(run(20, 60), (std::vector<std::string>(2, "play SCHEDULE_START")));
  f.service->OnEvent(f.Event("HOME_START", {{"seconds", 30}}), 100);
  f.service->OnEvent(f.Event("HOME_CANCELED", {{"source", "rpc"}}), 105);
  EXPECT_TRUE(run(105, 140).empty());
}

TEST(SoundService, ASituationPlaysAtMostOnceInMinGap) {
  Fixture f;
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 100);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 109);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 110.5);
  f.service->OnEvent(f.Event("BATTERY_LOW"), 111);
  EXPECT_EQ(f.sink.calls,
            (std::vector<std::string>{"play MOWING_COMPLETE", "play MOWING_COMPLETE", "play LOW_BATTERY"}));
}

TEST(SoundService, ChargingStartsAndIsDoneOnChangesOnly) {
  Fixture f;
  f.service->OnRobotState("IDLE", false, 0, true, 0.5, 1);
  f.service->OnRobotState("IDLE", false, 0, true, 0.98, 2);
  f.service->OnRobotState("IDLE", false, 0, true, 0.99, 3);
  f.service->OnRobotState("IDLE", false, 0, true, 1.0, 4);
  // Off the contacts at full charge and back on: a start, no second done.
  f.service->OnRobotState("IDLE", false, 0, false, 1.0, 20);
  f.service->OnRobotState("IDLE", false, 0, true, 1.0, 30);
  EXPECT_EQ(f.sink.calls,
            (std::vector<std::string>{"play CHARGING_START", "play CHARGING_DONE", "play CHARGING_START"}));
}

TEST(SoundService, NothingForTheFirstValuesAfterTheStart) {
  TempDir dir;
  FakeSink sink;
  SoundService service({dir.path, 1.0, 60, 10.0}, &sink);
  service.SetFiles(AllFiles());
  // Booted on the dock, in an emergency held from before.
  service.OnRobotState("IDLE", true, 1, true, 1.0, 0);
  service.OnDriverEmergency(true, 1, 0);
  EXPECT_EQ(sink.calls, (std::vector<std::string>{"stop"}));
}

TEST(SoundService, TheEmergencyStopsEverySoundAndOnlyItSpeaks) {
  Fixture f;
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  f.service->OnDriverEmergency(true, 1, 2);
  // robot_state follows a second later: the same emergency.
  f.service->OnRobotState("MOWING", true, 1, false, 0.5, 3);
  f.service->OnEvent(f.Event("STATE", {{"state", "DOCKING"}}), 4);
  f.service->OnRobotState("MOWING", true, 1, true, 0.5, 5);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play MOWING_COMPLETE", "stop", "play EMERGENCY"}));

  const auto play = f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0);
  ASSERT_TRUE(play && !play->ok);
  EXPECT_EQ(play->data["reason"], "EMERGENCY");
  const auto stop = f.service->Call("sound.stop", Json::object(), 0);
  ASSERT_TRUE(stop && !stop->ok);
  EXPECT_EQ(stop->data["reason"], "EMERGENCY");

  // Over once both say so; then sounds play again.
  f.service->OnDriverEmergency(false, 0, 6);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 20);
  EXPECT_EQ(f.sink.calls.back(), "play EMERGENCY");
  f.service->OnRobotState("IDLE", false, 0, true, 0.5, 21);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 22);
  EXPECT_EQ(f.sink.calls.back(), "play MOWING_COMPLETE");
}

TEST(SoundService, ALiftIsAnnouncedAlsoWhenItJoinsAnEmergency) {
  Fixture f;
  f.service->OnDriverEmergency(true, 1u << 3, 1);
  f.service->OnDriverEmergency(false, 0, 30);
  f.service->OnDriverEmergency(true, 1, 31);
  f.service->OnDriverEmergency(true, 1 | (1u << 4), 32);
  f.service->OnDriverEmergency(true, 1 | (1u << 4), 33);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop", "play LIFT_TRIGGERED", "stop", "play EMERGENCY", "stop",
                                                     "play LIFT_TRIGGERED"}));
}

// A Stop and the alarm after it may reach a device in the other order (two topics): where the alarm ends the sound
// itself, only it goes out, and the Stop only where no alarm plays.
TEST(SoundService, AnAlarmThatEndsTheSoundGoesOutWithoutAStop) {
  Fixture f;
  f.sink.alarm_ends = true;
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  f.service->OnDriverEmergency(true, 1, 2);
  f.service->OnDriverEmergency(true, 1 | (1u << 3), 3);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play MOWING_COMPLETE", "play EMERGENCY", "play LIFT_TRIGGERED"}));
  f.service->OnDriverEmergency(false, 0, 4);
  f.service->OnRobotState("IDLE", false, 0, false, 0.5, 5);

  f.sink.calls.clear();
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 0}}, 6)->ok);
  f.service->OnDriverEmergency(true, 1, 7);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop"}));

  // Held since before the start: only the Stop.
  Fixture held;
  held.sink.alarm_ends = true;
  SoundService fresh(held.config, &held.sink);
  fresh.OnDriverEmergency(true, 1, 0);
  EXPECT_EQ(held.sink.calls, (std::vector<std::string>{"stop"}));
}

TEST(SoundService, AnAlarmPlaysEveryTimeAndAlwaysWithASound) {
  Fixture f;
  f.service->OnDriverEmergency(true, 1, 1);
  f.service->OnDriverEmergency(false, 0, 2);
  // Within min_gap of the last one.
  f.service->OnDriverEmergency(true, 1, 8);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop", "play EMERGENCY", "stop", "play EMERGENCY"}));
  ASSERT_EQ(f.sink.cues.size(), 2u);
  EXPECT_TRUE(f.sink.cues[1].alarm);
  // Without a file of the lift it sounds as the emergency, without either as the tone of the player.
  auto files = AllFiles();
  files.erase("LIFT_TRIGGERED");
  f.service->SetFiles(files);
  f.service->OnDriverEmergency(false, 0, 9);
  f.service->OnDriverEmergency(true, 1u << 3, 10);
  EXPECT_EQ(f.sink.cues.back().situation, "LIFT_TRIGGERED");
  EXPECT_EQ(f.sink.cues.back().path, f.dir.path + "/EMERGENCY.wav");
  f.service->SetFiles({});
  f.service->OnDriverEmergency(false, 0, 11);
  f.service->OnDriverEmergency(true, 1, 12);
  EXPECT_EQ(f.sink.cues.back().situation, "EMERGENCY");
  EXPECT_EQ(f.sink.cues.back().path, "");
  EXPECT_TRUE(f.sink.cues.back().alarm);
}

TEST(SoundService, VolumeZeroIsSilentAlsoInAnEmergency) {
  Fixture f(0);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  f.service->OnDriverEmergency(true, 1, 2);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop"}));
}

TEST(SoundService, GainGrowsWithTheSquareOfTheVolumeUpToMaxVolume) {
  Fixture f(50);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  ASSERT_EQ(f.sink.cues.size(), 1u);
  EXPECT_DOUBLE_EQ(f.sink.cues[0].gain, 0.8 * 0.25);
  EXPECT_EQ(f.sink.cues[0].path, f.dir.path + "/MOWING_COMPLETE.wav");
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 100}}, 0)->ok);
  f.service->Call("sound.play", {{"situation", "MOWING_COMPLETE"}}, 0);
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8);
}

TEST(SoundService, VolumeIsKeptAndRefusedOnlyToChangeInAHold) {
  Fixture f;
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 35}}, 0)->ok);
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_EQ(again.volume(), 35);
  EXPECT_EQ(again.files().size(), mowbite_api::SoundSituations().size());

  f.service->SetHold(1800000000);
  const auto refused = f.service->Call("sound.volume", {{"volume", 50}}, 0);
  ASSERT_TRUE(refused && !refused->ok);
  EXPECT_EQ(refused->code, mowbite_bridge::kHold);
  EXPECT_EQ(refused->data, (Json{{"reason", "HOLD"}, {"until", 1800000000}}));
  const auto read = f.service->Call("sound.volume", Json::object(), 0);
  ASSERT_TRUE(read && read->ok);
  EXPECT_EQ(read->result, (Json{{"volume", 35}, {"talk", 80}}));
  EXPECT_EQ(f.service->Call("sound.volume", {{"talk", 50}}, 0)->code, mowbite_bridge::kHold);
  for (const Json& bad : {Json{{"volume", 101}}, Json{{"volume", 2.5}}, Json{{"volume", "50"}}, Json("x"),
                          Json{{"talk", -1}}, Json{{"talk", 101}}, Json{{"volume", 50}, {"talk", "80"}}}) {
    EXPECT_EQ(f.service->Call("sound.volume", bad, 0)->code, mowbite_bridge::kInvalidParams) << bad;
  }
  EXPECT_EQ(f.service->volume(), 35);
  EXPECT_EQ(f.service->talk(), 80);
}

TEST(SoundService, TheTalkHasAVolumeOfItsOwn) {
  Fixture f;
  EXPECT_EQ(f.service->talk(), 80);
  const auto talk = f.service->Call("sound.volume", {{"talk", 25}}, 0);
  ASSERT_TRUE(talk && talk->ok);
  EXPECT_EQ(talk->result, (Json{{"volume", 60}, {"talk", 25}}));
  const auto both = f.service->Call("sound.volume", {{"volume", 0}, {"talk", 100}}, 0);
  ASSERT_TRUE(both && both->ok);
  EXPECT_EQ(both->result, (Json{{"volume", 0}, {"talk", 100}}));
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_EQ(again.volume(), 0);
  EXPECT_EQ(again.talk(), 100);
  // Volume 0 leaves the talk at its own volume.
  double share = -1;
  EXPECT_EQ(f.service->TalkRefusal(&share), "");
  EXPECT_DOUBLE_EQ(share, 1.0);
  ASSERT_TRUE(f.service->Call("sound.volume", {{"talk", 50}}, 0)->ok);
  EXPECT_EQ(f.service->TalkRefusal(&share), "");
  EXPECT_DOUBLE_EQ(share, 0.25);
  ASSERT_TRUE(f.service->Call("sound.volume", {{"talk", 0}}, 0)->ok);
  EXPECT_EQ(f.service->TalkRefusal(&share), "MUTED");
}

TEST(SoundService, AStoreWithoutTalkTakesTheDefault) {
  TempDir dir;
  FakeSink sink;
  SoundService service({dir.path, 1.0, 60, 10.0}, &sink);
  std::ofstream(dir.path + "/sounds.json") << R"({"schema":1,"volume":40,"situations":{},"uploads":{}})";
  EXPECT_EQ(service.Load(), "");
  EXPECT_EQ(service.volume(), 40);
  EXPECT_EQ(service.talk(), SoundConfig{}.talk);
  std::ofstream(dir.path + "/sounds.json") << R"({"schema":1,"volume":40,"talk":101,"situations":{},"uploads":{}})";
  EXPECT_NE(service.Load(), "");
  EXPECT_EQ(service.talk(), SoundConfig{}.talk);
}

// Quiet from 22:00 to 07:00 in UTC with a safe clock; 23:00 is within it.
mowbite_time::QuietFacts SafeClock() {
  mowbite_time::QuietFacts facts;
  facts.clock_ok = true;
  return facts;
}
constexpr int64_t kNight = 23 * 3600;
const Json kNightQuieter =
    Json::parse(R"({"mode":"time","from":"22:00","to":"07:00","effect":"quieter","volume":50})");

TEST(SoundService, TheQuietTimeIsKeptListedAndRefusedWithItsField) {
  Fixture f;
  f.service->SetQuietFacts(SafeClock(), kNight);
  const auto set = f.service->Call("sound.set_quiet", Json{{"quiet", kNightQuieter}}, 0);
  ASSERT_TRUE(set && set->ok) << set->message;
  EXPECT_EQ(set->result, Json::parse(R"({"quiet":{"mode":"time","from":"22:00","to":"07:00","scope":"standing",
      "effect":"quieter","volume":50,"warnings":"keep"}})"));
  const auto list = f.service->Call("sound.list", Json::object(), 0);
  EXPECT_EQ(list->result["quiet"], set->result["quiet"]);
  EXPECT_EQ(list->result["quiet_now"], true);
  EXPECT_EQ(list->result["quiet_next"], 7 * 3600 + 86400);
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_EQ(again.quiet().volume, 50);

  Json bad = kNightQuieter;
  bad["warnings"] = "loud";
  auto refused = f.service->Call("sound.set_quiet", Json{{"quiet", bad}}, 0);
  ASSERT_TRUE(refused && !refused->ok);
  EXPECT_EQ(refused->code, mowbite_bridge::kInvalidParams);
  EXPECT_EQ(refused->data, Json::parse(R"({"field":"quiet.warnings","reason":"value"})"));
  bad = kNightQuieter;
  bad["volume"] = 101;
  EXPECT_EQ(f.service->Call("sound.set_quiet", Json{{"quiet", bad}}, 0)->data["field"], "quiet.volume");
  EXPECT_EQ(f.service->Call("sound.set_quiet", Json::object(), 0)->code, mowbite_bridge::kInvalidParams);
  f.service->SetHold(1800000000);
  EXPECT_EQ(f.service->Call("sound.set_quiet", Json{{"quiet", kNightQuieter}}, 0)->code, mowbite_bridge::kHold);
  EXPECT_EQ(f.service->quiet().volume, 50);
}

TEST(SoundService, TheQuietTimeMakesTheAnnouncementsQuieterOrMutesThem) {
  Fixture f(60);
  ASSERT_TRUE(f.service->Call("sound.set_quiet", Json{{"quiet", kNightQuieter}}, 0)->ok);
  f.service->SetQuietFacts(SafeClock(), kNight);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  ASSERT_EQ(f.sink.cues.size(), 1u);
  EXPECT_DOUBLE_EQ(f.sink.cues[0].gain, 0.8 * 0.3 * 0.3);
  // The warnings keep their volume.
  f.service->OnEvent(f.Event("SCHEDULE_START"), 2);
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8 * 0.6 * 0.6);
  f.service->OnEvent(f.Event("BACKWARDS_START"), 2);
  EXPECT_EQ(f.sink.cues.back().situation, "BACKWARDS_START");
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8 * 0.6 * 0.6);
  f.service->OnDriverEmergency(true, 1, 3);
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8 * 0.6 * 0.6);
  f.service->OnDriverEmergency(false, 0, 4);
  // While it drives the quiet time with scope standing does not hold.
  f.service->OnEvent(f.Event("STATE", {{"state", "IDLE"}, {"sub_state", "DRIVING"}}), 5);
  f.service->OnEvent(f.Event("BATTERY_LOW"), 5);
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8 * 0.6 * 0.6);
  f.service->OnEvent(f.Event("STATE", {{"state", "IDLE"}}), 6);

  Json mute = kNightQuieter;
  mute["effect"] = "mute";
  mute["warnings"] = "quiet";
  ASSERT_TRUE(f.service->Call("sound.set_quiet", Json{{"quiet", mute}}, 0)->ok);
  const size_t before = f.sink.cues.size();
  f.service->OnEvent(f.Event("DOCKING_FAILED"), 30);
  f.service->OnEvent(f.Event("SCHEDULE_START"), 31);
  f.service->OnEvent(f.Event("BACKWARDS_START"), 31);
  f.service->OnDriverEmergency(true, 1, 32);
  EXPECT_EQ(f.sink.cues.size(), before);
  // sound.play is not held.
  f.service->OnDriverEmergency(false, 0, 33);
  ASSERT_TRUE(f.service->Call("sound.play", {{"situation", "DOCKING_FAILED"}}, 0)->ok);
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8 * 0.6 * 0.6);
  // A muted announcement does not count for min_gap: by day it plays at once.
  f.service->SetQuietFacts(SafeClock(), 12 * 3600);
  f.service->OnEvent(f.Event("DOCKING_FAILED"), 34);
  EXPECT_EQ(f.sink.cues.back().situation, "DOCKING_FAILED");
  EXPECT_EQ(f.sink.cues.size(), before + 2);
}

TEST(SoundService, TheSirenSoundsAgainAndAgainAtFullVolume) {
  Fixture f(0);
  Json mute = kNightQuieter;
  mute["effect"] = "mute";
  mute["warnings"] = "quiet";
  ASSERT_TRUE(f.service->Call("sound.set_quiet", Json{{"quiet", mute}}, 0)->ok);
  f.service->SetQuietFacts(SafeClock(), kNight);
  // Lifted, as whoever carries it off does.
  f.service->OnDriverEmergency(true, kLiftBits, 1);
  f.sink.calls.clear();
  f.service->OnAlarm({{"state", "taken"}, {"siren", false}}, 2);
  EXPECT_TRUE(f.sink.calls.empty());
  f.service->OnAlarm({{"state", "taken"}, {"siren", true}}, 3);
  f.service->OnAlarm({{"state", "taken"}, {"siren", true}}, 3.1);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play SIREN"}));
  EXPECT_DOUBLE_EQ(f.sink.cues.back().gain, 0.8);
  EXPECT_TRUE(f.sink.cues.back().alarm);
  // Again once the file of 1.5 s is through, from either source.
  f.service->OnDriverEmergency(true, kLiftBits, 4.4);
  EXPECT_EQ(f.sink.calls.size(), 1u);
  f.service->OnDriverEmergency(true, kLiftBits, 4.5);
  f.service->OnRobotState("IDLE", true, kLiftBits, false, 0.5, 6);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>(3, "play SIREN")));
  f.service->OnAlarm({{"state", "taken"}, {"siren", false}}, 7);
  f.service->OnDriverEmergency(true, kLiftBits, 8);
  EXPECT_EQ(f.sink.calls.size(), 4u);
  EXPECT_EQ(f.sink.calls.back(), "stop");
  // Without a word of the logic it ends by itself.
  f.service->OnAlarm({{"siren", true}}, 10);
  f.sink.calls.clear();
  f.service->OnDriverEmergency(true, kLiftBits, 609);
  EXPECT_EQ(f.sink.calls.size(), 1u);
  f.service->OnDriverEmergency(true, kLiftBits, 611);
  EXPECT_EQ(f.sink.calls.size(), 1u);
}

TEST(SoundService, TheSirenHasATonePlaysOnlyOnAConfirmedSpeakerAndSurvivesNoJson) {
  Fixture f;
  f.service->SetFiles({});
  f.service->OnAlarm({{"siren", true}}, 1);
  ASSERT_EQ(f.sink.cues.size(), 1u);
  EXPECT_EQ(f.sink.cues[0].path, "");
  EXPECT_TRUE(f.sink.cues[0].alarm);
  f.service->OnAlarm(Json(), 2);
  EXPECT_EQ(f.sink.calls.back(), "stop");
  Fixture asked(60, true);
  asked.service->OnAlarm({{"siren", true}}, 1);
  asked.service->OnDriverEmergency(false, 0, 5);
  EXPECT_TRUE(asked.sink.cues.empty());
}

TEST(SoundService, ListShowsEverySituationAndPlayAndStopReachTheSink) {
  Fixture f;
  f.service->SetFiles({{"MOWING_START", Vendor("900001")}});
  const auto list = f.service->Call("sound.list", Json::object(), 0);
  ASSERT_TRUE(list && list->ok);
  const Json& situations = list->result["situations"];
  ASSERT_EQ(situations.size(), mowbite_api::SoundSituations().size());
  EXPECT_EQ(situations[0]["name"], "MOWING_START");
  EXPECT_EQ(situations[0]["file"],
            (Json{{"source", "vendor"}, {"size", 1000}, {"sha256", kSha}, {"seconds", 1.5}}));
  EXPECT_TRUE(situations[1]["file"].is_null());
  EXPECT_EQ(list->result["volume"], 60);

  const auto play = f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0);
  ASSERT_TRUE(play && play->ok);
  EXPECT_EQ(play->result, (Json{{"situation", "MOWING_START"}, {"seconds", 1.5}}));
  EXPECT_TRUE(f.service->Call("sound.stop", Json::object(), 0)->ok);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"play MOWING_START", "stop"}));
  EXPECT_EQ(f.service->Call("sound.play", {{"situation", "NOPE"}}, 0)->code, mowbite_bridge::kInvalidParams);
  EXPECT_FALSE(f.service->Call("light.preview", Json::object(), 0));
}

TEST(SoundService, ACueNamesTheOriginalOfItsSound) {
  Fixture f;
  const std::string other(64, '1');
  f.service->SetFiles({{"MOWING_START", Vendor("900001")}, {"EMERGENCY", {"vendor", "900017", 1000, other, 1.0}}});
  EXPECT_EQ(f.service->ActiveWavs(), (std::map<std::string, std::string>{
                                         {kSha, SoundPath(f.config.dir, "MOWING_START", ".wav")},
                                         {other, SoundPath(f.config.dir, "EMERGENCY", ".wav")}}));
  ASSERT_TRUE(f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0)->ok);
  EXPECT_EQ(f.sink.cues.back().sha256, kSha);
  // A lift without a sound of its own plays the one of the emergency.
  f.service->OnDriverEmergency(true, kLiftBits, 1);
  EXPECT_EQ(f.sink.cues.back().situation, "LIFT_TRIGGERED");
  EXPECT_EQ(f.sink.cues.back().sha256, other);
  EXPECT_EQ(f.sink.cues.back().path, SoundPath(f.config.dir, "EMERGENCY", ".wav"));
  // An alarm without any file is a cue without one.
  f.service->OnDriverEmergency(false, 0, 2);
  f.service->SetFiles({});
  f.service->OnDriverEmergency(true, 1, 3);
  EXPECT_TRUE(f.sink.cues.back().alarm);
  EXPECT_EQ(f.sink.cues.back().path, "");
  EXPECT_EQ(f.sink.cues.back().sha256, "");
}

TEST(SoundService, WithoutAQuestionTheSpeakerIsNullAndItsMethodsAreNotOffered) {
  Fixture f;
  const auto list = f.service->Call("sound.list", Json::object(), 0);
  ASSERT_TRUE(list && list->ok);
  ASSERT_TRUE(list->result.contains("speaker"));
  EXPECT_TRUE(list->result["speaker"].is_null());
  const auto offered = f.service->Offered();
  EXPECT_EQ(offered.size() + 3, SoundService::Methods().size());
  for (const char* method : {"sound.test", "sound.speaker", "sound.login_tone"}) {
    EXPECT_EQ(std::count(offered.begin(), offered.end(), method), 0) << method;
    EXPECT_FALSE(f.service->Call(method, {{"present", true}}, 0)) << method;
  }
  EXPECT_FALSE(f.service->HostSounds());
  EXPECT_TRUE(f.sink.calls.empty());
}

TEST(SoundService, TheSoundsOfTheBoardFollowTheWordOfTheOwnerOnceTheDriverTookThem) {
  Fixture f(60, true);
  auto board = [&f] { return f.service->Call("sound.list", Json::object(), 1)->result["board_sounds"]; };
  EXPECT_EQ(board(), "own");
  EXPECT_EQ(f.service->FirmwareSoundsWanted(), "");
  const auto present = f.service->Call("sound.speaker", {{"present", true}}, 1);
  EXPECT_EQ(present->result, (Json{{"speaker", "present"}, {"board_sounds", "pending"}}));
  EXPECT_EQ(f.service->FirmwareSoundsWanted(), "quiet");
  EXPECT_EQ(f.service->OnFirmwareSounds(""), "");
  EXPECT_EQ(board(), "pending");
  EXPECT_EQ(f.service->OnFirmwareSounds("quiet"), "");
  EXPECT_EQ(board(), "quiet");
  // Stored: after a restart the board still holds them.
  ASSERT_EQ(f.service->Load(), "");
  EXPECT_EQ(board(), "quiet");
  const auto absent = f.service->Call("sound.speaker", {{"present", false}}, 2);
  EXPECT_EQ(absent->result, (Json{{"speaker", "absent"}, {"board_sounds", "pending"}}));
  EXPECT_EQ(f.service->FirmwareSoundsWanted(), "own");
  EXPECT_EQ(f.service->OnFirmwareSounds("own"), "");
  EXPECT_EQ(board(), "own");
  EXPECT_EQ(f.service->FirmwareSoundsWanted(), "");
  ASSERT_EQ(f.service->Load(), "");
  EXPECT_EQ(f.service->FirmwareSoundsWanted(), "");

  Fixture card;
  EXPECT_TRUE(card.service->Call("sound.list", Json::object(), 1)->result["board_sounds"].is_null());
  EXPECT_EQ(card.service->FirmwareSoundsWanted(), "");
}

TEST(SoundService, TheLoginTonesPlayOnlyOnAConfirmedSpeaker) {
  Fixture f(60, true);
  auto tone = [&f](const Json& params) { return f.service->Call("sound.login_tone", params, 1); };
  EXPECT_EQ(tone({{"tone", "login-request"}})->data["reason"], "NO_SPEAKER");
  ASSERT_TRUE(f.service->Call("sound.speaker", {{"present", true}}, 1)->ok);
  for (const Json& params : {Json::object(), Json{{"tone", "beep"}}, Json{{"tone", 3}}}) {
    EXPECT_EQ(tone(params)->code, mowbite_bridge::kInvalidParams) << params.dump();
  }
  const auto opened = tone({{"tone", "login-opened"}});
  ASSERT_TRUE(opened && opened->ok);
  EXPECT_EQ(opened->result, (Json{{"seconds", 0.2}}));
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"login login-opened"}));
  f.sink.ready = false;
  EXPECT_EQ(tone({{"tone", "login-closed"}})->data["reason"], "NOT_READY");
  f.sink.ready = true;
  f.service->OnDriverEmergency(true, 1, 2);
  EXPECT_EQ(tone({{"tone", "login-closed"}})->data["reason"], "EMERGENCY");
  f.service->OnDriverEmergency(false, 0, 3);
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 0}}, 4)->ok);
  f.sink.calls.clear();
  EXPECT_EQ(tone({{"tone", "login-refused"}})->result, (Json{{"seconds", 0.0}}));
  EXPECT_TRUE(f.sink.calls.empty());
}

TEST(SoundService, NothingPlaysButTheTestToneUntilTheOwnerConfirmsTheSpeaker) {
  Fixture f(60, true);
  EXPECT_EQ(f.service->Offered(), SoundService::Methods());
  EXPECT_EQ(f.service->Call("sound.list", Json::object(), 0)->result["speaker"], "unset");
  EXPECT_FALSE(f.service->HostSounds());

  // Events, alarms and the stop of an emergency stay away from the device: what it plays by itself is untouched.
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  f.service->OnDriverEmergency(true, 1, 2);
  f.service->OnDriverEmergency(false, 0, 3);
  EXPECT_TRUE(f.service->Call("sound.stop", Json::object(), 3)->ok);
  const auto refused = f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 3);
  ASSERT_TRUE(refused && !refused->ok);
  EXPECT_EQ(refused->data["reason"], "NO_SPEAKER");
  EXPECT_TRUE(f.sink.calls.empty());

  const auto test = f.service->Call("sound.test", Json::object(), 4);
  ASSERT_TRUE(test && test->ok);
  EXPECT_EQ(test->result, (Json{{"seconds", 0.6}, {"volume", 60}}));
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"test"}));
  EXPECT_NEAR(f.sink.test_gain, 0.8 * 0.36, 1e-9);
  // The test alone stores nothing.
  EXPECT_EQ(f.service->Call("sound.list", Json::object(), 4)->result["speaker"], "unset");

  const auto present = f.service->Call("sound.speaker", {{"present", true}}, 5);
  ASSERT_TRUE(present && present->ok);
  EXPECT_EQ(present->result, (Json{{"speaker", "present"}, {"board_sounds", "pending"}}));
  EXPECT_TRUE(f.service->HostSounds());
  EXPECT_EQ(f.service->Call("sound.list", Json::object(), 5)->result["speaker"], "present");
  EXPECT_TRUE(f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 5)->ok);
  f.service->OnDriverEmergency(true, 1, 6);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"test", "play MOWING_START", "stop", "play EMERGENCY"}));
  f.service->OnDriverEmergency(false, 0, 7);

  // Kept over a restart.
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_TRUE(again.HostSounds());

  // No at any time, without a test; the sound that plays ends.
  f.sink.calls.clear();
  const auto absent = f.service->Call("sound.speaker", {{"present", false}}, 8);
  ASSERT_TRUE(absent && absent->ok);
  EXPECT_EQ(absent->result, (Json{{"speaker", "absent"}, {"board_sounds", "own"}}));
  EXPECT_FALSE(f.service->HostSounds());
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop"}));
  EXPECT_EQ(f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 9)->data["reason"], "NO_SPEAKER");
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 30);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"stop"}));
  EXPECT_TRUE(f.service->Call("sound.test", Json::object(), 31)->ok);
  SoundService third(f.config, &f.sink);
  EXPECT_EQ(third.Load(), "");
  EXPECT_FALSE(third.HostSounds());
}

TEST(SoundService, TheTestToneAndPlayWaitForTheSpeaker) {
  Fixture f(0, true);
  ASSERT_TRUE(f.service->Call("sound.speaker", {{"present", true}}, 0)->ok);
  // At volume 0 the tone still has to be heard.
  const auto test = f.service->Call("sound.test", Json::object(), 0);
  ASSERT_TRUE(test && test->ok);
  EXPECT_EQ(test->result["volume"], kTestVolume);
  EXPECT_NEAR(f.sink.test_gain, 0.8 * 0.36, 1e-9);
  f.sink.calls.clear();
  // In the quiet time as well: the owner asked for it.
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 50}}, 0)->ok);
  const Json mute = Json::parse(R"({"mode":"time","from":"22:00","to":"07:00","effect":"mute"})");
  ASSERT_TRUE(f.service->Call("sound.set_quiet", {{"quiet", mute}}, 0)->ok);
  f.service->SetQuietFacts(SafeClock(), kNight);
  f.service->OnEvent(f.Event("JOB_COMPLETE"), 1);
  EXPECT_TRUE(f.sink.calls.empty());
  EXPECT_TRUE(f.service->Call("sound.test", Json::object(), 1)->ok);
  EXPECT_EQ(f.sink.calls, (std::vector<std::string>{"test"}));

  f.sink.ready = false;
  for (const auto& refused : {f.service->Call("sound.test", Json::object(), 2),
                              f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 2)}) {
    ASSERT_TRUE(refused && !refused->ok);
    EXPECT_EQ(refused->data["event"], "SOUND_REFUSED");
    EXPECT_EQ(refused->data["reason"], "NOT_READY");
  }
  f.sink.ready = true;
  f.service->OnDriverEmergency(true, 1, 3);
  f.sink.calls.clear();
  const auto emergency = f.service->Call("sound.test", Json::object(), 3);
  ASSERT_TRUE(emergency && !emergency->ok);
  EXPECT_EQ(emergency->data["reason"], "EMERGENCY");
  EXPECT_TRUE(f.sink.calls.empty());
}

TEST(SoundService, TheSpeakerTakesABooleanAndNoChangeInAHold) {
  Fixture f(60, true);
  for (const Json& bad : {Json::object(), Json{{"present", "yes"}}, Json{{"present", 1}}, Json("x")}) {
    EXPECT_EQ(f.service->Call("sound.speaker", bad, 0)->code, mowbite_bridge::kInvalidParams) << bad;
  }
  f.service->SetHold(1800000000);
  const auto refused = f.service->Call("sound.speaker", {{"present", true}}, 0);
  ASSERT_TRUE(refused && !refused->ok);
  EXPECT_EQ(refused->code, mowbite_bridge::kHold);
  EXPECT_EQ(f.service->Call("sound.list", Json::object(), 0)->result["speaker"], "unset");
}

TEST(SoundService, LoadRefusesABrokenStore) {
  TempDir dir;
  FakeSink sink;
  SoundService service({dir.path, 1.0, 60, 10.0}, &sink);
  std::ofstream(dir.path + "/sounds.json") << R"({"schema":1,"volume":60,"situations":{"NOPE":{}}})";
  EXPECT_NE(service.Load(), "");
  EXPECT_TRUE(service.files().empty());
  EXPECT_EQ(service.volume(), 60);
  std::ofstream(dir.path + "/sounds.json") << R"({"schema":1,"volume":60,"speaker":"maybe"})";
  EXPECT_NE(service.Load(), "");
  EXPECT_FALSE(service.HostSounds());
}

// A store this version cannot read is kept aside and the uploads beside it stay, also over the next start.
TEST(SoundService, ABrokenStoreKeepsTheUploads) {
  TempDir dir;
  FakeSink sink;
  SoundService service({dir.path, 1.0, 60, 10.0}, &sink);
  const std::string store = R"({"schema":1,"volume":60,"situations":{"NEW_SITUATION":{}}})";
  // An upload is written before the store names it.
  fs::create_directories(dir.path + "/upload");
  std::ofstream(dir.path + "/upload/MOWING_START-0123456789abcdef.wav") << "wav";
  std::ofstream(dir.path + "/sounds.json") << store;
  EXPECT_NE(service.Load(), "");
  EXPECT_EQ(service.Load(), "");
  EXPECT_TRUE(fs::exists(dir.path + "/upload/MOWING_START-0123456789abcdef.wav"));
  std::ifstream kept(dir.path + "/sounds.json.bad");
  EXPECT_EQ(std::string(std::istreambuf_iterator<char>(kept), {}), store);
}

// A later version wrote a tone and a situation this one does not know.
TEST(SoundService, WhatIsNotKnownInTheStoreIsLeftOutAlone) {
  TempDir dir;
  FakeSink sink;
  SoundConfig config{dir.path, 1.0, 60, 10.0};
  config.ask_speaker = true;
  const std::string sha(64, 'a');
  const std::string file = R"({"source":"upload","size":3,"seconds":1.0,"sha256":")" + sha + R"("})";
  const std::string store = R"({"schema":1,"volume":35,"talk":20,"speaker":"present","siren_tone":"NEW_TONE",)"
                            R"("situations":{},"uploads":{"MOWING_START":)" + file +
                            R"(,"NEW_SITUATION":)" + file + "}}";
  fs::create_directories(dir.path + "/upload");
  const std::string known = dir.path + "/upload/MOWING_START-" + sha.substr(0, 16) + ".wav";
  const std::string unknown = dir.path + "/upload/NEW_SITUATION-" + sha.substr(0, 16) + ".wav";
  for (const auto& wav : {known, unknown}) std::ofstream(wav) << "wav";
  std::ofstream(dir.path + "/sounds.json") << store;
  for (int start = 0; start < 3; ++start) {
    SoundService service(config, &sink);
    const std::string problem = service.Load();
    EXPECT_EQ(problem.empty(), start > 0) << problem;
    EXPECT_EQ(service.volume(), 35);
    EXPECT_TRUE(service.HostSounds());
    EXPECT_EQ(service.SetFiles({}), "");
    EXPECT_TRUE(fs::exists(known)) << start;
    EXPECT_TRUE(fs::exists(unknown)) << start;
  }
  std::ifstream kept(dir.path + "/sounds.json.bad");
  EXPECT_EQ(std::string(std::istreambuf_iterator<char>(kept), {}), store);
  // What came after it and is not named goes as before.
  const std::string later = dir.path + "/upload/MOWING_START-0123456789abcdef.wav";
  std::ofstream(later) << "wav";
  fs::last_write_time(later, fs::file_time_type::clock::now() + std::chrono::hours(1));
  SoundService service(config, &sink);
  EXPECT_EQ(service.Load(), "");
  EXPECT_FALSE(fs::exists(later));
}

namespace {

// A vendor folder with <code>.mp3 files; the fake converter writes a WAV of seconds[mp3 content].
struct ImportFixture {
  ImportFixture() {
    fs::create_directories(vendor + "/upgrade/v1.3.9/sound_files");
    fs::create_directories(vendor + "/upgrade/v1.3.32/sound_files");
    fs::create_directories(store);
  }
  void Mp3(const std::string& folder, const std::string& code, const std::string& content) {
    std::ofstream(vendor + "/upgrade/" + folder + "/sound_files/" + code + ".mp3") << content;
  }
  Convert Converter() {
    return [this](const std::string& mp3, const std::string& wav, std::string* error) {
      ++conversions;
      const std::string content = ReadAll(mp3);
      if (content == "broken") {
        *error = "no MP3 frames";
        return Converted::kNotMp3;
      }
      const double seconds = content == "long" ? 31 : content == "short" ? 0.1 : 1;
      std::ofstream(wav, std::ios::binary) << EncodeWav({8000, std::vector<int16_t>(seconds * 8000, 1)});
      return Converted::kOk;
    };
  }
  std::vector<std::string> Dirs() { return VendorDirs({vendor + "/upgrade/*/sound_files", vendor + "/none"}); }
  TempDir dir;
  std::string vendor = dir.path + "/vendor";
  std::string store = dir.path + "/sounds";
  int conversions = 0;
  std::vector<std::string> notes;
};

}  // namespace

TEST(ImportVendor, TheNewestVersionComesFirst) {
  ImportFixture f;
  EXPECT_EQ(f.Dirs(), (std::vector<std::string>{f.vendor + "/upgrade/v1.3.32/sound_files",
                                                 f.vendor + "/upgrade/v1.3.9/sound_files"}));
}

TEST(ImportVendor, ConvertsWhatIsMissingAndKeepsWhatIsThere) {
  ImportFixture f;
  f.Mp3("v1.3.9", "900001", "old");
  f.Mp3("v1.3.32", "900001", "new");
  f.Mp3("v1.3.9", "900102", "only old");
  f.Mp3("v1.3.32", "900010", "broken");
  f.Mp3("v1.3.32", "900017", "long");
  f.Mp3("v1.3.32", "900018", "short");
  const std::map<std::string, std::string> codes = {
      {"MOWING_START", "900001"},   {"MOWING_COMPLETE", "900102"}, {"MOWING_PAUSED", "900010"},
      {"EMERGENCY", "900017"},      {"LIFT_TRIGGERED", "900018"},  {"DOCKING_FAILED", "900025"},
      {"NOT_A_SITUATION", "900003"}};
  auto files = ImportVendor(f.store, {}, codes, f.Dirs(), f.Converter(), &f.notes);
  ASSERT_EQ(files.size(), 2u);
  EXPECT_EQ(files["MOWING_START"].code, "900001");
  EXPECT_EQ(files["MOWING_START"].size, 3);
  EXPECT_EQ(ReadAll(f.store + "/MOWING_START.mp3"), "new");
  EXPECT_EQ(files["MOWING_START"].sha256, "11507a0e2f5e69d5dfa40a62a1bd7b6ee57e6bcd85c67c9b8431b36fff21c437");
  EXPECT_DOUBLE_EQ(files["MOWING_START"].seconds, 1.0);
  EXPECT_EQ(files["MOWING_COMPLETE"].source, "vendor");
  EXPECT_EQ(f.notes.size(), 5u);
  EXPECT_EQ(f.conversions, 5);
  for (const char* gone : {"MOWING_PAUSED", "EMERGENCY", "LIFT_TRIGGERED"}) {
    EXPECT_FALSE(fs::exists(f.store + "/" + gone + ".mp3")) << gone;
    EXPECT_FALSE(fs::exists(f.store + "/" + gone + ".wav")) << gone;
    EXPECT_FALSE(fs::exists(f.store + "/" + gone + ".wav.new")) << gone;
  }

  // Again: nothing to convert; a new code for one situation, a situation left out goes, uploads are not touched.
  fs::create_directories(f.store + "/upload");
  std::ofstream(f.store + "/upload/MOWING_COMPLETE-0000000000000000.wav") << "x";
  f.conversions = 0;
  files = ImportVendor(f.store, files, {{"MOWING_START", "900102"}}, f.Dirs(), f.Converter(), &f.notes);
  EXPECT_EQ(f.conversions, 1);
  EXPECT_EQ(files["MOWING_START"].code, "900102");
  EXPECT_FALSE(files.count("MOWING_COMPLETE"));
  EXPECT_FALSE(fs::exists(f.store + "/MOWING_COMPLETE.wav"));
  EXPECT_TRUE(fs::exists(f.store + "/upload/MOWING_COMPLETE-0000000000000000.wav"));
}

// A WAV left empty by a power loss is converted again, not kept for good.
TEST(ImportVendor, AnEmptyWavIsConvertedAgain) {
  ImportFixture f;
  f.Mp3("v1.3.32", "900001", "new");
  const std::map<std::string, std::string> codes = {{"MOWING_START", "900001"}};
  auto files = ImportVendor(f.store, {}, codes, f.Dirs(), f.Converter(), &f.notes);
  ASSERT_EQ(files.size(), 1u);
  std::ofstream(f.store + "/MOWING_START.wav", std::ios::trunc).close();
  f.conversions = 0;
  files = ImportVendor(f.store, files, codes, f.Dirs(), f.Converter(), &f.notes);
  EXPECT_EQ(f.conversions, 1);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_GT(fs::file_size(f.store + "/MOWING_START.wav"), 44u);
}

namespace {

std::string Base64(const std::string& bytes) {
  static const char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  size_t i = 0;
  for (; i + 2 < bytes.size(); i += 3) {
    const uint32_t n = (static_cast<uint8_t>(bytes[i]) << 16) | (static_cast<uint8_t>(bytes[i + 1]) << 8) |
                       static_cast<uint8_t>(bytes[i + 2]);
    for (const int shift : {18, 12, 6, 0}) out.push_back(kAlphabet[(n >> shift) & 63]);
  }
  if (i + 1 == bytes.size()) {
    const uint32_t n = static_cast<uint8_t>(bytes[i]) << 16;
    out += std::string{kAlphabet[(n >> 18) & 63], kAlphabet[(n >> 12) & 63]} + "==";
  } else if (i + 2 == bytes.size()) {
    const uint32_t n = (static_cast<uint8_t>(bytes[i]) << 16) | (static_cast<uint8_t>(bytes[i + 1]) << 8);
    out += std::string{kAlphabet[(n >> 18) & 63], kAlphabet[(n >> 12) & 63], kAlphabet[(n >> 6) & 63]} + "=";
  }
  return out;
}

// "sound:<seconds>" and any filler: an MP3 to the fake converter; "noise", "long" and "fail" are not.
std::string Sound(double seconds, size_t size = 100) {
  std::string file = "sound:" + std::to_string(seconds) + ";";
  file.resize(std::max(size, file.size()), 'x');
  return file;
}

std::string Sha(const std::string& bytes) {
  return mowbite_map::Sha256Hex(bytes);
}

struct UploadFixture : Fixture {
  UploadFixture() {
    config.reserve_bytes = 1000;
    config.free_bytes = [this](const std::string&) { return free; };
    service = std::make_unique<SoundService>(config, &sink);
    service->SetFiles({{"MOWING_START", Vendor("900001")}});
    std::ofstream(dir.path + "/MOWING_START.wav") << "vendor";
    service->OnRobotState("IDLE", false, 0, false, 0.5, 0);
    service->OnDriverEmergency(false, 0, 0);
  }
  std::optional<RpcOutcome> Part(const std::string& situation, int part, int parts, const std::string& bytes,
                                 const std::string& sha256, double now = 0) {
    return service->Call("sound.upload",
                         {{"situation", situation},
                          {"part", part},
                          {"parts", parts},
                          {"data", Base64(bytes)},
                          {"sha256", sha256}},
                         now);
  }
  // All parts of file, then the answer to the last one; the first refusal of a part instead.
  RpcOutcome Upload(const std::string& situation, const std::string& file, const std::string& sha256 = "") {
    const size_t size = static_cast<size_t>(kMaxPartBytes);
    const int parts = static_cast<int>(std::max<size_t>(1, (file.size() + size - 1) / size));
    const std::string sha = sha256.empty() ? Sha(file) : sha256;
    for (int part = 0; part < parts; ++part) {
      const auto outcome = Part(situation, part, parts, file.substr(part * size, size), sha);
      if (!outcome->ok) return *outcome;
      if (auto job = service->TakeUploadJob()) return Finish(*job);
      EXPECT_EQ(outcome->result, (Json{{"received", part}}));
    }
    ADD_FAILURE() << "the last part brought no job";
    return {};
  }
  RpcOutcome Finish(const UploadJob& job) { return service->CompleteUpload(FinishUpload(job, Converter())); }
  Convert Converter() {
    return [this](const std::string& mp3, const std::string& wav, std::string* error) {
      ++conversions;
      const std::string content = ReadAll(mp3);
      if (content.rfind("noise", 0) == 0) return Converted::kNotMp3;
      if (content.rfind("long", 0) == 0) return Converted::kTooLong;
      if (content.rfind("fail", 0) == 0) {
        *error = "it broke";
        return Converted::kFailed;
      }
      // As the converter: longer than kMaxSeconds is refused.
      const double seconds = std::stod(content.substr(6));
      if (seconds > kMaxSeconds) return Converted::kTooLong;
      std::ofstream(wav, std::ios::binary) << EncodeWav({8000, std::vector<int16_t>(seconds * 8000, 1)});
      return Converted::kOk;
    };
  }
  Json List(const std::string& situation) {
    const auto list = service->Call("sound.list", Json::object(), 0);
    for (const auto& row : list->result["situations"]) {
      if (row["name"] == situation) return row["file"];
    }
    return "missing";
  }
  std::string UploadFile(const std::string& situation, const std::string& file, const char* extension) {
    return UploadPath(dir.path + "/upload", situation, Sha(file), extension);
  }
  // Files in the upload folder.
  size_t Uploaded() {
    size_t count = 0;
    std::error_code error;
    for (auto it = fs::directory_iterator(dir.path + "/upload", error); it != fs::directory_iterator(); ++it) ++count;
    return count;
  }
  int64_t free = int64_t{1} << 40;
  int conversions = 0;
};

}  // namespace

TEST(SoundUpload, PlaysInsteadOfTheVendorsSoundUntilDeleted) {
  UploadFixture f;
  const std::string file = Sound(2, 1200 * 1024);
  const auto first = f.Part("MOWING_START", 0, 3, file.substr(0, kMaxPartBytes), Sha(file));
  ASSERT_TRUE(first && first->ok);
  // Nothing changes before the last part is checked.
  EXPECT_EQ(f.List("MOWING_START")["source"], "vendor");
  ASSERT_TRUE(f.Part("MOWING_START", 1, 3, file.substr(kMaxPartBytes, kMaxPartBytes), Sha(file))->ok);
  const auto last = f.Part("MOWING_START", 2, 3, file.substr(2 * kMaxPartBytes), Sha(file));
  const auto job = f.service->TakeUploadJob();
  ASSERT_TRUE(last && last->ok && job);
  EXPECT_EQ(f.List("MOWING_START")["source"], "vendor");
  const auto done = f.Finish(*job);
  ASSERT_TRUE(done.ok) << done.message;
  EXPECT_EQ(done.result, (Json{{"situation", "MOWING_START"}, {"source", "upload"}, {"duration_s", 2.0},
                               {"sha256", Sha(file)}}));
  EXPECT_EQ(f.List("MOWING_START"),
            (Json{{"source", "upload"}, {"size", file.size()}, {"sha256", Sha(file)}, {"seconds", 2.0}}));
  EXPECT_EQ(ReadAll(f.UploadFile("MOWING_START", file, ".mp3")), file);
  EXPECT_EQ(f.Uploaded(), 2u);

  ASSERT_TRUE(f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0)->ok);
  EXPECT_EQ(f.sink.cues.back().path, f.UploadFile("MOWING_START", file, ".wav"));
  f.service->OnEvent(f.Event("STATE", {{"state", "MOWING"}}), 1);
  EXPECT_EQ(f.sink.cues.back().path, f.UploadFile("MOWING_START", file, ".wav"));

  // Kept over a restart; what sounds.json does not name goes.
  std::ofstream(f.dir.path + "/upload/MOWING_START-0123456789abcdef.mp3.new") << "half";
  std::ofstream(f.dir.path + "/upload/MOWING_START-ffffffffffffffff.wav") << "old";
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_EQ(again.uploads().at("MOWING_START").sha256, Sha(file));
  EXPECT_EQ(again.files().count("MOWING_START"), 1u);
  EXPECT_EQ(f.Uploaded(), 2u);

  const auto deleted = f.service->Call("sound.delete", {{"situation", "MOWING_START"}}, 0);
  ASSERT_TRUE(deleted && deleted->ok);
  const Json vendor = {{"source", "vendor"}, {"size", 1000}, {"sha256", kSha}, {"seconds", 1.5}};
  EXPECT_EQ(deleted->result, (Json{{"situation", "MOWING_START"}, {"source", "vendor"}, {"file", vendor}}));
  EXPECT_EQ(f.Uploaded(), 0u);
  f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0);
  EXPECT_EQ(f.sink.cues.back().path, f.dir.path + "/MOWING_START.wav");
  // Nothing to delete is no error.
  EXPECT_EQ(f.service->Call("sound.delete", {{"situation", "MOWING_START"}}, 0)->result, deleted->result);
}

TEST(SoundUpload, WithoutAVendorsSoundDeleteLeavesNone) {
  UploadFixture f;
  ASSERT_TRUE(f.Upload("RAIN_DETECTED", Sound(1)).ok);
  EXPECT_EQ(f.List("RAIN_DETECTED")["source"], "upload");
  const auto deleted = f.service->Call("sound.delete", {{"situation", "RAIN_DETECTED"}}, 0);
  ASSERT_TRUE(deleted && deleted->ok);
  EXPECT_EQ(deleted->result, (Json{{"situation", "RAIN_DETECTED"}, {"source", nullptr}, {"file", nullptr}}));
  EXPECT_EQ(f.service->Call("sound.play", {{"situation", "RAIN_DETECTED"}}, 0)->data["reason"], "NO_FILE");
}

TEST(SoundUpload, TheSoundOfTheOsPlaysWhereTheVendorHasNoneAndComesBackAfterAnUpload) {
  UploadFixture f;
  EXPECT_EQ(f.List("BACKWARDS_START"), Json());
  ASSERT_EQ(f.service->MakeOsSounds(), "");
  const Json os = f.List("BACKWARDS_START");
  EXPECT_EQ(os["source"], "os");
  const std::string wav = ReadAll(f.dir.path + "/os/BACKWARDS_START.wav");
  EXPECT_EQ(os["sha256"], Sha(wav));
  EXPECT_EQ(os["size"], wav.size());
  EXPECT_LT(os["seconds"].get<double>(), 0.5);
  // Only for situations without a sound of the vendor; none goes to sounds.json.
  EXPECT_EQ(f.List("MOWING_START")["source"], "vendor");
  EXPECT_EQ(f.List("RAIN_DETECTED"), Json());
  EXPECT_EQ(ReadAll(f.dir.path + "/sounds.json").find("\"os\""), std::string::npos);
  // Played for its event and by sound.play, from the folder of the OS.
  f.service->OnEvent(f.Event("BACKWARDS_START", {{"seconds", 2}}), 1);
  ASSERT_EQ(f.sink.cues.back().situation, "BACKWARDS_START");
  EXPECT_EQ(f.sink.cues.back().path, f.dir.path + "/os/BACKWARDS_START.wav");
  EXPECT_EQ(f.sink.cues.back().sha256, Sha(wav));
  EXPECT_FALSE(f.sink.cues.back().alarm);
  ASSERT_TRUE(f.service->Call("sound.play", {{"situation", "BACKWARDS_START"}}, 0)->ok);
  EXPECT_EQ(f.service->ActiveWavs().at(Sha(wav)), f.dir.path + "/os/BACKWARDS_START.wav");
  // An upload plays instead; deleting it brings the sound of the OS back.
  const std::string file = Sound(1);
  ASSERT_TRUE(f.Upload("BACKWARDS_START", file).ok);
  EXPECT_EQ(f.List("BACKWARDS_START")["source"], "upload");
  f.service->OnEvent(f.Event("BACKWARDS_START"), 20);
  EXPECT_EQ(f.sink.cues.back().path, f.UploadFile("BACKWARDS_START", file, ".wav"));
  const auto deleted = f.service->Call("sound.delete", {{"situation", "BACKWARDS_START"}}, 0);
  ASSERT_TRUE(deleted && deleted->ok);
  EXPECT_EQ(deleted->result, (Json{{"situation", "BACKWARDS_START"}, {"source", "os"}, {"file", os}}));
  f.service->OnEvent(f.Event("BACKWARDS_START"), 40);
  EXPECT_EQ(f.sink.cues.back().path, f.dir.path + "/os/BACKWARDS_START.wav");
  // Made again at every start, the same file.
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  EXPECT_EQ(again.MakeOsSounds(), "");
  EXPECT_EQ(ReadAll(f.dir.path + "/os/BACKWARDS_START.wav"), wav);
}

TEST(SoundUpload, TheUserChoosesTheToneOfTheSiren) {
  UploadFixture f;
  ASSERT_EQ(f.service->MakeOsSounds(), "");
  const auto tone = [](SoundService& service) { return service.Call("sound.list", {}, 0)->result["siren_tone"]; };
  EXPECT_EQ(tone(*f.service), "siren");
  const Json before = f.List("SIREN");
  const auto answer = f.service->Call("sound.siren_tone", {{"tone", "horn"}}, 0);
  ASSERT_TRUE(answer && answer->ok);
  EXPECT_EQ(answer->result["siren_tone"], "horn");
  const Json after = f.List("SIREN");
  EXPECT_NE(after["sha256"], before["sha256"]);
  EXPECT_DOUBLE_EQ(after["seconds"].get<double>(), answer->result["seconds"].get<double>());
  // The same after a restart; another name changes nothing, nor does one while an update holds the mower.
  SoundService again(f.config, &f.sink);
  EXPECT_EQ(again.Load(), "");
  ASSERT_EQ(again.MakeOsSounds(), "");
  EXPECT_EQ(tone(again), "horn");
  EXPECT_EQ(again.Call("sound.siren_tone", {{"tone", "loud"}}, 0)->code, mowbite_bridge::kInvalidParams);
  again.SetHold(1);
  EXPECT_FALSE(again.Call("sound.siren_tone", {{"tone", "beeps"}}, 0)->ok);
  EXPECT_EQ(tone(again), "horn");
  // An own sound goes before it until it is deleted.
  ASSERT_TRUE(f.Upload("SIREN", Sound(2)).ok);
  EXPECT_EQ(f.List("SIREN")["source"], "upload");
  ASSERT_TRUE(f.service->Call("sound.delete", {{"situation", "SIREN"}}, 0)->ok);
  EXPECT_EQ(f.List("SIREN")["sha256"], after["sha256"]);
}

// No mower drives off by itself in silence, also one of a board without sounds of its maker or a failed import.
TEST(SoundUpload, AStartByItselfIsHeardWithoutASoundOfTheVendor) {
  for (const bool os_sounds : {true, false}) {
    UploadFixture f;
    f.config.os_sounds = os_sounds;
    SoundService service(f.config, &f.sink);
    ASSERT_EQ(service.MakeOsSounds(), "");
    double now = 1;
    for (const char* type : {"SCHEDULE_START", "CONTINUE_START", "REMOTE_START", "DRIVE_ON_START", "HOME_START"}) {
      const size_t before = f.sink.cues.size();
      service.OnEvent(f.Event(type, {{"seconds", 10}}), now++);
      ASSERT_EQ(f.sink.cues.size(), before + 1) << type;
      EXPECT_EQ(f.sink.cues.back().situation, "SCHEDULE_START") << type;
      EXPECT_EQ(f.sink.cues.back().path, f.dir.path + "/os/SCHEDULE_START.wav") << type;
    }
    EXPECT_EQ(service.ActiveWavs().size(), os_sounds ? 3u : 1u);
  }
}

TEST(SoundUpload, AMowerThatNeverMeetsTheSituationsHasNoSoundOfTheOs) {
  UploadFixture f;
  f.config.os_sounds = false;
  SoundService service(f.config, &f.sink);
  EXPECT_EQ(service.Call("sound.list", {}, 0)->result["siren_tone"], Json());
  EXPECT_EQ(service.Call("sound.siren_tone", {{"tone", "horn"}}, 0)->data["reason"], "NO_FILE");
  EXPECT_EQ(service.MakeOsSounds(), "");
  EXPECT_FALSE(fs::exists(f.dir.path + "/os/BACKWARDS_START.wav"));
  EXPECT_EQ(service.Call("sound.play", {{"situation", "BACKWARDS_START"}}, 0)->data["reason"], "NO_FILE");
}

TEST(SoundUpload, WithoutRoomForTheSoundOfTheOsTheSituationHasNone) {
  UploadFixture f;
  // A file where the folder of the OS would be.
  std::ofstream(f.dir.path + "/os") << "in the way";
  EXPECT_NE(f.service->MakeOsSounds(), "");
  EXPECT_EQ(f.List("BACKWARDS_START"), Json());
  EXPECT_EQ(f.service->Call("sound.play", {{"situation", "BACKWARDS_START"}}, 0)->data["reason"], "NO_FILE");
}

TEST(SoundUpload, ARefusedFileLeavesTheSoundBeforeAlone) {
  UploadFixture f;
  const std::string good = Sound(3);
  ASSERT_TRUE(f.Upload("MOWING_START", good).ok);
  const auto expect_refused = [&](const RpcOutcome& outcome, const char* reason) {
    EXPECT_FALSE(outcome.ok) << reason;
    EXPECT_EQ(outcome.code, mowbite_bridge::kInvalidRequest) << reason;
    EXPECT_EQ(outcome.data["event"], "SOUND_REFUSED") << reason;
    EXPECT_EQ(outcome.data["reason"], reason);
    EXPECT_EQ(f.List("MOWING_START")["sha256"], Sha(good)) << reason;
    EXPECT_EQ(f.Uploaded(), 2u) << reason;
  };
  expect_refused(f.Upload("MOWING_START", "noise"), "NOT_MP3");
  const auto long_one = f.Upload("MOWING_START", "long");
  expect_refused(long_one, "TOO_LONG");
  EXPECT_EQ(long_one.data["limit"], kMaxSeconds);
  expect_refused(f.Upload("MOWING_START", Sound(31)), "TOO_LONG");
  expect_refused(f.Upload("MOWING_START", Sound(1), Sha("another file")), "CHECKSUM");
  const auto failed = f.Upload("MOWING_START", "fail");
  EXPECT_EQ(failed.code, mowbite_bridge::kInternalError);
  EXPECT_NE(failed.message.find("it broke"), std::string::npos) << failed.message;
  EXPECT_EQ(f.Uploaded(), 2u);
  // After each one the next upload starts.
  ASSERT_TRUE(f.Upload("MOWING_START", Sound(4)).ok);
  EXPECT_EQ(f.List("MOWING_START")["seconds"], 4.0);
  EXPECT_EQ(f.Uploaded(), 2u);
}

TEST(SoundUpload, PartsComeInOrderAndOneUploadAtATime) {
  UploadFixture f;
  const std::string file = Sound(1, 1100 * 1024);
  const std::string sha = Sha(file);
  const auto piece = [&](int part) { return file.substr(part * kMaxPartBytes, kMaxPartBytes); };
  const auto reason = [](const std::optional<RpcOutcome>& outcome) {
    return outcome->data.is_object() ? outcome->data.value("reason", "") : "";
  };

  EXPECT_EQ(reason(f.Part("MOWING_START", 1, 3, piece(1), sha)), "PART_ORDER");
  ASSERT_TRUE(f.Part("MOWING_START", 0, 3, piece(0), sha)->ok);
  const auto skipped = f.Part("MOWING_START", 2, 3, piece(2), sha);
  EXPECT_EQ(reason(skipped), "PART_ORDER");
  EXPECT_EQ(skipped->data["expected"], 1);
  EXPECT_EQ(reason(f.Part("MOWING_START", 1, 4, piece(1), sha)), "PART_ORDER");
  EXPECT_EQ(reason(f.Part("MOWING_START", 0, 3, piece(0), sha)).size(), 0u);

  // Another situation or another file waits.
  EXPECT_EQ(reason(f.Part("RAIN_DETECTED", 0, 1, Sound(1), Sha(Sound(1)))), "BUSY");
  EXPECT_EQ(reason(f.Part("MOWING_START", 0, 1, Sound(1), Sha(Sound(1)))), "BUSY");
  EXPECT_FALSE(f.Part("RAIN_DETECTED", 0, 1, Sound(1), Sha(Sound(1)))->data.contains("state"));

  ASSERT_TRUE(f.Part("MOWING_START", 1, 3, piece(1), sha)->ok);
  ASSERT_TRUE(f.Part("MOWING_START", 2, 3, piece(2), sha)->ok);
  const auto job = f.service->TakeUploadJob();
  ASSERT_TRUE(job);
  // Being checked: every upload waits, and so does deleting this situation.
  EXPECT_EQ(reason(f.Part("MOWING_START", 0, 3, piece(0), sha)), "BUSY");
  EXPECT_EQ(reason(f.service->Call("sound.delete", {{"situation", "MOWING_START"}}, 0)), "BUSY");
  EXPECT_TRUE(f.service->Call("sound.delete", {{"situation", "RAIN_DETECTED"}}, 0)->ok);
  ASSERT_TRUE(f.Finish(*job).ok);
  EXPECT_EQ(ReadAll(f.UploadFile("MOWING_START", file, ".mp3")), file);
  EXPECT_TRUE(f.Upload("RAIN_DETECTED", Sound(1)).ok);
}

TEST(SoundUpload, AnUnfinishedUploadIsDropped60sAfterItsLastPart) {
  UploadFixture f;
  const std::string file = Sound(1, 1100 * 1024);
  ASSERT_TRUE(f.Part("MOWING_START", 0, 3, file.substr(0, kMaxPartBytes), Sha(file), 0)->ok);
  ASSERT_TRUE(f.Part("MOWING_START", 1, 3, file.substr(kMaxPartBytes, kMaxPartBytes), Sha(file), 50)->ok);
  EXPECT_EQ(f.Part("RAIN_DETECTED", 0, 1, Sound(1), Sha(Sound(1)), 50 + kUploadExpiry)->data["reason"], "BUSY");
  ASSERT_TRUE(f.Part("RAIN_DETECTED", 0, 1, Sound(1), Sha(Sound(1)), 50.1 + kUploadExpiry)->ok);
  const auto rain = f.service->TakeUploadJob();
  ASSERT_TRUE(rain);
  ASSERT_TRUE(f.Finish(*rain).ok);
  const auto late = f.Part("MOWING_START", 2, 3, file.substr(2 * kMaxPartBytes), Sha(file), 120);
  EXPECT_EQ(late->data["reason"], "PART_ORDER");
  EXPECT_EQ(late->data["expected"], 0);
}

TEST(SoundUpload, SizeAndSpaceHaveLimits) {
  UploadFixture f;
  const std::string sha = Sha(Sound(1));
  const auto too_many = f.Part("MOWING_START", 0, 5, Sound(1), sha);
  EXPECT_EQ(too_many->data["reason"], "TOO_LARGE");
  EXPECT_EQ(too_many->data["limit"], 2 << 20);
  const auto too_big = f.Part("MOWING_START", 0, 2, Sound(1, kMaxPartBytes + 1), sha);
  EXPECT_EQ(too_big->data["reason"], "TOO_LARGE");
  EXPECT_EQ(too_big->data["limit"], kMaxPartBytes);

  // The journal's reserve stays free; a refused upload is dropped.
  f.free = f.config.reserve_bytes + 50;
  const auto no_room = f.Part("MOWING_START", 0, 2, Sound(1), sha);
  EXPECT_EQ(no_room->data["reason"], "NO_SPACE");
  EXPECT_EQ(no_room->data["severity"], "warning");
  EXPECT_EQ(f.Part("MOWING_START", 1, 2, Sound(1), sha)->data["reason"], "PART_ORDER");
  f.free = int64_t{1} << 40;
  // All sounds together at most kMaxStoreBytes (a sparse file takes no disk).
  fs::resize_file(f.dir.path + "/MOWING_START.wav", kMaxStoreBytes - 50);
  EXPECT_EQ(f.Upload("RAIN_DETECTED", Sound(1)).data["reason"], "NO_SPACE");
  fs::resize_file(f.dir.path + "/MOWING_START.wav", kMaxStoreBytes - 1000);
  EXPECT_EQ(f.Upload("RAIN_DETECTED", Sound(1)).data["reason"], "NO_SPACE");
  EXPECT_EQ(f.Uploaded(), 0u);
}

TEST(SoundUpload, AHoldRefusesUploadAndDeleteAnEmergencyDoesNot) {
  UploadFixture f;
  f.service->OnDriverEmergency(true, 1, 1);
  ASSERT_TRUE(f.Upload("MOWING_START", Sound(1)).ok);
  EXPECT_EQ(f.service->Call("sound.play", {{"situation", "MOWING_START"}}, 0)->data["reason"], "EMERGENCY");
  f.service->SetHold(1800000000);
  for (const auto& outcome : {f.Part("MOWING_START", 0, 1, Sound(2), Sha(Sound(2))),
                              f.service->Call("sound.delete", {{"situation", "MOWING_START"}}, 0)}) {
    EXPECT_EQ(outcome->code, mowbite_bridge::kHold);
    EXPECT_EQ(outcome->data, (Json{{"reason", "HOLD"}, {"until", 1800000000}}));
  }
  EXPECT_EQ(f.List("MOWING_START")["seconds"], 1.0);
}

TEST(SoundUpload, InvalidParamsAreRefusedWithInvalidParams) {
  UploadFixture f;
  const Json good = {{"situation", "MOWING_START"}, {"part", 0}, {"parts", 1}, {"data", "AAAA"}, {"sha256", kSha}};
  ASSERT_TRUE(f.service->Call("sound.upload", good, 0)->ok);
  const auto taken = f.service->TakeUploadJob();
  ASSERT_TRUE(taken);
  f.Finish(*taken);
  const auto with = [&](const char* key, Json value) {
    Json params = good;
    if (value.is_null()) {
      params.erase(key);
    } else {
      params[key] = value;
    }
    return params;
  };
  for (const Json& bad : {with("situation", "NOPE"), with("situation", nullptr), with("part", -1), with("part", 1),
                          with("part", 0.5), with("parts", 0), with("data", "AAA"), with("data", "A=AA"),
                          with("data", "AA=A"), with("data", "AA*A"), with("data", 5),
                          with("sha256", std::string(kSha).replace(0, 1, "A")), with("sha256", "00"), Json("x")}) {
    EXPECT_EQ(f.service->Call("sound.upload", bad, 0)->code, mowbite_bridge::kInvalidParams) << bad;
  }
  EXPECT_EQ(f.service->Call("sound.delete", {{"situation", "NOPE"}}, 0)->code, mowbite_bridge::kInvalidParams);
  EXPECT_EQ(f.service->Call("sound.delete", Json::object(), 0)->code, mowbite_bridge::kInvalidParams);
}

TEST(SoundUpload, EveryReasonIsInTheCatalogWithTexts) {
  for (const char* code : {"NOT_MP3", "TOO_LARGE", "TOO_LONG", "CHECKSUM", "PART_ORDER", "BUSY", "NO_SPACE",
                           "NO_SPEAKER", "NOT_READY"}) {
    const auto* group = mowbite_api::FindReasonGroup("SOUND_REFUSED");
    ASSERT_NE(group, nullptr);
    const auto reason = std::find_if(group->reasons.begin(), group->reasons.end(),
                                     [&](const auto& entry) { return entry.code == code; });
    ASSERT_NE(reason, group->reasons.end()) << code;
    EXPECT_EQ(reason->texts.count("de") + reason->texts.count("en"), 2u) << code;
  }
}

TEST(SoundService, TheToneOfDockingPlaysOnlyOutsideOfTheQuietTimeWithASpeaker) {
  Fixture f(60);
  EXPECT_TRUE(f.service->DockingTonePlays());
  ASSERT_TRUE(f.service->Call("sound.set_quiet", Json{{"quiet", kNightQuieter}}, 0)->ok);
  f.service->SetQuietFacts(SafeClock(), kNight);
  EXPECT_FALSE(f.service->DockingTonePlays());
  f.service->SetQuietFacts(SafeClock(), 12 * 3600);
  EXPECT_TRUE(f.service->DockingTonePlays());
  f.service->OnDriverEmergency(true, 1, 1);
  EXPECT_FALSE(f.service->DockingTonePlays());
  f.service->OnDriverEmergency(false, 0, 2);
  // A device that does not answer or lacks the file plays nothing.
  f.sink.ready = false;
  EXPECT_FALSE(f.service->DockingTonePlays());
  f.sink.ready = true;
  // Nor does a card that did not take the last sound.
  f.sink.failed = true;
  EXPECT_FALSE(f.service->DockingTonePlays());
  f.sink.failed = false;
  EXPECT_TRUE(f.service->DockingTonePlays());
  ASSERT_TRUE(f.service->Call("sound.volume", {{"volume", 0}}, 3)->ok);
  EXPECT_FALSE(f.service->DockingTonePlays());
  // A speaker asked for plays nothing until the owner confirms it.
  Fixture asked(60, true);
  EXPECT_FALSE(asked.service->DockingTonePlays());
  ASSERT_TRUE(asked.service->Call("sound.speaker", {{"present", true}}, 1)->ok);
  EXPECT_TRUE(asked.service->DockingTonePlays());
}
