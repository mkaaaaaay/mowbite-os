#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <fstream>
#include <map>
#include <memory>
#include <thread>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/event_builder.h"
#include "mowbite_sound/talk.h"
#include "temp_dir.h"

using namespace mowbite_sound;

namespace {

struct QuietSink : Sink {
  void Play(const Cue&) override {}
  void Stop() override {}
  bool Ready(const Cue&) const override { return ready; }
  bool ready = true;
};

// What the talk did through its port.
struct Port {
  std::vector<bool> seats;
  bool seat_there = true;
  struct Begun {
    std::string source, key;
    double gain = 0, max_s = 0;
    uint64_t id = 0;
  };
  std::vector<Begun> begun;
  bool begin_works = true;
  // Whether the last seat was asked for through the encrypted door.
  bool seat_tls = false;
  int ended = 0;
  std::optional<bool> exited;
  std::map<std::string, RpcOutcome> answers;
  std::vector<Json> events;
  std::vector<Json> status;

  TalkPort Make() {
    TalkPort port;
    port.seat = [this](bool open, bool tls) {
      seats.push_back(open);
      seat_tls = tls;
      return seat_there;
    };
    port.begin = [this](const std::string& source, const std::string& key, double gain, double max_s, uint64_t id,
                        std::string* error) {
      begun.push_back({source, key, gain, max_s, id});
      if (!begin_works) *error = "no program";
      return begin_works;
    };
    port.end = [this] { ++ended; };
    port.exited_well = [this] { return exited; };
    port.answer = [this](const std::string& id, const RpcOutcome& outcome) { answers[id] = outcome; };
    port.event = [this](const std::string& type, const Json& details) {
      const Json event = mowbite_bridge::BuildEvent(type, details, 1700000000.0);
      for (const auto& problem : mowbite_api::CheckEvent(type, event)) ADD_FAILURE() << problem;
      events.push_back(event);
    };
    port.status = [this](const Json& value) { status.push_back(value); };
    port.log = [](const std::string&) {};
    return port;
  }
  std::string LastEnd() const {
    return events.empty() || events.back()["type"] != "TALK_ENDED" ? "" : events.back()["reason"].get<std::string>();
  }
};

constexpr char kAccount[] = "d-abcdefghij";

TalkSeatAnswer Seat(uint64_t number = 1) {
  return {"", "", "http://192.0.2.5:8889/talk/whip?t=ab", 1700000010, "rtsp://127.0.0.1:8554/talk", "k1", number};
}

class TalkTest : public ::testing::Test {
 protected:
  TalkTest() {
    config_.dir = dir_.path;
    config_.max_volume = 0.8;
    config_.volume = 50;
    sound_ = std::make_unique<SoundService>(config_, &sink_);
    sound_->OnRobotState("IDLE", false, 0, false, 0.5, 0);
    sound_->OnDriverEmergency(false, 0, 0);
    talk_ = std::make_unique<TalkControl>(*sound_, 0.1, port_.Make());
    talk_->OnAccess({true, true, {}}, now_);
  }

  // The refusal of a call with this reason, as the catalog has it.
  void ExpectRefused(const std::string& id, const std::string& reason) {
    ASSERT_TRUE(port_.answers.count(id)) << id;
    const RpcOutcome& outcome = port_.answers.at(id);
    EXPECT_FALSE(outcome.ok) << id;
    EXPECT_EQ(outcome.data.value("event", ""), "TALK_REFUSED");
    EXPECT_EQ(outcome.data.value("reason", ""), reason) << outcome.message;
    const mowbite_api::EventEntry* group = mowbite_api::FindReasonGroup("TALK_REFUSED");
    ASSERT_NE(group, nullptr);
    bool known = false;
    for (const auto& entry : group->reasons) known = known || entry.code == reason;
    EXPECT_TRUE(known) << reason;
  }

  // talk.start up to the sender on the path.
  void Talking() {
    ASSERT_TRUE(talk_->Call("talk.start", "1", kAccount, "", now_));
    talk_->OnSeat(Seat(), now_, wall_);
    talk_->OnCameraTalk(1, "sending", now_);
    ASSERT_EQ(port_.begun.size(), 1u);
  }

  void PlayerEnded(TalkEnd why) {
    talk_->OnPlayerEnded(port_.begun.back().id, why);
    talk_->Tick(now_);
  }

  TempDir dir_;
  SoundConfig config_;
  QuietSink sink_;
  std::unique_ptr<SoundService> sound_;
  Port port_;
  std::unique_ptr<TalkControl> talk_;
  double now_ = 100;
  double wall_ = 1700000000.5;
};

TEST_F(TalkTest, APlaceThroughTheEncryptedDoorOnlyWhenAsked) {
  int id = 0;
  for (const auto& [params, tls] : std::map<std::string, bool>{{"", false},
                                                               {"{}", false},
                                                               {"null", false},
                                                               {"[]", false},
                                                               {R"({"tls":false})", false},
                                                               {R"({"tls":true})", true}}) {
    const std::string call = std::to_string(++id);
    talk_->Call("talk.start", call, kAccount, params, now_);
    EXPECT_EQ(port_.seats.back(), true) << params;
    EXPECT_EQ(port_.seat_tls, tls) << params;
    talk_->Call("talk.stop", call + "s", kAccount, "", now_);
  }
  port_.seats.clear();
  for (const char* params : {R"({"tls":"yes"})", R"({"tls":1})", R"({"tls":null})"}) {
    talk_->Call("talk.start", "bad", kAccount, params, now_);
    EXPECT_EQ(port_.answers["bad"].code, mowbite_bridge::kInvalidParams) << params;
  }
  EXPECT_TRUE(port_.seats.empty());
  EXPECT_FALSE(talk_->Busy());
}

TEST_F(TalkTest, AStartGivesTheAppWhereToSendOnceThePlaceIsThere) {
  EXPECT_EQ(TalkControl::Methods(), (std::vector<std::string>{"talk.start", "talk.stop"}));
  EXPECT_FALSE(talk_->Call("sound.play", "0", kAccount, "", now_));
  ASSERT_TRUE(talk_->Call("talk.start", "1", kAccount, "", now_));
  EXPECT_EQ(port_.seats, std::vector<bool>{true});
  EXPECT_TRUE(port_.answers.empty());
  talk_->OnSeat(Seat(), now_ + 0.1, wall_);
  ASSERT_TRUE(port_.answers.count("1"));
  EXPECT_EQ(port_.answers["1"].result, Json::parse(R"({"url":"http://192.0.2.5:8889/talk/whip?t=ab",
      "protocol":"whip","seconds":600,"expires":1700000010})"));
  ASSERT_EQ(port_.events.size(), 1u);
  EXPECT_EQ(port_.events[0]["type"], "TALK_STARTED");
  ASSERT_EQ(port_.status.size(), 1u);
  EXPECT_EQ(port_.status[0], Json::parse(R"({"since":1700000000,"seconds_left":600})"));
  // Nothing plays before the sender is on the path.
  EXPECT_TRUE(port_.begun.empty());
  talk_->OnCameraTalk(2, "sending", now_ + 1);
  EXPECT_TRUE(port_.begun.empty());
  talk_->OnCameraTalk(1, "sending", now_ + 1);
  ASSERT_EQ(port_.begun.size(), 1u);
  EXPECT_EQ(port_.begun[0].source, "rtsp://127.0.0.1:8554/talk");
  EXPECT_EQ(port_.begun[0].key, "k1");
  EXPECT_DOUBLE_EQ(port_.begun[0].max_s, kTalkMaxSeconds - 0.9);
  EXPECT_TRUE(talk_->Busy());
}

TEST_F(TalkTest, TheGainFollowsTalkUpToTheMostOfThePlatformAndNeverAbove) {
  Talking();
  // talk 80 of 0.1; volume 50 of max_volume 0.8 does not count.
  EXPECT_DOUBLE_EQ(port_.begun[0].gain, 0.1 * 0.8 * 0.8);
  talk_->Call("talk.stop", "2", kAccount, "", now_);
  // talk 100 reaches the most, also at volume 0.
  ASSERT_TRUE(sound_->Call("sound.volume", {{"volume", 0}, {"talk", 100}}, now_)->ok);
  talk_->Call("talk.start", "3", kAccount, "", now_);
  talk_->OnSeat(Seat(2), now_, wall_);
  talk_->OnCameraTalk(2, "sending", now_);
  EXPECT_DOUBLE_EQ(port_.begun.back().gain, 0.1);
  talk_->Call("talk.stop", "4", kAccount, "", now_);
  // No call goes above it.
  EXPECT_FALSE(sound_->Call("sound.volume", {{"talk", 101}}, now_)->ok);
  EXPECT_EQ(sound_->talk(), 100);
  // The talk volume when the place comes counts.
  talk_->Call("talk.start", "5", kAccount, "", now_);
  sound_->Call("sound.volume", {{"talk", 50}}, now_);
  talk_->OnSeat(Seat(3), now_, wall_);
  talk_->OnCameraTalk(3, "sending", now_);
  EXPECT_DOUBLE_EQ(port_.begun.back().gain, 0.025);
  for (const auto& begun : port_.begun) EXPECT_LE(begun.gain, 0.1);
}

TEST_F(TalkTest, RefusedWithoutLoginAppAccountSpeakerOrVolume) {
  talk_->Call("talk.start", "1", "", "", now_);
  ExpectRefused("1", "NOT_APP");
  talk_->OnAccess({true, false, {}}, now_);
  talk_->Call("talk.start", "2", kAccount, "", now_);
  ExpectRefused("2", "LOGIN_OPEN");
  talk_->OnAccess({true, true, {}}, now_);
  sound_->Call("sound.volume", {{"talk", 0}}, now_);
  talk_->Call("talk.start", "3", kAccount, "", now_);
  ExpectRefused("3", "MUTED");
  sound_->Call("sound.volume", {{"talk", 80}}, now_);
  sink_.ready = false;
  talk_->Call("talk.start", "4", kAccount, "", now_);
  ExpectRefused("4", "NOT_READY");
  sink_.ready = true;
  sound_->OnDriverEmergency(true, 1, now_);
  talk_->Call("talk.start", "5", kAccount, "", now_);
  ExpectRefused("5", "EMERGENCY");
  sound_->OnDriverEmergency(false, 0, now_);
  TalkControl no_gain(*sound_, 0, port_.Make());
  no_gain.OnAccess({true, true, {}}, now_);
  no_gain.Call("talk.start", "6", kAccount, "", now_);
  ExpectRefused("6", "NO_SPEAKER");
  EXPECT_TRUE(port_.seats.empty());
}

TEST_F(TalkTest, OneTalkAtATime) {
  talk_->Call("talk.start", "1", kAccount, "", now_);
  talk_->Call("talk.start", "2", "d-klmnopqrst", "", now_);
  ExpectRefused("2", "BUSY");
  talk_->OnSeat(Seat(), now_, wall_);
  talk_->Call("talk.start", "3", kAccount, "", now_);
  ExpectRefused("3", "BUSY");
  EXPECT_EQ(port_.seats, std::vector<bool>{true});
}

TEST_F(TalkTest, WithoutThePlaceOfTheStreamServerNoTalk) {
  port_.seat_there = false;
  talk_->Call("talk.start", "1", kAccount, "", now_);
  ExpectRefused("1", "NO_MEDIA_SERVER");
  EXPECT_FALSE(talk_->Busy());
  port_.seat_there = true;
  talk_->Call("talk.start", "2", kAccount, "", now_);
  TalkSeatAnswer cellular;
  cellular.refused = "CELLULAR";
  cellular.message = "over the modem";
  talk_->OnSeat(cellular, now_, wall_);
  ExpectRefused("2", "CELLULAR");
  // No answer within kTalkSeatSeconds; one that comes later gives the place back.
  talk_->Call("talk.start", "3", kAccount, "", now_);
  talk_->Tick(now_ + kTalkSeatSeconds);
  EXPECT_FALSE(port_.answers.count("3"));
  talk_->Tick(now_ + kTalkSeatSeconds + 0.1);
  ExpectRefused("3", "NO_MEDIA_SERVER");
  port_.seats.clear();
  talk_->OnSeat(Seat(), now_ + 3, wall_);
  EXPECT_EQ(port_.seats, std::vector<bool>{false});
  EXPECT_FALSE(talk_->Busy());
}

TEST_F(TalkTest, WhatChangedWhileThePlaceWasAskedForCounts) {
  talk_->Call("talk.start", "1", kAccount, "", now_);
  sound_->OnDriverEmergency(true, 1, now_);
  talk_->OnSeat(Seat(), now_, wall_);
  ExpectRefused("1", "EMERGENCY");
  EXPECT_EQ(port_.seats, (std::vector<bool>{true, false}));
  sound_->OnDriverEmergency(false, 0, now_);
  talk_->Call("talk.start", "2", kAccount, "", now_);
  talk_->OnAccess({true, false, {}}, now_);
  talk_->OnSeat(Seat(), now_, wall_);
  ExpectRefused("2", "LOGIN_OPEN");
  EXPECT_TRUE(port_.events.empty());
}

TEST_F(TalkTest, EachEndOfThePlayerHasItsReason) {
  const std::vector<std::pair<TalkEnd, std::string>> ends = {
      {TalkEnd::kLost, "LOST"}, {TalkEnd::kTime, "TIME"}, {TalkEnd::kFailed, "FAILED"},
      {TalkEnd::kCue, "WARNING"}, {TalkEnd::kStopped, "STOPPED"}};
  for (const auto& [why, reason] : ends) {
    port_.begun.clear();
    Talking();
    const int ended = port_.ended;
    PlayerEnded(why);
    EXPECT_EQ(port_.LastEnd(), reason);
    EXPECT_EQ(port_.ended, ended + 1) << reason;
    EXPECT_EQ(port_.seats.back(), false) << reason;
    EXPECT_TRUE(port_.status.back().is_null()) << reason;
    EXPECT_FALSE(talk_->Busy()) << reason;
  }
}

TEST_F(TalkTest, InAnEmergencyTheTalkEndsWithIt) {
  Talking();
  // The alarm stops the player first; the reason is the emergency.
  sound_->OnDriverEmergency(true, 1, now_);
  PlayerEnded(TalkEnd::kStopped);
  EXPECT_EQ(port_.LastEnd(), "EMERGENCY");
  sound_->OnDriverEmergency(false, 0, now_);
  port_.begun.clear();
  Talking();
  sound_->OnDriverEmergency(true, 1, now_);
  PlayerEnded(TalkEnd::kCue);
  EXPECT_EQ(port_.LastEnd(), "EMERGENCY");
  // Before the sender came, or whatever the player did: the tick ends it.
  sound_->OnDriverEmergency(false, 0, now_);
  talk_->Call("talk.start", "9", kAccount, "", now_);
  talk_->OnSeat(Seat(5), now_, wall_);
  sound_->OnDriverEmergency(true, 1, now_);
  talk_->Tick(now_);
  EXPECT_EQ(port_.LastEnd(), "EMERGENCY");
  EXPECT_FALSE(talk_->Busy());
}

TEST_F(TalkTest, TheEndOfTheReaderIsClosedOnlyWhenItExitedWell) {
  Talking();
  PlayerEnded(TalkEnd::kEnded);
  EXPECT_TRUE(talk_->Busy());
  port_.exited = true;
  talk_->Tick(now_ + 0.1);
  EXPECT_EQ(port_.LastEnd(), "CLOSED");

  port_.begun.clear();
  port_.exited = false;
  Talking();
  PlayerEnded(TalkEnd::kEnded);
  talk_->Tick(now_);
  EXPECT_EQ(port_.LastEnd(), "LOST");

  port_.begun.clear();
  port_.exited.reset();
  Talking();
  PlayerEnded(TalkEnd::kEnded);
  talk_->Tick(now_ + kTalkExitSeconds);
  EXPECT_TRUE(talk_->Busy());
  talk_->Tick(now_ + kTalkExitSeconds + 0.1);
  EXPECT_EQ(port_.LastEnd(), "LOST");
}

TEST_F(TalkTest, AnEndOfAnEarlierTalkIsNotTheEndOfThisOne) {
  Talking();
  const uint64_t first = port_.begun[0].id;
  PlayerEnded(TalkEnd::kLost);
  port_.begun.clear();
  talk_->Call("talk.start", "2", kAccount, "", now_);
  talk_->OnSeat(Seat(2), now_, wall_);
  talk_->OnCameraTalk(2, "sending", now_);
  talk_->OnPlayerEnded(first, TalkEnd::kStopped);
  talk_->Tick(now_);
  EXPECT_TRUE(talk_->Busy());
  // Nor does the place of an earlier talk end it.
  talk_->OnCameraTalk(1, "over", now_);
  EXPECT_TRUE(talk_->Busy());
}

TEST_F(TalkTest, TheSenderEndsTheTalkOrNeverCame) {
  Talking();
  talk_->OnCameraTalk(1, "over", now_);
  EXPECT_EQ(port_.LastEnd(), "CLOSED");
  talk_->Call("talk.start", "2", kAccount, "", now_);
  talk_->OnSeat(Seat(2), now_, wall_);
  talk_->OnCameraTalk(2, "over", now_);
  EXPECT_EQ(port_.LastEnd(), "LOST");
  talk_->Call("talk.start", "3", kAccount, "", now_);
  talk_->OnSeat(Seat(3), now_, wall_);
  talk_->Tick(now_ + kTalkSenderSeconds);
  EXPECT_TRUE(talk_->Busy());
  talk_->Tick(now_ + kTalkSenderSeconds + 0.1);
  EXPECT_EQ(port_.LastEnd(), "LOST");
  // A reader that does not start.
  port_.begin_works = false;
  talk_->Call("talk.start", "4", kAccount, "", now_);
  talk_->OnSeat(Seat(4), now_, wall_);
  const int ended = port_.ended;
  talk_->OnCameraTalk(4, "sending", now_);
  EXPECT_EQ(port_.LastEnd(), "FAILED");
  EXPECT_EQ(port_.events.back()["detail"], "no program");
  EXPECT_EQ(port_.ended, ended);
}

TEST_F(TalkTest, OnlyTheAccountThatTalksStopsIt) {
  talk_->Call("talk.stop", "0", kAccount, "", now_);
  EXPECT_TRUE(port_.answers["0"].ok);
  Talking();
  talk_->Call("talk.stop", "2", "d-klmnopqrst", "", now_);
  EXPECT_TRUE(port_.answers["2"].ok);
  EXPECT_TRUE(talk_->Busy());
  talk_->Call("talk.stop", "3", "", "", now_);
  EXPECT_TRUE(talk_->Busy());
  talk_->Call("talk.stop", "4", kAccount, "", now_ + 2.04);
  EXPECT_TRUE(port_.answers["4"].ok);
  EXPECT_EQ(port_.LastEnd(), "STOPPED");
  EXPECT_DOUBLE_EQ(port_.events.back()["seconds"].get<double>(), 2.0);
  // While the place is asked for.
  talk_->Call("talk.start", "5", kAccount, "", now_);
  talk_->Call("talk.stop", "6", kAccount, "", now_);
  ExpectRefused("5", "NOT_READY");
  EXPECT_FALSE(talk_->Busy());
}

TEST_F(TalkTest, TakenBackOpenedOrOfflineEndsTheTalk) {
  Talking();
  talk_->OnAccess({true, true, {"d-klmnopqrst"}}, now_);
  EXPECT_TRUE(talk_->Busy());
  talk_->OnAccess({true, true, {"d-klmnopqrst", kAccount}}, now_);
  EXPECT_EQ(port_.LastEnd(), "REVOKED");
  talk_->OnAccess({true, true, {}}, now_);
  port_.begun.clear();
  Talking();
  talk_->OnAccess({true, false, {}}, now_);
  EXPECT_EQ(port_.LastEnd(), "REVOKED");
  talk_->OnAccess({true, true, {}}, now_);
  talk_->Call("talk.start", "7", kAccount, "", now_);
  talk_->OnSeat(Seat(7), now_, wall_);
  talk_->OnAccess({false, true, {}}, now_);
  EXPECT_EQ(port_.LastEnd(), "OFFLINE");
}

TEST_F(TalkTest, AtTheLatestAfterTheLongestTalkWithItsStatusOnTheWay) {
  Talking();
  port_.status.clear();
  talk_->Tick(now_ + kTalkStatusSeconds);
  ASSERT_EQ(port_.status.size(), 1u);
  EXPECT_EQ(port_.status[0]["seconds_left"], 595);
  talk_->Tick(now_ + kTalkStatusSeconds + 1);
  EXPECT_EQ(port_.status.size(), 1u);
  talk_->Tick(now_ + kTalkMaxSeconds - 0.1);
  EXPECT_TRUE(talk_->Busy());
  talk_->Tick(now_ + kTalkMaxSeconds);
  EXPECT_EQ(port_.LastEnd(), "TIME");
}

TEST(AppAccess, ReadsWhatTheBridgeSends) {
  const AppAccess access = ParseAppAccess(R"({"online":true,"login":true,"revoked":["d-abcdefghij",3]})");
  EXPECT_TRUE(access.online);
  EXPECT_TRUE(access.login);
  EXPECT_EQ(access.revoked, std::vector<std::string>{"d-abcdefghij"});
  for (const char* other : {"", "{", "[]", R"({"online":"true","login":1})"}) {
    const AppAccess none = ParseAppAccess(other);
    EXPECT_FALSE(none.online || none.login) << other;
  }
}

// A script that writes its argument and environment, then waits; with ignore it does not end on SIGTERM.
std::string Script(const std::string& dir, bool ignore) {
  const std::string path = dir + (ignore ? "/stubborn.sh" : "/talk.sh");
  std::ofstream(path) << "#!/bin/sh\n"
                      << (ignore ? "trap '' TERM\n" : "") << "echo \"$1 $MOWBITE_TALK_USER $MOWBITE_TALK_KEY $HOME\"\n"
                      << "while :; do /bin/sleep 0.05; done\n";
  ::chmod(path.c_str(), 0755);
  return path;
}

std::string ReadLine(int fd) {
  std::string line;
  char c;
  while (::read(fd, &c, 1) == 1 && c != '\n') line += c;
  return line;
}

bool EndsWithin(const TalkProgram& program, double seconds) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (program.Ended()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return program.Ended().has_value();
}

TEST(TalkProgram, GetsItsSourceAndKeyAndEndsOnStop) {
  TempDir dir;
  TalkProgram program;
  int out = -1;
  std::string error;
  ASSERT_TRUE(program.Start(Script(dir.path, false), "rtsp://127.0.0.1:8554/talk", "k1", &out, &error)) << error;
  // Nothing else of the environment of the node.
  EXPECT_EQ(ReadLine(out), "rtsp://127.0.0.1:8554/talk talk k1 ");
  EXPECT_FALSE(program.Ended());
  program.Stop();
  ASSERT_TRUE(EndsWithin(program, 0.5));
  EXPECT_TRUE(WIFSIGNALED(*program.Ended()));
  ::close(out);
}

TEST(TalkProgram, OneThatIgnoresTheStopIsKilledAfterASecond) {
  TempDir dir;
  TalkProgram program;
  int out = -1;
  std::string error;
  ASSERT_TRUE(program.Start(Script(dir.path, true), "x", "k", &out, &error)) << error;
  ReadLine(out);
  const auto before = std::chrono::steady_clock::now();
  program.Stop();
  EXPECT_FALSE(EndsWithin(program, kTalkKillSeconds - 0.2));
  ASSERT_TRUE(EndsWithin(program, 0.5));
  EXPECT_EQ(WTERMSIG(*program.Ended()), SIGKILL);
  EXPECT_LT(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(1500));
  ::close(out);
}

TEST(TalkProgram, AProgramThatIsNotThereDoesNotStart) {
  TalkProgram program;
  int out = -1;
  std::string error;
  EXPECT_FALSE(program.Start("/nonexistent/mowbite_talk", "x", "k", &out, &error));
  EXPECT_NE(error, "");
  EXPECT_EQ(out, -1);
}

}  // namespace
