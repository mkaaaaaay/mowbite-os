#include <gtest/gtest.h>

#include "mowbite_api/catalog.h"
#include "mowbite_sound/board_sink.h"

using namespace mowbite_sound;

namespace {

constexpr char kShaA[] = "aaaaaaaaaaaaaaaa000000000000000000000000000000000000000000000000";
constexpr char kShaB[] = "bbbbbbbbbbbbbbbb000000000000000000000000000000000000000000000000";
constexpr char kA[] = "aaaaaaaaaaaaaaaa.mp3";
constexpr char kB[] = "bbbbbbbbbbbbbbbb.mp3";

// The driver and the encoder as a list of what the sink asked for.
struct Rig {
  Rig() {
    BoardPort port;
    port.play = [this](const std::string& name, int volume, bool preempt) {
      calls.push_back("play " + name + " " + std::to_string(volume) + (preempt ? " preempt" : ""));
    };
    port.tone = [this](const std::vector<BoardNote>& notes, int volume, bool preempt) {
      calls.push_back("tone " + std::to_string(notes.size()) + " " + std::to_string(volume) +
                      (preempt ? " preempt" : ""));
    };
    port.stop = [this] { calls.push_back("stop"); };
    port.encode = [this](const std::string& name, const std::string& wav) {
      calls.push_back("encode " + name + " " + wav);
    };
    port.put = [this](const std::string& name, const std::string& bytes) {
      calls.push_back("put " + name + " " + bytes);
    };
    port.remove = [this](const std::string& name) { calls.push_back("remove " + name); };
    port.log = [this](const std::string& line) { log.push_back(line); };
    sink = std::make_unique<BoardSink>(std::move(port));
  }
  // The board answers and has listed these files.
  void Board(std::vector<std::string> files, double now, const std::string& transfer = "",
             const std::string& last_name = "", const std::string& last_code = "") {
    sink->OnState({true, true, std::move(files), transfer, last_name, last_code}, now);
  }
  std::vector<std::string> Take() {
    std::vector<std::string> out;
    out.swap(calls);
    return out;
  }
  std::vector<std::string> calls;
  std::vector<std::string> log;
  std::unique_ptr<BoardSink> sink;
};

using Calls = std::vector<std::string>;

}  // namespace

TEST(BoardSink, NamesAndLevels) {
  EXPECT_EQ(BoardName(kShaA), kA);
  EXPECT_EQ(BoardVolume(1.0), 100);
  EXPECT_EQ(BoardVolume(0.36), 36);
  // A gain above 0 is never silent.
  EXPECT_EQ(BoardVolume(0.001), 1);
  // What the driver takes as one tone: at most 8 notes.
  EXPECT_LE(AlarmNotes().size(), 8u);
  EXPECT_LE(TestNotes().size(), 8u);
  for (const auto& tone : mowbite_api::LoginTones()) {
    EXPECT_FALSE(LoginNotes(tone).empty()) << tone;
    EXPECT_LE(LoginNotes(tone).size(), 8u) << tone;
  }
  EXPECT_TRUE(LoginNotes("beep").empty());
}

TEST(BoardSink, PlaysTheFileOfTheCueAndAnAlarmWithoutOneAsATone) {
  Rig rig;
  const Cue cue{"MOWING_START", "/s/a.wav", 0.36, false, kShaA};
  // Without the board nothing goes out and nothing is ready.
  rig.sink->Play(cue);
  rig.sink->Stop();
  EXPECT_FALSE(rig.sink->Ready(cue));
  EXPECT_FALSE(rig.sink->Ready(Cue{}));
  EXPECT_TRUE(rig.calls.empty());

  rig.Board({}, 0);
  // A tone needs no file; the sound does.
  EXPECT_TRUE(rig.sink->Ready(Cue{}));
  EXPECT_FALSE(rig.sink->Ready(cue));
  rig.sink->Play(cue);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->Play({"EMERGENCY", "", 0.5, true, ""});
  rig.sink->Play({"EMERGENCY", "/s/b.wav", 0.5, true, kShaB});
  EXPECT_EQ(rig.Take(), (Calls{"tone 6 50 preempt", "tone 6 50 preempt"}));

  rig.Board({kA, kB}, 1);
  EXPECT_TRUE(rig.sink->Ready(cue));
  rig.sink->Play(cue);
  rig.sink->Play({"EMERGENCY", "/s/b.wav", 0.5, true, kShaB});
  rig.sink->Stop();
  EXPECT_EQ(rig.Take(), (Calls{std::string("play ") + kA + " 36", std::string("play ") + kB + " 50 preempt", "stop"}));
  // The alarm ends the sound itself; a silent one still stops it.
  EXPECT_TRUE(rig.sink->AlarmEndsTheSound());
  rig.sink->Play({"EMERGENCY", "", 0, true, ""});
  rig.sink->Play({"MOWING_START", "", 0, false, ""});
  EXPECT_EQ(rig.Take(), (Calls{"stop"}));

  EXPECT_DOUBLE_EQ(rig.sink->Test(0.25), 0.72);
  EXPECT_EQ(rig.Take(), (Calls{"tone 3 25 preempt"}));
  // A tone of the login waits for the sound that plays.
  EXPECT_DOUBLE_EQ(rig.sink->LoginTone("login-opened", 0.25), 0.2);
  EXPECT_EQ(rig.Take(), (Calls{"tone 2 25"}));
}

TEST(BoardSink, MovesNothingUntilTheOwnerConfirmedTheSpeaker) {
  Rig rig;
  rig.Board({"old.mp3"}, 0);
  rig.sink->SetWanted({{kA, "/s/a.wav"}}, false);
  for (double now = 0; now < 30; now += 1) rig.sink->Tick(now);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->SetWanted({{kA, "/s/a.wav"}}, true);
  rig.sink->Tick(30);
  EXPECT_EQ(rig.Take(), (Calls{"remove old.mp3"}));
}

TEST(BoardSink, RemovesWhatNobodyWantsThenEncodesAndPutsWhatIsMissing) {
  Rig rig;
  rig.sink->SetWanted({{kA, "/s/a.wav"}, {kB, "/s/b.wav"}}, true);
  // Not before the board listed its files.
  rig.sink->OnState({true, false, {}, "", "", ""}, 0);
  rig.sink->Tick(0);
  EXPECT_TRUE(rig.calls.empty());

  rig.Board({"old.mp3", kB}, 1);
  rig.sink->Tick(1);
  EXPECT_EQ(rig.Take(), (Calls{"remove old.mp3"}));
  // One step at a time.
  rig.sink->Tick(1.5);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->OnAnswer("old.mp3", "", 2);
  rig.Board({kB}, 2.5);
  rig.sink->Tick(3);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->Tick(2 + kBoardSettle);
  EXPECT_EQ(rig.Take(), (Calls{std::string("encode ") + kA + " /s/a.wav"}));
  rig.sink->OnEncoded(kA, std::string("MP3"), "");
  rig.sink->Tick(6);
  EXPECT_EQ(rig.Take(), (Calls{std::string("put ") + kA + " MP3"}));
  rig.sink->OnAnswer(kA, "", 6.1);
  rig.Board({kB}, 6.2, kA);
  rig.sink->Tick(20);
  EXPECT_TRUE(rig.calls.empty());
  rig.Board({kA, kB}, 21, "", kA, "");
  for (double now = 21; now < 100; now += 1) rig.sink->Tick(now);
  EXPECT_TRUE(rig.calls.empty());
  EXPECT_TRUE(rig.sink->Ready({"X", "/s/a.wav", 0.5, false, kShaA}));
}

TEST(BoardSink, AFileTheMowerDroveAwayFromIsPutAgainLaterAndLater) {
  Rig rig;
  rig.sink->SetWanted({{kA, "/s/a.wav"}}, true);
  rig.Board({}, 0);
  rig.sink->Tick(0);
  rig.sink->OnEncoded(kA, std::string("MP3"), "");
  rig.sink->Tick(1);
  ASSERT_EQ(rig.Take(), (Calls{std::string("encode ") + kA + " /s/a.wav", std::string("put ") + kA + " MP3"}));
  // Refused at once while the mower drives.
  rig.sink->OnAnswer(kA, "MOVING", 1);
  rig.sink->Tick(1 + kBoardRetry - 0.1);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->Tick(1 + kBoardRetry);
  // Encoded once: the bytes are kept until the board has the file.
  EXPECT_EQ(rig.Take(), (Calls{std::string("put ") + kA + " MP3"}));
  // Taken, and then the mower drives off in the middle.
  rig.sink->OnAnswer(kA, "", 12);
  rig.Board({}, 12, kA);
  rig.Board({}, 15, "", kA, "MOVING");
  rig.sink->Tick(15 + 2 * kBoardRetry - 0.1);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->Tick(15 + 2 * kBoardRetry);
  EXPECT_EQ(rig.Take(), (Calls{std::string("put ") + kA + " MP3"}));
  // The wait doubles up to its limit and starts anew after a file that arrived.
  double now = 15 + 2 * kBoardRetry;
  double wait = 4 * kBoardRetry;
  for (int i = 0; i < 8; i++) {
    rig.sink->OnAnswer(kA, "BUSY", now);
    wait = std::min(wait, kBoardRetryMax);
    rig.sink->Tick(now + wait - 0.1);
    EXPECT_TRUE(rig.calls.empty()) << i;
    now += wait;
    rig.sink->Tick(now);
    EXPECT_EQ(rig.Take().size(), 1u) << i;
    wait *= 2;
  }
  rig.sink->OnAnswer(kA, "", now);
  rig.Board({}, now, kA);
  rig.Board({kA}, now + 5, "", kA, "");
  EXPECT_EQ(rig.log.back(), std::string(kA) + " is at the speaker");
}

TEST(BoardSink, GivesUpOnWhatCannotArriveUntilTheSoundsChange) {
  Rig rig;
  rig.sink->SetWanted({{kA, "/s/a.wav"}, {kB, "/s/b.wav"}}, true);
  rig.Board({}, 0);
  rig.sink->Tick(0);
  // The encoder failed: the next file gets its turn.
  rig.sink->OnEncoded(kA, std::nullopt, "no lame");
  rig.sink->Tick(1);
  EXPECT_EQ(rig.Take(), (Calls{std::string("encode ") + kA + " /s/a.wav", std::string("encode ") + kB + " /s/b.wav"}));
  rig.sink->OnEncoded(kB, std::string("B"), "");
  rig.sink->Tick(2);
  rig.sink->OnAnswer(kB, "", 2);
  rig.Board({}, 2, kB);
  rig.Board({}, 9, "", kB, "NO_SPACE");
  rig.Take();
  for (double now = 9; now < 1000; now += 1) rig.sink->Tick(now);
  EXPECT_TRUE(rig.calls.empty());
  ASSERT_EQ(rig.log.size(), 2u);
  EXPECT_NE(rig.log[0].find("no lame"), std::string::npos);
  EXPECT_NE(rig.log[1].find("full"), std::string::npos);

  // Other sounds, or a board that came back, are tried.
  rig.sink->SetWanted({{kA, "/s/a2.wav"}}, true);
  rig.sink->Tick(1000);
  EXPECT_EQ(rig.Take(), (Calls{std::string("encode ") + kA + " /s/a2.wav"}));
  rig.sink->OnEncoded(kA, std::nullopt, "no lame");
  rig.sink->Tick(1001);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->OnState({false, false, {}, "", "", ""}, 1002);
  rig.Board({}, 1003);
  rig.sink->Tick(1003);
  EXPECT_EQ(rig.Take(), (Calls{std::string("encode ") + kA + " /s/a2.wav"}));
}

TEST(BoardSink, AFileThatNeverWorksDoesNotHoldTheOthersUp) {
  Rig rig;
  const std::string c = "cccccccccccccccc.mp3";
  rig.sink->SetWanted({{kA, "/s/a.wav"}, {kB, "/s/b.wav"}, {c, "/s/c.wav"}}, true);
  std::vector<std::string> files = {"old.mp3"};
  double now = 0;
  rig.Board(files, now);
  // old.mp3 stays though the driver takes its removal, and the transfer of A always fails.
  for (; now < 3600; now += 1) {
    rig.sink->Tick(now);
    for (const auto& call : rig.Take()) {
      const std::string name = call.substr(call.find(' ') + 1, call.find(".mp3") + 4 - call.find(' ') - 1);
      if (call.rfind("remove", 0) == 0) {
        rig.sink->OnAnswer(name, now < 1800 ? "" : "UNAVAILABLE", now);
      } else if (call.rfind("encode", 0) == 0) {
        rig.sink->OnEncoded(name, std::string("MP3"), "");
      } else {
        rig.sink->OnAnswer(name, "", now);
        rig.Board(files, now, name);
        if (name != kA) files.push_back(name);
        rig.Board(files, now, "", name, name == kA ? "FAILED" : "");
      }
    }
  }
  EXPECT_EQ(files, (Calls{"old.mp3", kB, c}));
  EXPECT_FALSE(rig.log.empty());
  EXPECT_LT(rig.log.size(), 60u);
}

TEST(BoardSink, ALostAnswerOrABoardThatLeftDoesNotBlock) {
  Rig rig;
  rig.sink->SetWanted({{kA, "/s/a.wav"}}, true);
  rig.Board({}, 0);
  rig.sink->Tick(0);
  rig.sink->OnEncoded(kA, std::string("MP3"), "");
  rig.sink->Tick(1);
  rig.Take();
  // No answer to the put.
  rig.sink->Tick(1 + kBoardAnswer);
  EXPECT_TRUE(rig.calls.empty());
  rig.sink->Tick(1 + kBoardAnswer + 0.1);
  rig.sink->Tick(1 + kBoardAnswer + 0.1 + kBoardRetry);
  EXPECT_EQ(rig.Take(), (Calls{std::string("put ") + kA + " MP3"}));
  // The board leaves during the transfer and comes back without the file.
  const double now = 1 + kBoardAnswer + 0.1 + kBoardRetry;
  rig.sink->OnAnswer(kA, "", now);
  rig.Board({}, now, kA);
  rig.sink->OnState({false, false, {}, "", "", ""}, now + 1);
  rig.sink->Tick(now + 2);
  EXPECT_TRUE(rig.calls.empty());
  rig.Board({}, now + 3);
  rig.sink->Tick(now + 3);
  EXPECT_EQ(rig.Take(), (Calls{std::string("put ") + kA + " MP3"}));
  // A transfer that ended before its first state: the list decides.
  rig.sink->OnAnswer(kA, "", now + 3);
  rig.Board({kA}, now + 3.5, "", kA, "");
  rig.sink->Tick(now + 3 + kBoardSettle + 0.1);
  EXPECT_EQ(rig.log.back(), std::string(kA) + " is at the speaker");
  rig.sink->Tick(now + 100);
  EXPECT_TRUE(rig.calls.empty());
}
