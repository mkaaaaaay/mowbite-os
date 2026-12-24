#include <gtest/gtest.h>

#include <map>

#include "xcore_driver/board_sound.h"

using namespace xcore;

namespace {

// The file and the sound service of a board as the driver sees them: answers one call at a time.
struct FakeBoard {
  uint32_t version = 2;
  std::map<std::string, std::pair<Bytes, uint32_t>> files;
  std::map<std::string, Bytes> staging;
  uint32_t free_bytes = 1000000;
  uint32_t block_bytes = 4096;
  // Calls as they came in.
  struct Seen {
    uint16_t service_id;
    uint8_t function_id;
    std::vector<Section> params;
    double at;
  };
  std::vector<Seen> seen;
  int busy_writes = 0;
  bool lose_staging_once = false;
  bool full = false;

  static std::string Text(const Bytes& b) {
    return std::string(b.begin(), b.end());
  }
  static uint32_t U32(const Bytes& b) {
    Reader r(b);
    return r.U32();
  }
  static Bytes I32(int32_t v) {
    Writer w;
    w.U32(static_cast<uint32_t>(v));
    return w.Take();
  }

  LinkEvent Answer(const BoardSound::Call& call, uint16_t call_id, double now) {
    auto params = *DecodeSections(call.call.params);
    seen.push_back({call.service_id, call.call.function_id, params, now});
    LinkEvent e;
    e.kind = LinkEvent::Kind::kRpcResult;
    e.service_id = call.service_id;
    e.call_id = call_id;
    e.function_id = call.call.function_id;
    e.status = kRpcOk;
    if (call.service_id == kSoundService) {
      e.value = {1};
      return e;
    }
    switch (call.call.function_id) {
      case files::kFnStats: {
        Writer w;
        w.U32(16000000);
        w.U32(16000000 - free_bytes);
        w.U32(free_bytes);
        w.U32(block_bytes);
        e.value = w.Take();
        break;
      }
      case files::kFnList: {
        const std::string dir = Text(params[0].value) + "/";
        const uint32_t start = U32(params[1].value);
        const size_t path_bytes = version == 1 ? 128 : 132;
        const size_t per_page = version == 1 ? 1 : 10;
        std::vector<std::pair<std::string, uint32_t>> all;
        for (const auto& f : files) {
          if (f.first.compare(0, dir.size(), dir) == 0) all.push_back({f.first, f.second.second});
        }
        Writer w;
        w.U32(static_cast<uint32_t>(all.size()));
        const size_t count = start < all.size() ? std::min(per_page, all.size() - start) : 0;
        w.U32(static_cast<uint32_t>(count));
        for (size_t i = 0; i < count; i++) {
          Bytes field(path_bytes, 0);
          std::copy(all[start + i].first.begin(), all[start + i].first.end(), field.begin());
          w.Raw(field.data(), field.size());
          w.U32(all[start + i].second);
        }
        e.value = w.Take();
        break;
      }
      case files::kFnRemove: {
        const std::string path = Text(params[0].value);
        files.erase(path);
        if (path.size() > 4 && path.substr(path.size() - 4) == ".tmp") staging.erase(path.substr(0, path.size() - 4));
        e.value = {0};
        break;
      }
      case files::kFnWrite: {
        if (busy_writes > 0) {
          busy_writes--;
          e.status = kRpcBusy;
          break;
        }
        const std::string path = Text(params[0].value);
        const uint32_t offset = U32(params[1].value);
        const Bytes& data = params[2].value;
        const uint32_t mark = U32(params[3].value);
        if (lose_staging_once && offset > 0) {
          lose_staging_once = false;
          staging.erase(path);
        }
        Bytes& staged = staging[path];
        if (full) {
          e.value = I32(-28);
          break;
        }
        if (staged.size() < offset) {
          staging.erase(path);
          e.value = I32(-22);
          break;
        }
        staged.resize(offset);
        staged.insert(staged.end(), data.begin(), data.end());
        e.value = I32(static_cast<int32_t>(data.size()));
        if (mark != 0) {
          files[path] = {staged, mark};
          staging.erase(path);
        }
        break;
      }
      default:
        e.status = kRpcError;
    }
    return e;
  }
};

struct Rig {
  BoardSoundConfig config;
  BoardSound sound{config};
  FakeBoard board;
  double now = 0;
  bool standing = true;
  uint16_t next_id = 1;
  std::vector<uint8_t> volumes;

  explicit Rig(uint32_t version = 2) {
    board.version = version;
    sound.SetServices(version, version, now);
  }
  // Rounds of 10 ms; every call is answered in the round after it went out.
  void Run(double seconds) {
    const double end = now + seconds;
    std::optional<std::pair<BoardSound::Call, uint16_t>> open;
    while (now < end) {
      if (open) {
        sound.OnResult(board.Answer(open->first, open->second, now), now);
        open.reset();
      }
      if (auto call = sound.Next(now, standing)) {
        if (auto volume = sound.TakeVolume()) volumes.push_back(*volume);
        const uint16_t id = next_id++;
        sound.OnQueued(id, now);
        open = {*call, id};
      }
      now += 0.01;
    }
    if (open) sound.OnResult(board.Answer(open->first, open->second, now), now);
  }
  std::vector<FakeBoard::Seen> Seen(uint16_t service_id, uint8_t function_id) const {
    std::vector<FakeBoard::Seen> out;
    for (const auto& s : board.seen) {
      if (s.service_id == service_id && s.function_id == function_id) out.push_back(s);
    }
    return out;
  }
};

Bytes Pattern(size_t n) {
  Bytes data(n);
  for (size_t i = 0; i < n; i++) data[i] = static_cast<uint8_t>(i * 7 + 3);
  return data;
}

}  // namespace

TEST(BoardSound, Names) {
  EXPECT_TRUE(ValidSoundName("0123456789abcdef.mp3"));
  EXPECT_FALSE(ValidSoundName(""));
  EXPECT_FALSE(ValidSoundName(".hidden"));
  EXPECT_FALSE(ValidSoundName("a/b.mp3"));
  EXPECT_FALSE(ValidSoundName("A.mp3"));
  EXPECT_FALSE(ValidSoundName("a.mp3.tmp"));
  EXPECT_FALSE(ValidSoundName("a.mp3.hash"));
  EXPECT_FALSE(ValidSoundName(std::string(41, 'a')));
}

TEST(BoardSound, MarkIsNeverZero) {
  EXPECT_NE(FileMark({}), 0u);
  EXPECT_NE(FileMark({1, 2, 3}), FileMark({1, 2, 4}));
}

TEST(BoardSound, ParamsAreSectionsInOrder) {
  // Parameter 0 with two bytes, parameter 1 with one: descriptor (id, 0, length) and value each.
  EXPECT_EQ(RpcParams({{0xAA, 0xBB}, {0x01}}),
            (Bytes{0, 0, 0, 0, 2, 0, 0, 0, 0xAA, 0xBB, 1, 0, 0, 0, 1, 0, 0, 0, 0x01}));
}

TEST(BoardSound, ListPageOfBothVersions) {
  for (uint32_t version : {1u, 2u}) {
    const SoundDialect dialect = *SoundDialectOf(version);
    Writer w;
    w.U32(5);
    w.U32(1);
    Bytes field(dialect.list_path_bytes, 0);
    const std::string path = "/mb/a.mp3";
    std::copy(path.begin(), path.end(), field.begin());
    w.Raw(field.data(), field.size());
    w.U32(0x12345678);
    Bytes value = w.Take();
    auto page = DecodeListPage(value, dialect);
    ASSERT_TRUE(page);
    EXPECT_EQ(page->total, 5u);
    ASSERT_EQ(page->entries.size(), 1u);
    EXPECT_EQ(page->entries[0].path, path);
    EXPECT_EQ(page->entries[0].mark, 0x12345678u);
    value.pop_back();
    EXPECT_FALSE(DecodeListPage(value, dialect));
  }
  EXPECT_FALSE(SoundDialectOf(3));
}

TEST(BoardSound, NeedsBothServicesInAKnownVersion) {
  BoardSound sound;
  EXPECT_EQ(sound.Put("a.mp3", {1}, true), sound_code::kUnavailable);
  sound.SetServices(2, std::nullopt, 0);
  EXPECT_FALSE(sound.state().available);
  sound.SetServices(3, 2, 0);
  EXPECT_FALSE(sound.state().available);
  sound.SetServices(2, 3, 0);
  EXPECT_FALSE(sound.state().available);
  EXPECT_FALSE(sound.Next(0, true));
  sound.SetServices(1, 1, 0);
  EXPECT_TRUE(sound.state().available);
}

TEST(BoardSound, TheTakenDefinitionsOutlastANewClaim) {
  BoardSound sound;
  sound.SetServices(2, 2, 0);
  sound.SetFirmwareSounds("quiet");
  sound.SetServices(std::nullopt, std::nullopt, 1);
  sound.SetServices(2, 2, 2);
  EXPECT_EQ(sound.state().firmware_sounds, "quiet");
}

TEST(BoardSound, ListsTheFilesAtTheStart) {
  Rig rig;
  for (int i = 0; i < 12; i++) rig.board.files["/mb/f" + std::to_string(10 + i) + ".mp3"] = {{1}, 7};
  rig.board.files["/mb/unmarked.mp3"] = {{1}, 0};
  rig.board.files["/sounds/other.mp3"] = {{1}, 7};
  rig.Run(1.0);
  EXPECT_TRUE(rig.sound.state().listed);
  EXPECT_EQ(rig.sound.state().files.size(), 12u);
  EXPECT_EQ(rig.sound.state().free_bytes, 1000000u);
  EXPECT_EQ(rig.Seen(kFileService, files::kFnStats).size(), 1u);
  // 13 entries in pages of 10.
  EXPECT_EQ(rig.Seen(kFileService, files::kFnList).size(), 2u);
}

TEST(BoardSound, VersionOneListsOneEntryPerCallAndHasNoStats) {
  Rig rig(1);
  rig.board.files["/mb/a.mp3"] = {{1}, 7};
  rig.board.files["/mb/b.mp3"] = {{1}, 7};
  rig.Run(1.0);
  EXPECT_TRUE(rig.sound.state().listed);
  EXPECT_EQ(rig.sound.state().files, (std::vector<std::string>{"a.mp3", "b.mp3"}));
  EXPECT_EQ(rig.sound.state().total_bytes, 0u);
  EXPECT_TRUE(rig.Seen(kFileService, files::kFnStats).empty());
  EXPECT_EQ(rig.Seen(kFileService, files::kFnList).size(), 2u);
}

TEST(BoardSound, PutsAFileInChunksWithAPause) {
  for (uint32_t version : {1u, 2u}) {
    Rig rig(version);
    rig.Run(0.5);
    const Bytes data = Pattern(2500);
    ASSERT_EQ(rig.sound.Put("a.mp3", data, true), sound_code::kOk);
    EXPECT_EQ(rig.sound.Put("b.mp3", data, true), sound_code::kBusy);
    EXPECT_EQ(rig.sound.state().transfer, "a.mp3");
    EXPECT_EQ(rig.sound.state().transfer_bytes, 2500u);
    rig.Run(3.0);
    const auto writes = rig.Seen(kFileService, files::kFnWrite);
    const size_t chunk = version == 1 ? 256 : 1024;
    ASSERT_EQ(writes.size(), (2500 + chunk - 1) / chunk);
    uint32_t offset = 0;
    for (size_t i = 0; i < writes.size(); i++) {
      EXPECT_EQ(FakeBoard::Text(writes[i].params[0].value), "/mb/a.mp3");
      EXPECT_EQ(FakeBoard::U32(writes[i].params[1].value), offset);
      EXPECT_LE(writes[i].params[2].value.size(), chunk);
      offset += static_cast<uint32_t>(writes[i].params[2].value.size());
      // Only the last chunk carries the mark.
      EXPECT_EQ(FakeBoard::U32(writes[i].params[3].value) != 0, i + 1 == writes.size());
      // The answer came one round after the call; the next call waits file_pause_s from there.
      if (i > 0) {
        EXPECT_GE(writes[i].at - writes[i - 1].at, 0.01 + rig.config.file_pause_s - 1e-9);
      }
    }
    EXPECT_EQ(rig.board.files.at("/mb/a.mp3").first, data);
    EXPECT_EQ(rig.board.files.at("/mb/a.mp3").second, FileMark(data));
    EXPECT_EQ(rig.sound.state().transfer, "");
    EXPECT_EQ(rig.sound.state().last_name, "a.mp3");
    EXPECT_EQ(rig.sound.state().last_code, "");
    EXPECT_EQ(rig.sound.state().files, (std::vector<std::string>{"a.mp3"}));
  }
}

TEST(BoardSound, NoFileCallWhileTheMowerMoves) {
  Rig rig;
  rig.Run(0.5);
  EXPECT_EQ(rig.sound.Put("a.mp3", Pattern(100), false), sound_code::kMoving);
  EXPECT_EQ(rig.sound.Remove("a.mp3", false), sound_code::kMoving);
  ASSERT_EQ(rig.sound.Put("a.mp3", Pattern(5000), true), sound_code::kOk);
  rig.Run(0.1);
  rig.standing = false;
  rig.Run(0.05);
  const size_t calls = rig.board.seen.size();
  rig.Run(2.0);
  // Nothing more to the file service, and the transfer ended.
  EXPECT_EQ(rig.board.seen.size(), calls);
  EXPECT_EQ(rig.sound.state().transfer, "");
  EXPECT_EQ(rig.sound.state().last_code, sound_code::kMoving);
  EXPECT_FALSE(rig.board.staging.empty());
  // Standing again the staging file goes and the list is read anew.
  rig.standing = true;
  rig.Run(1.0);
  EXPECT_TRUE(rig.board.staging.empty());
  EXPECT_TRUE(rig.sound.state().files.empty());
  EXPECT_TRUE(rig.sound.state().listed);
}

TEST(BoardSound, ABusyServiceGetsTheSameChunkAgain) {
  Rig rig;
  rig.Run(0.5);
  rig.board.busy_writes = 2;
  const Bytes data = Pattern(1500);
  ASSERT_EQ(rig.sound.Put("a.mp3", data, true), sound_code::kOk);
  rig.Run(3.0);
  const auto writes = rig.Seen(kFileService, files::kFnWrite);
  ASSERT_EQ(writes.size(), 4u);
  EXPECT_EQ(FakeBoard::U32(writes[1].params[1].value), 0u);
  EXPECT_EQ(FakeBoard::U32(writes[2].params[1].value), 0u);
  EXPECT_GE(writes[1].at - writes[0].at, rig.config.busy_pause_s);
  EXPECT_EQ(rig.board.files.at("/mb/a.mp3").first, data);
}

TEST(BoardSound, ABusyServiceEndsTheTransferAfterItsRetries) {
  Rig rig;
  rig.config.busy_retries = 3;
  rig.sound = BoardSound(rig.config);
  rig.sound.SetServices(2, 2, rig.now);
  rig.Run(0.5);
  rig.board.busy_writes = 100;
  ASSERT_EQ(rig.sound.Put("a.mp3", Pattern(100), true), sound_code::kOk);
  rig.Run(3.0);
  EXPECT_EQ(rig.sound.state().last_code, sound_code::kFailed);
  EXPECT_EQ(rig.Seen(kFileService, files::kFnWrite).size(), 4u);
}

TEST(BoardSound, StartsOverOnceWhenTheBoardLostTheStagedBytes) {
  Rig rig;
  rig.Run(0.5);
  rig.board.lose_staging_once = true;
  const Bytes data = Pattern(3000);
  ASSERT_EQ(rig.sound.Put("a.mp3", data, true), sound_code::kOk);
  rig.Run(3.0);
  EXPECT_EQ(rig.sound.state().last_code, "");
  EXPECT_EQ(rig.board.files.at("/mb/a.mp3").first, data);
}

TEST(BoardSound, NoSpace) {
  Rig rig;
  rig.board.free_bytes = 10000;
  rig.Run(0.5);
  // Two blocks stay free for the board.
  EXPECT_EQ(rig.sound.Put("a.mp3", Pattern(1809), true), sound_code::kNoSpace);
  EXPECT_EQ(rig.sound.Put("a.mp3", Pattern(1808), true), sound_code::kOk);
  // Version 1 cannot tell before: the write does.
  Rig old(1);
  old.Run(0.5);
  old.board.full = true;
  ASSERT_EQ(old.sound.Put("a.mp3", Pattern(600), true), sound_code::kOk);
  old.Run(1.0);
  EXPECT_EQ(old.sound.state().last_code, sound_code::kNoSpace);
  EXPECT_EQ(old.Seen(kFileService, files::kFnWrite).size(), 1u);
  EXPECT_EQ(rig.sound.Put("big.mp3", Bytes(rig.config.max_file_bytes + 1, 0), true), sound_code::kTooLarge);
}

TEST(BoardSound, RemovesAFileAndItsStagingFile) {
  Rig rig;
  rig.board.files["/mb/a.mp3"] = {{1}, 7};
  rig.board.staging["/mb/a.mp3"] = {1, 2};
  rig.Run(0.5);
  ASSERT_EQ(rig.sound.Remove("a.mp3", true), sound_code::kOk);
  rig.Run(1.0);
  EXPECT_TRUE(rig.board.files.empty());
  EXPECT_TRUE(rig.board.staging.empty());
  EXPECT_TRUE(rig.sound.state().files.empty());
  EXPECT_EQ(rig.sound.state().last_name, "a.mp3");
  EXPECT_EQ(rig.sound.state().last_code, "");
}

TEST(BoardSound, EverySoundSetsItsVolume) {
  Rig rig;
  rig.board.files["/mb/a.mp3"] = {{1}, 7};
  rig.Run(0.5);
  EXPECT_EQ(rig.sound.Play("b.mp3", 40, true), sound_code::kNotFound);
  EXPECT_EQ(rig.sound.Play("a.mp3", 101, true), sound_code::kInvalid);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, true), sound_code::kOk);
  rig.Run(0.1);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, false), sound_code::kOk);
  rig.Run(0.1);
  ASSERT_EQ(rig.sound.Play("a.mp3", 70, true), sound_code::kOk);
  rig.Run(0.1);
  // The same one again too: a key of the cover may have turned the board down since.
  EXPECT_EQ(rig.volumes, (std::vector<uint8_t>{40, 40, 70}));
  const auto plays = rig.Seen(kSoundService, sound::kFnPlayMp3);
  ASSERT_EQ(plays.size(), 3u);
  EXPECT_EQ(FakeBoard::Text(plays[0].params[0].value), "/mb/a.mp3");
  EXPECT_EQ(plays[0].params[1].value, Bytes{1});
  EXPECT_EQ(plays[1].params[1].value, Bytes{0});
  rig.sound.SetServices(std::nullopt, std::nullopt, rig.now);
  rig.sound.SetServices(2, 2, rig.now);
  ASSERT_EQ(rig.sound.Play("a.mp3", 70, true), sound_code::kOk);
  rig.Run(0.5);
  EXPECT_EQ(rig.volumes, (std::vector<uint8_t>{40, 40, 70, 70}));
}

TEST(BoardSound, ToneIsASequenceOfNotes) {
  Rig rig;
  rig.Run(0.5);
  EXPECT_EQ(rig.sound.Tone({}, 50, true), sound_code::kInvalid);
  EXPECT_EQ(rig.sound.Tone({{950, 0}}, 50, true), sound_code::kInvalid);
  EXPECT_EQ(rig.sound.Tone(std::vector<SoundNote>(9, SoundNote{950, 100}), 50, true), sound_code::kInvalid);
  ASSERT_EQ(rig.sound.Tone({{950, 300}, {0, 100}, {950, 300}}, 80, true), sound_code::kOk);
  rig.Run(0.1);
  const auto tones = rig.Seen(kSoundService, sound::kFnPlaySequence);
  ASSERT_EQ(tones.size(), 1u);
  ASSERT_EQ(tones[0].params.size(), 9u);
  EXPECT_EQ(FakeBoard::Text(tones[0].params[0].value), "950:300 0:100 950:300");
  // Wave, volume, unison, detune, attack, decay, preempt, repeat.
  const std::vector<Bytes> rest{{0}, {100}, {1}, {0, 0}, {0}, {0}, {1}, {0, 0}};
  for (size_t i = 0; i < rest.size(); i++) EXPECT_EQ(tones[0].params[i + 1].value, rest[i]) << i;
  EXPECT_EQ(rig.volumes, (std::vector<uint8_t>{80}));
}

TEST(BoardSound, StopDropsWhatWaits) {
  Rig rig;
  rig.board.files["/mb/a.mp3"] = {{1}, 7};
  rig.Run(0.5);
  rig.board.seen.clear();
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, true), sound_code::kOk);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, false), sound_code::kOk);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, false), sound_code::kOk);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, false), sound_code::kOk);
  EXPECT_EQ(rig.sound.Play("a.mp3", 40, false), sound_code::kBusy);
  ASSERT_EQ(rig.sound.Stop(), sound_code::kOk);
  rig.Run(0.2);
  ASSERT_EQ(rig.board.seen.size(), 1u);
  EXPECT_EQ(rig.board.seen[0].function_id, sound::kFnStop);
}

TEST(BoardSound, SoundsDoNotWaitForATransfer) {
  Rig rig(1);
  rig.board.files["/mb/a.mp3"] = {{1}, 7};
  rig.Run(0.5);
  ASSERT_EQ(rig.sound.Put("b.mp3", Pattern(20000), true), sound_code::kOk);
  rig.Run(0.3);
  ASSERT_EQ(rig.sound.Play("a.mp3", 40, true), sound_code::kOk);
  rig.Run(0.05);
  EXPECT_EQ(rig.Seen(kSoundService, sound::kFnPlayMp3).size(), 1u);
  EXPECT_EQ(rig.sound.state().transfer, "b.mp3");
}

TEST(BoardSound, ARestartOfTheServicesEndsTheTransfer) {
  Rig rig;
  rig.Run(0.5);
  ASSERT_EQ(rig.sound.Put("a.mp3", Pattern(20000), true), sound_code::kOk);
  rig.Run(0.2);
  rig.sound.SetServices(std::nullopt, 2, rig.now);
  EXPECT_FALSE(rig.sound.state().available);
  EXPECT_EQ(rig.sound.state().transfer, "");
  EXPECT_EQ(rig.sound.state().last_code, sound_code::kFailed);
  EXPECT_FALSE(rig.sound.Next(rig.now, true));
  rig.sound.SetServices(2, 2, rig.now);
  rig.board.seen.clear();
  rig.Run(0.5);
  EXPECT_TRUE(rig.sound.state().listed);
  EXPECT_EQ(rig.Seen(kFileService, files::kFnList).size(), 1u);
}

TEST(BoardSound, ACallWithoutAnAnswerEndsTheTransfer) {
  Rig rig;
  rig.Run(0.5);
  ASSERT_EQ(rig.sound.Put("a.mp3", Pattern(100), true), sound_code::kOk);
  auto call = rig.sound.Next(rig.now + 1, true);
  ASSERT_TRUE(call);
  EXPECT_EQ(call->call.timeout_s, rig.config.file_timeout_s);
  EXPECT_EQ(call->call.attempts, rig.config.file_attempts);
  rig.sound.OnQueued(77, rig.now + 1);
  // One call at a time.
  EXPECT_FALSE(rig.sound.Next(rig.now + 2, true));
  LinkEvent e;
  e.kind = LinkEvent::Kind::kRpcFailed;
  e.service_id = kFileService;
  e.call_id = 77;
  e.text = "no answer";
  rig.sound.OnResult(e, rig.now + 8);
  EXPECT_EQ(rig.sound.state().last_code, sound_code::kFailed);
  EXPECT_EQ(rig.sound.state().transfer, "");
}

TEST(FirmwareQuiet, WaitsForTheHostTheStandAndTheService) {
  using Step = FirmwareQuiet::Step;
  FirmwareQuiet quiet(6.0);
  // Without a word of the host nothing goes to the board.
  EXPECT_EQ(quiet.Tick(0, true, true, true), Step::kNone);
  quiet.SetWant(FirmwareQuiet::Want::kLeave);
  EXPECT_EQ(quiet.Tick(1, true, true, true), Step::kNone);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  // Driving or mowing: the board would write its flash meanwhile.
  EXPECT_EQ(quiet.Tick(2, false, true, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(3, true, false, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(4, true, true, true), Step::kSend);
}

TEST(FirmwareQuiet, GoesOutOnce) {
  using Step = FirmwareQuiet::Step;
  FirmwareQuiet quiet(6.0);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(quiet.Tick(0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.Tick(0.1, true, false, true), Step::kNone);
  // Moving off meanwhile takes nothing back.
  EXPECT_EQ(quiet.Tick(1.0, false, false, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(2.0, false, true, true), Step::kTaken);
  // The board has them: a restart of the service or of the board sends nothing again.
  EXPECT_EQ(quiet.Tick(3.0, true, false, false), Step::kNone);
  EXPECT_EQ(quiet.Tick(20.0, true, true, true), Step::kNone);
  // Leave sends nothing; the next word that asks for something does.
  quiet.SetWant(FirmwareQuiet::Want::kLeave);
  EXPECT_EQ(quiet.Tick(21.0, true, true, true), Step::kNone);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  EXPECT_EQ(quiet.Tick(22.0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.sent(), FirmwareQuiet::Want::kQuiet);
}

TEST(FirmwareQuiet, OwnBringsTheSoundsBackOnceInTheStand) {
  using Step = FirmwareQuiet::Step;
  FirmwareQuiet quiet(6.0);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(quiet.Tick(0, true, true, true), Step::kSend);
  ASSERT_EQ(quiet.Tick(1.0, true, true, true), Step::kTaken);
  quiet.SetWant(FirmwareQuiet::Want::kOwn);
  EXPECT_EQ(quiet.Tick(2.0, false, true, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(3.0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.sent(), FirmwareQuiet::Want::kOwn);
  EXPECT_EQ(quiet.Tick(4.0, true, true, true), Step::kTaken);
  EXPECT_EQ(quiet.Tick(30.0, true, true, true), Step::kNone);
  // A word that changes while a set is on its way goes out after it.
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(quiet.Tick(31.0, true, true, true), Step::kSend);
  quiet.SetWant(FirmwareQuiet::Want::kOwn);
  EXPECT_EQ(quiet.Tick(31.1, true, false, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(32.0, true, true, true), Step::kTaken);
  EXPECT_EQ(quiet.Tick(33.0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.sent(), FirmwareQuiet::Want::kOwn);
}

TEST(FirmwareQuiet, ARefusalLeavesTheSoundsOfTheFirmware) {
  using Step = FirmwareQuiet::Step;
  FirmwareQuiet quiet(6.0);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(quiet.Tick(0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.Tick(5.9, true, false, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(6.0, true, false, true), Step::kRefused);
  // Not tried again while the host stays with its yes.
  EXPECT_EQ(quiet.Tick(8.0, true, true, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(60.0, true, true, true), Step::kNone);

  FirmwareQuiet unsent(6.0);
  unsent.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(unsent.Tick(0, true, true, true), Step::kSend);
  unsent.NotSent();
  EXPECT_EQ(unsent.Tick(0.1, true, true, true), Step::kNone);
  EXPECT_EQ(unsent.Tick(10.0, true, true, true), Step::kNone);
}

TEST(FirmwareQuiet, ABoardThatWentAwayIsAskedAgain) {
  using Step = FirmwareQuiet::Step;
  FirmwareQuiet quiet(6.0);
  quiet.SetWant(FirmwareQuiet::Want::kQuiet);
  ASSERT_EQ(quiet.Tick(0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.Tick(6.0, true, false, false), Step::kAway);
  EXPECT_EQ(quiet.Tick(7.0, true, false, true), Step::kNone);
  EXPECT_EQ(quiet.Tick(9.0, true, true, true), Step::kSend);
  EXPECT_EQ(quiet.Tick(10.0, true, true, true), Step::kTaken);
}
