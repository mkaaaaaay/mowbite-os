#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

#include "mowbite_sound/player.h"

namespace mowbite_sound {
namespace {

// Keeps what the player writes; each Write may wait until the test lets it go on.
class Recorder : public Output {
 public:
  struct Seen {
    std::mutex mutex;
    std::condition_variable changed;
    std::vector<std::string> opened;
    std::vector<int16_t> samples;
    std::vector<bool> closed_dropped;
    size_t writes = 0;
    // Writes that may go through; unlimited when negative.
    long allowed = -1;
    // The card cannot be opened, or takes no samples.
    bool no_open = false;
    bool no_write = false;
  };

  explicit Recorder(std::shared_ptr<Seen> seen) : seen_(std::move(seen)) {}

  bool Open(const Cue& cue, uint32_t, std::string*) override {
    std::lock_guard<std::mutex> lock(seen_->mutex);
    seen_->opened.push_back(cue.situation);
    seen_->changed.notify_all();
    return !seen_->no_open;
  }
  bool Write(const int16_t* samples, size_t count, std::string*) override {
    std::unique_lock<std::mutex> lock(seen_->mutex);
    seen_->changed.wait_for(lock, std::chrono::seconds(5),
                            [&] { return seen_->allowed < 0 || static_cast<long>(seen_->writes) < seen_->allowed; });
    seen_->samples.insert(seen_->samples.end(), samples, samples + count);
    seen_->writes++;
    seen_->changed.notify_all();
    return !seen_->no_write;
  }
  double Queued() override { return 0; }
  void Close(bool drop) override {
    std::lock_guard<std::mutex> lock(seen_->mutex);
    seen_->closed_dropped.push_back(drop);
    seen_->changed.notify_all();
  }

 private:
  std::shared_ptr<Recorder::Seen> seen_;
};

// Hands out its steps in order, one per Read: samples, 0 for nothing now, -1 for the end; after the last step 0.
class Script : public LiveInput {
 public:
  explicit Script(std::deque<std::vector<int16_t>> steps, bool end = false) : steps_(std::move(steps)), end_(end) {}

  long Read(int16_t* samples, size_t max) override {
    if (steps_.empty()) return end_ ? -1 : 0;
    std::vector<int16_t> step = std::move(steps_.front());
    steps_.pop_front();
    if (step.size() == 1 && step[0] == kNothing) return 0;
    EXPECT_LE(step.size(), max);
    std::copy(step.begin(), step.end(), samples);
    return static_cast<long>(step.size());
  }

  static constexpr int16_t kNothing = -12345;

 private:
  std::deque<std::vector<int16_t>> steps_;
  bool end_;
};

// At 200 samples a second a piece is 10 samples.
constexpr uint32_t kRate = 200;

struct Fixture {
  std::shared_ptr<Recorder::Seen> seen = std::make_shared<Recorder::Seen>();
  Player player{std::make_unique<Recorder>(seen), [](const std::string&) {}};
  std::promise<TalkEnd> end;

  LiveTalk Talk(std::deque<std::vector<int16_t>> steps, bool input_ends = false, double gain = 1.0) {
    LiveTalk talk;
    talk.input = std::make_unique<Script>(std::move(steps), input_ends);
    talk.rate = kRate;
    talk.gain = gain;
    talk.ended = [this](TalkEnd why) { end.set_value(why); };
    return talk;
  }
  TalkEnd Ended() {
    auto future = end.get_future();
    EXPECT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    return future.get();
  }
};

std::vector<int16_t> Ones(size_t n, int16_t value = 1000) {
  return std::vector<int16_t>(n, value);
}

TEST(Player, TellsWhetherTheLastSoundReachedTheSpeaker) {
  Fixture f;
  EXPECT_FALSE(f.player.Failed());
  // An alarm plays without a file.
  const auto failed_after = [&f](bool no_open, bool no_write, bool failed) {
    {
      std::lock_guard<std::mutex> lock(f.seen->mutex);
      f.seen->no_open = no_open;
      f.seen->no_write = no_write;
    }
    f.player.Play({"EMERGENCY", "", 1.0, true, ""});
    for (int i = 0; i < 500 && f.player.Failed() != failed; i++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return f.player.Failed();
  };
  EXPECT_TRUE(failed_after(true, false, true));
  EXPECT_FALSE(failed_after(false, false, false));
  EXPECT_TRUE(failed_after(false, true, true));
}

TEST(PlayerTalk, PlaysWhatComesAndSilenceInItsGaps) {
  Fixture f;
  // A piece of samples, then a step without any, then half a piece.
  f.player.Talk(f.Talk({Ones(10), {Script::kNothing}, {Script::kNothing}, Ones(5)}, true));
  EXPECT_EQ(f.Ended(), TalkEnd::kEnded);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  ASSERT_EQ(f.seen->opened, std::vector<std::string>{"talk"});
  std::vector<int16_t> expected = Ones(10);
  const std::vector<int16_t> gap(10, 0);
  expected.insert(expected.end(), gap.begin(), gap.end());
  std::vector<int16_t> half = Ones(5);
  half.resize(10, 0);
  expected.insert(expected.end(), half.begin(), half.end());
  EXPECT_EQ(f.seen->samples, expected);
  // The end of the input plays out, any other end drops.
  EXPECT_EQ(f.seen->closed_dropped, std::vector<bool>{false});
}

TEST(PlayerTalk, EndsHalfASecondAfterTheLastSamples) {
  Fixture f;
  f.player.Talk(f.Talk({Ones(10)}));
  EXPECT_EQ(f.Ended(), TalkEnd::kLost);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  // The piece heard, then 0.5 s of silence written less the piece that reaches the limit: 10 + 90 samples.
  EXPECT_EQ(f.seen->samples.size(), 100u);
  EXPECT_EQ(f.seen->closed_dropped, std::vector<bool>{true});
}

TEST(PlayerTalk, WaitsLongerForTheFirstSamples) {
  Fixture f;
  f.player.Talk(f.Talk({}));
  EXPECT_EQ(f.Ended(), TalkEnd::kLost);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  // 3 s less the piece that reaches the limit.
  EXPECT_EQ(f.seen->samples.size(), 590u);
}

TEST(PlayerTalk, DropsTheOldestSamplesBeyondTheBuffer) {
  Fixture f;
  // 0.5 s at once: only the newest 0.2 s (40 samples) are kept.
  std::vector<int16_t> burst;
  for (int16_t i = 0; i < 100; ++i) burst.push_back(i);
  f.player.Talk(f.Talk({{burst.begin(), burst.begin() + 10}, {burst.begin() + 10, burst.begin() + 20},
                        {burst.begin() + 20, burst.begin() + 30}, {burst.begin() + 30, burst.begin() + 40},
                        {burst.begin() + 40, burst.begin() + 50}, {burst.begin() + 50, burst.begin() + 60},
                        {burst.begin() + 60, burst.begin() + 70}, {burst.begin() + 70, burst.begin() + 80},
                        {burst.begin() + 80, burst.begin() + 90}, {burst.begin() + 90, burst.end()}},
                       true));
  EXPECT_EQ(f.Ended(), TalkEnd::kEnded);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  EXPECT_EQ(f.seen->samples, std::vector<int16_t>(burst.begin() + 60, burst.end()));
}

TEST(PlayerTalk, TheGainScalesAndNothingGoesBeyondTheRange) {
  Fixture f;
  f.player.Talk(f.Talk({{32767, -32768, 1000, -1000, 3, 0, 0, 0, 0, 0}}, true, 0.5));
  EXPECT_EQ(f.Ended(), TalkEnd::kEnded);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  EXPECT_EQ(f.seen->samples, (std::vector<int16_t>{16384, -16384, 500, -500, 2, 0, 0, 0, 0, 0}));
}

TEST(PlayerTalk, EndsAtItsLongestTime) {
  Fixture f;
  LiveTalk talk = f.Talk(std::deque<std::vector<int16_t>>(100, Ones(10)));
  talk.max_s = 0.25;
  f.player.Talk(std::move(talk));
  EXPECT_EQ(f.Ended(), TalkEnd::kTime);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  EXPECT_EQ(f.seen->samples.size(), 50u);
}

TEST(PlayerTalk, ACueEndsTheTalkWithinAPieceAndPlaysAfterIt) {
  Fixture f;
  f.seen->allowed = 3;
  f.player.Talk(f.Talk(std::deque<std::vector<int16_t>>(100, Ones(10))));
  {
    std::unique_lock<std::mutex> lock(f.seen->mutex);
    ASSERT_TRUE(f.seen->changed.wait_for(lock, std::chrono::seconds(5), [&] { return f.seen->writes == 3; }));
  }
  // The cue has no file: nothing plays, but the talk is over before it.
  f.player.Play(Cue{"EMERGENCY", "", 1.0, false, ""});
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = -1;
    f.seen->changed.notify_all();
  }
  EXPECT_EQ(f.Ended(), TalkEnd::kCue);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  // The write that waited when the cue came is the last one.
  EXPECT_LE(f.seen->writes, 4u);
  EXPECT_EQ(f.seen->closed_dropped, std::vector<bool>{true});
}

TEST(PlayerTalk, ASecondTalkReplacesTheFirst) {
  Fixture f;
  f.seen->allowed = 0;
  f.player.Talk(f.Talk({Ones(10)}));
  {
    std::unique_lock<std::mutex> lock(f.seen->mutex);
    ASSERT_TRUE(f.seen->changed.wait_for(lock, std::chrono::seconds(5), [&] { return f.seen->opened.size() == 1; }));
  }
  std::promise<TalkEnd> second_end;
  LiveTalk second = f.Talk({Ones(10)}, true);
  second.ended = [&](TalkEnd why) { second_end.set_value(why); };
  f.player.Talk(std::move(second));
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = -1;
    f.seen->changed.notify_all();
  }
  EXPECT_EQ(f.Ended(), TalkEnd::kStopped);
  EXPECT_EQ(second_end.get_future().get(), TalkEnd::kEnded);
}

TEST(PlayerTalk, ATalkWaitsBehindACueAndAnotherCueDropsIt) {
  Fixture f;
  f.seen->allowed = 0;
  // An alarm without a file plays the alarm tone; it holds at its first write.
  f.player.Play(Cue{"EMERGENCY", "", 1.0, true, ""});
  {
    std::unique_lock<std::mutex> lock(f.seen->mutex);
    ASSERT_TRUE(f.seen->changed.wait_for(lock, std::chrono::seconds(5), [&] { return f.seen->opened.size() == 1; }));
  }
  f.player.Talk(f.Talk({Ones(10)}, true));
  f.player.Play(Cue{"DOCKING_START", "", 1.0, false, ""});
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = -1;
    f.seen->changed.notify_all();
  }
  EXPECT_EQ(f.Ended(), TalkEnd::kCue);

  std::promise<TalkEnd> next_end;
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = static_cast<long>(f.seen->writes);
  }
  f.player.Play(Cue{"EMERGENCY", "", 1.0, true, ""});
  LiveTalk next = f.Talk({Ones(10)}, true);
  next.ended = [&](TalkEnd why) { next_end.set_value(why); };
  f.player.Talk(std::move(next));
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = -1;
    f.seen->changed.notify_all();
  }
  EXPECT_EQ(next_end.get_future().get(), TalkEnd::kEnded);
  std::lock_guard<std::mutex> lock(f.seen->mutex);
  EXPECT_EQ(f.seen->opened, (std::vector<std::string>{"EMERGENCY", "EMERGENCY", "talk"}));
}

TEST(PlayerTalk, EndTalkStopsIt) {
  Fixture f;
  f.seen->allowed = 0;
  f.player.Talk(f.Talk(std::deque<std::vector<int16_t>>(100, Ones(10))));
  {
    std::unique_lock<std::mutex> lock(f.seen->mutex);
    ASSERT_TRUE(f.seen->changed.wait_for(lock, std::chrono::seconds(5), [&] { return f.seen->opened.size() == 1; }));
  }
  f.player.EndTalk();
  {
    std::lock_guard<std::mutex> lock(f.seen->mutex);
    f.seen->allowed = -1;
    f.seen->changed.notify_all();
  }
  EXPECT_EQ(f.Ended(), TalkEnd::kStopped);
}

TEST(PlayerTalk, TheDestructorEndsATalk) {
  auto seen = std::make_shared<Recorder::Seen>();
  std::promise<TalkEnd> end;
  {
    Player player(std::make_unique<Recorder>(seen), [](const std::string&) {});
    LiveTalk talk;
    talk.input = std::make_unique<Script>(std::deque<std::vector<int16_t>>{});
    talk.rate = kRate;
    talk.gain = 1;
    talk.ended = [&](TalkEnd why) { end.set_value(why); };
    player.Talk(std::move(talk));
  }
  EXPECT_EQ(end.get_future().get(), TalkEnd::kStopped);
}

TEST(FdInput, ReadsSamplesAcrossHalfOnesAndTellsTheEnd) {
  int fds[2];
  ASSERT_EQ(::pipe(fds), 0);
  auto input = MakeFdInput(fds[0]);
  int16_t got[8] = {};
  EXPECT_EQ(input->Read(got, 8), 0);
  const int16_t sent[3] = {1, -2, 300};
  const char* bytes = reinterpret_cast<const char*>(sent);
  ASSERT_EQ(::write(fds[1], bytes, 3), 3);
  EXPECT_EQ(input->Read(got, 8), 1);
  EXPECT_EQ(got[0], 1);
  ASSERT_EQ(::write(fds[1], bytes + 3, 3), 3);
  EXPECT_EQ(input->Read(got, 8), 2);
  EXPECT_EQ(got[0], -2);
  EXPECT_EQ(got[1], 300);
  ::close(fds[1]);
  EXPECT_EQ(input->Read(got, 8), -1);
  EXPECT_EQ(input->Read(got, 8), -1);
}

}  // namespace
}  // namespace mowbite_sound
