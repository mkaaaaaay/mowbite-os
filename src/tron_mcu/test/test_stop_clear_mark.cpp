#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <fcntl.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "tron_mcu/stop_clear_mark.h"

using tron::StopClearMark;

namespace {

class StopClearMarkTest : public ::testing::Test {
 protected:
  void SetUp() override {
    char pattern[] = "/tmp/tron_mark_XXXXXX";
    ASSERT_NE(mkdtemp(pattern), nullptr);
    dir_ = pattern;
  }
  void TearDown() override {
    unlink((dir_ + "/stop-clear-mark").c_str());
    unlink((dir_ + "/file").c_str());
    rmdir(dir_.c_str());
  }

  std::string dir_;
  std::string error_;
};

TEST_F(StopClearMarkTest, WrittenItIsPresentRemovedItIsAbsent) {
  StopClearMark mark(dir_ + "/stop-clear-mark");
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kAbsent);
  ASSERT_TRUE(mark.Write(error_)) << error_;
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kPresent);
  std::ifstream in(mark.path());
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_EQ(text.str(), "STOP cleared on the MCU during an open emergency\n");
  // Written again it stays one file.
  ASSERT_TRUE(mark.Write(error_)) << error_;
  ASSERT_TRUE(mark.Remove(error_)) << error_;
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kAbsent);
  // Gone already counts as removed.
  EXPECT_TRUE(mark.Remove(error_)) << error_;
}

TEST_F(StopClearMarkTest, AnUnreadablePlaceIsUnknownAndCannotBeWritten) {
  std::ofstream(dir_ + "/file") << "x";
  StopClearMark mark(dir_ + "/file/stop-clear-mark");
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kUnknown);
  EXPECT_NE(error_.find("lstat"), std::string::npos);
  EXPECT_FALSE(mark.Write(error_));
}

TEST_F(StopClearMarkTest, AMissingDirectoryIsAbsentAndCannotBeWritten) {
  StopClearMark mark(dir_ + "/missing/stop-clear-mark");
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kAbsent);
  EXPECT_FALSE(mark.Write(error_));
  EXPECT_NE(error_.find("open"), std::string::npos);
}

using tron::StopClearMarkThread;
using Job = StopClearMarkThread::Job;

// Waits up to a second for what the mark thread has to do.
template <typename Pred>
bool Soon(Pred pred) {
  for (int i = 0; i < 200 && !pred(); i++) usleep(5000);
  return pred();
}

TEST_F(StopClearMarkTest, TheThreadWritesAndRemovesWhatIsWantedAndTellsTheOutcome) {
  StopClearMark mark(dir_ + "/stop-clear-mark");
  std::atomic<Job> wanted{Job::kNone};
  std::atomic<int> written{0};
  std::atomic<int> removed{0};
  StopClearMarkThread thread(
      mark, std::chrono::milliseconds(2), [&wanted] { return wanted.exchange(Job::kNone); },
      [&](Job job, bool ok, const std::string&) {
        if (ok) ++(job == Job::kWrite ? written : removed);
      });
  usleep(20000);
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kAbsent);
  wanted = Job::kWrite;
  ASSERT_TRUE(Soon([&written] { return written == 1; }));
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kPresent);
  wanted = Job::kRemove;
  ASSERT_TRUE(Soon([&removed] { return removed == 1; }));
  EXPECT_EQ(mark.Check(error_), StopClearMark::State::kAbsent);
  EXPECT_TRUE(thread.Stop(1.0));
}

TEST_F(StopClearMarkTest, AFailedJobIsToldWithItsError) {
  StopClearMark mark(dir_ + "/missing/stop-clear-mark");
  std::atomic<bool> first{true};
  std::atomic<int> failed{0};
  std::string error;
  StopClearMarkThread thread(
      mark, std::chrono::milliseconds(2), [&first] { return first.exchange(false) ? Job::kWrite : Job::kNone; },
      [&](Job, bool ok, const std::string& text) {
        error = text;
        if (!ok) ++failed;
      });
  ASSERT_TRUE(Soon([&failed] { return failed == 1; }));
  EXPECT_TRUE(thread.Stop(1.0));
  EXPECT_NE(error.find("open"), std::string::npos);
}

// Full analysis 2, os02-b F13: a write that hangs on the disk is left behind and never calls its owner again.
TEST_F(StopClearMarkTest, AThreadLeftBehindOnAHangingWriteCallsNothingAnyMore) {
  // Opening a FIFO for writing hangs until someone reads it.
  const std::string fifo = dir_ + "/stop-clear-mark";
  ASSERT_EQ(mkfifo(fifo.c_str(), 0600), 0);
  std::atomic<int> asked{0};
  std::atomic<int> done{0};
  auto thread = std::make_unique<StopClearMarkThread>(
      StopClearMark(fifo), std::chrono::milliseconds(2),
      [&asked] {
        ++asked;
        return Job::kWrite;
      },
      [&done](Job, bool, const std::string&) { ++done; });
  ASSERT_TRUE(Soon([&asked] { return asked == 1; }));
  usleep(20000);
  EXPECT_FALSE(thread->Stop(0.05));
  thread.reset();
  // The write goes on and ends.
  const int reader = open(fifo.c_str(), O_RDONLY | O_NONBLOCK);
  ASSERT_GE(reader, 0);
  usleep(200000);
  close(reader);
  EXPECT_EQ(asked, 1);
  EXPECT_EQ(done, 0);
}

TEST_F(StopClearMarkTest, StoppedWhileIdleTheThreadEndsAtOnce) {
  std::atomic<int> asked{0};
  StopClearMarkThread thread(
      StopClearMark(dir_ + "/stop-clear-mark"), std::chrono::milliseconds(2),
      [&asked] {
        ++asked;
        return Job::kNone;
      },
      [](Job, bool, const std::string&) {});
  ASSERT_TRUE(Soon([&asked] { return asked > 2; }));
  EXPECT_TRUE(thread.Stop(0));
  const int before = asked;
  usleep(20000);
  EXPECT_EQ(asked, before);
}

}  // namespace
