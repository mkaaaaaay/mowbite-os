#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>

#include "mowbite_journal/format.h"
#include "mowbite_journal/journal.h"
#include "mowbite_journal/reader.h"
#include "mowbite_journal/replay.h"
#include "mowbite_journal/run_index.h"

namespace fs = std::filesystem;

namespace mowbite_journal {
namespace {

void Wait(double seconds) {
  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

class RunIndexTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("run_index_test_" + std::to_string(getpid()) + "_" +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    options_.dir = dir_.string();
    options_.platform = "sim";
    options_.reserve_mb = 0;
    options_.flush_s = 0.05;
  }
  void TearDown() override {
    fs::remove_all(dir_);
  }

  // Records for the given time into a journal of its own; the journal is open for the whole time.
  static void Feed(Journal& journal, double seconds) {
    const uint16_t stream = journal.Define({{"name", "feed"}, {"kind", "raw"}});
    const uint8_t bytes[] = {1, 2, 3, 4};
    for (int i = 0; i < static_cast<int>(seconds / 0.02); ++i) {
      journal.Append(stream, kRawBytes, bytes, sizeof(bytes));
      Wait(0.02);
    }
  }

  // Records until the run has at least `segments` files, for 5 s at most: a busy machine flushes late.
  static void FeedUntil(Journal& journal, const std::string& run, size_t segments) {
    for (int i = 0; i < 25; ++i) {
      Feed(journal, 0.2);
      const auto files = std::distance(fs::directory_iterator(run), fs::directory_iterator());
      if (static_cast<size_t>(files) >= segments + 1) return;
    }
  }

  // A run that ended, with its folder, and with at least `segments` segments if given.
  std::string Finished(double seconds, size_t segments = 0) {
    std::string error;
    auto journal = Journal::Create(options_, &error);
    EXPECT_TRUE(journal) << error;
    if (!journal) return {};
    const std::string run = journal->GetStats().run_dir;
    Feed(*journal, seconds);
    if (segments > 0) FeedUntil(*journal, run, segments);
    return run;
  }

  fs::path dir_;
  Options options_;
};

TEST_F(RunIndexTest, AFinishedRunWithTwoSegments) {
  options_.segment_s = 0.15;
  const std::string run = Finished(0.6, 2);
  const auto runs = InspectRuns(dir_.string(), true);
  ASSERT_EQ(runs.size(), 1u);
  const RunInfo& info = runs[0];
  EXPECT_EQ(info.dir, run);
  EXPECT_EQ(info.name, fs::path(run).filename().string());
  EXPECT_FALSE(info.active);
  EXPECT_TRUE(info.ended);
  EXPECT_EQ(info.end_reason, kEndExit);
  EXPECT_EQ(info.pid, getpid());
  EXPECT_FALSE(info.process.empty());
  EXPECT_FALSE(info.boot_id.empty());
  EXPECT_EQ(info.platform, "sim");
  EXPECT_FALSE(info.revision.empty());
  EXPECT_FALSE(info.image.empty());
  EXPECT_TRUE(info.missing.empty()) << info.missing;
  EXPECT_TRUE(info.problem.empty()) << info.problem;
  ASSERT_GE(info.segments.size(), 2u);
  for (size_t i = 0; i < info.segments.size(); ++i) {
    const SegmentInfo& segment = info.segments[i];
    EXPECT_EQ(segment.index, i);
    EXPECT_TRUE(segment.closed) << i;
    EXPECT_GT(segment.start_ns, 0);
    EXPECT_EQ(segment.start_utc.size(), 20u) << segment.start_utc;
    EXPECT_EQ(segment.bytes, fs::file_size(segment.path));
    if (i > 0) {
      EXPECT_GT(segment.start_ns, info.segments[i - 1].start_ns);
    }
  }
  // The run is over: it ends with its last record, not now.
  EXPECT_GT(info.end_ns, info.segments.back().start_ns);
  EXPECT_LT(info.end_ns, MonotonicNs());
}

TEST_F(RunIndexTest, WithoutTheEndOnlyHeadsAreRead) {
  options_.segment_s = 0.15;
  const std::string run = Finished(0.6, 2);
  const RunInfo info = InspectRun(run, false);
  ASSERT_GE(info.segments.size(), 2u);
  EXPECT_FALSE(info.ended);
  EXPECT_TRUE(info.end_reason.empty());
  EXPECT_TRUE(info.segments.front().closed);
  EXPECT_FALSE(info.segments.back().closed);
  EXPECT_TRUE(info.problem.empty()) << info.problem;
}

TEST_F(RunIndexTest, ARunningJournalIsActiveAndHasNotEnded) {
  std::string error;
  auto journal = Journal::Create(options_, &error);
  ASSERT_TRUE(journal) << error;
  const std::string run = journal->GetStats().run_dir;
  Feed(*journal, 0.3);
  const RunInfo running = InspectRun(run, true);
  EXPECT_TRUE(running.active);
  EXPECT_FALSE(running.ended);
  ASSERT_EQ(running.segments.size(), 1u);
  EXPECT_FALSE(running.segments[0].closed);
  EXPECT_EQ(running.pid, getpid());
  EXPECT_TRUE(running.problem.empty()) << running.problem;
  EXPECT_EQ(running.end_ns, 0);
  journal.reset();
  const RunInfo done = InspectRun(run, true);
  EXPECT_FALSE(done.active);
  EXPECT_TRUE(done.ended);
  EXPECT_TRUE(done.segments[0].closed);
  EXPECT_GT(done.end_ns, done.segments[0].start_ns);
}

// The last record of a segment from its last whole block; a block cut off at the end is left out.
TEST_F(RunIndexTest, TheLastRecordComesFromTheLastWholeBlock) {
  const std::string run = Finished(0.4);
  const RunInfo info = InspectRun(run, false);
  ASSERT_EQ(info.segments.size(), 1u);
  const std::string path = info.segments[0].path;
  Segment segment;
  std::string error;
  ASSERT_TRUE(ReadSegment(path, &segment, &error)) << error;
  ASSERT_FALSE(segment.records.empty());
  int64_t last = 0;
  ASSERT_TRUE(ReadSegmentLastNs(path, &last, &error)) << error;
  EXPECT_EQ(last, segment.records.back().t_ns);
  const std::string cut = (dir_ / "cut.mbj").string();
  fs::copy_file(path, cut);
  fs::resize_file(cut, fs::file_size(cut) - 3);
  int64_t before = 0;
  ASSERT_TRUE(ReadSegmentLastNs(cut, &before, &error)) << error;
  EXPECT_LT(before, last);
  fs::resize_file(cut, kFileHeaderSize + 4);
  EXPECT_FALSE(ReadSegmentLastNs(cut, &before, &error));
}

// A copy of a window keeps the records of that time and the journal's own, and leaves out segments without any.
TEST_F(RunIndexTest, ACopyOfAWindowKeepsOnlyItsTime) {
  options_.segment_s = 0.15;
  const std::string run = Finished(0.9, 4);
  const RunFiles files = ListRun(run);
  ASSERT_GE(files.segments.size(), 4u);
  std::vector<int64_t> times;
  for (const std::string& path : files.segments) {
    Segment segment;
    std::string error;
    ASSERT_TRUE(ReadSegment(path, &segment, &error)) << error;
    for (const Record& record : segment.records) {
      if (record.stream != kJournalStream) times.push_back(record.t_ns);
    }
  }
  ASSERT_GE(times.size(), 20u);
  const int64_t from = times[times.size() / 3], to = times[times.size() / 2];
  const size_t inside = std::count_if(times.begin(), times.end(), [&](int64_t t) { return t >= from && t <= to; });
  for (const bool anonymous : {false, true}) {
    const std::string copy = (dir_ / (anonymous ? "anon" : "cut")).string();
    const AnonymizeOptions anonymize;
    std::string error;
    ASSERT_TRUE(CopyRun(run, copy, ReplayRegistry{}, anonymous ? &anonymize : nullptr, from, to, &error)) << error;
    const RunFiles copied = ListRun(copy);
    EXPECT_LT(copied.segments.size(), files.segments.size());
    size_t kept = 0;
    for (const std::string& path : copied.segments) {
      json head;
      EXPECT_TRUE(ReadSegmentHead(path, &head, &error)) << error;
      Segment segment;
      ASSERT_TRUE(ReadSegment(path, &segment, &error)) << error;
      for (const Record& record : segment.records) {
        if (record.stream == kJournalStream) continue;
        EXPECT_GE(record.t_ns, from);
        EXPECT_LE(record.t_ns, to);
        // Raw bytes are zeros without the place.
        EXPECT_EQ(record.data[0] == 0, anonymous);
        ++kept;
      }
    }
    EXPECT_EQ(kept, inside) << anonymous;
  }
}

TEST_F(RunIndexTest, AnotherProbeAtTheSameTimeLeavesAFinishedRunInactive) {
  const std::string run = Finished(0.1);
  ASSERT_FALSE(run.empty());
  const int probe = open((run + "/lock").c_str(), O_RDONLY | O_CLOEXEC);
  ASSERT_GE(probe, 0);
  ASSERT_EQ(flock(probe, LOCK_SH | LOCK_NB), 0);
  EXPECT_FALSE(RunActive(run));
  close(probe);
}

TEST_F(RunIndexTest, ARotationIsNoEndOfTheProcess) {
  options_.segment_s = 0.15;
  const std::string run = Finished(0.6, 2);
  // Without the last segment, the one before ends with its rotation.
  RunInfo info = InspectRun(run, false);
  ASSERT_GE(info.segments.size(), 2u);
  fs::remove(info.segments.back().path);
  info = InspectRun(run, true);
  EXPECT_TRUE(info.segments.back().closed);
  EXPECT_FALSE(info.ended);
  EXPECT_EQ(info.end_reason, kEndRotate);
}

TEST_F(RunIndexTest, CutOffAndBrokenFilesAreProblemsNotCrashes) {
  options_.segment_s = 0.15;
  const std::string run = Finished(0.6, 2);
  RunInfo info = InspectRun(run, false);
  ASSERT_GE(info.segments.size(), 2u);
  const std::string last = info.segments.back().path;
  fs::resize_file(last, fs::file_size(last) - 5);
  info = InspectRun(run, true);
  EXPECT_FALSE(info.ended);
  EXPECT_FALSE(info.segments.back().closed);
  EXPECT_NE(info.problem.find("cut off in a block"), std::string::npos) << info.problem;

  // A first segment cut off in its head: the run takes its fields from the next one.
  fs::resize_file(info.segments.front().path, 20);
  info = InspectRun(run, true);
  EXPECT_NE(info.problem.find("000000.mbj"), std::string::npos) << info.problem;
  EXPECT_EQ(info.pid, getpid());
  EXPECT_EQ(info.segments.front().start_ns, 0);

  // A block header that claims 4 GB, a file of text and an empty file.
  {
    std::ofstream bad(fs::path(run) / "000000.mbj", std::ios::binary | std::ios::trunc);
    const uint32_t header[] = {0xFFFFFFFFu, 16u, 0x12345678u, 0x12345678u, 0x12345678u, 0x12345678u};
    bad.write(kMagic, 4);
    bad.write(reinterpret_cast<const char*>(&kFormatVersion), 4);
    bad.write(reinterpret_cast<const char*>(header), sizeof(header));
  }
  std::ofstream(fs::path(run) / "000090.mbj") << "no journal";
  std::ofstream(fs::path(run) / "000091.mbj");
  info = InspectRun(run, true);
  EXPECT_FALSE(info.ended);
  EXPECT_NE(info.problem.find("000000.mbj: broken first block"), std::string::npos) << info.problem;
  EXPECT_NE(info.problem.find("000090.mbj: no journal segment"), std::string::npos) << info.problem;
  EXPECT_NE(info.problem.find("000091.mbj"), std::string::npos) << info.problem;

  Segment segment;
  std::string error;
  ASSERT_TRUE(ReadSegment((fs::path(run) / "000000.mbj").string(), &segment, &error)) << error;
  EXPECT_NE(segment.problem.find("broken block"), std::string::npos) << segment.problem;
}

TEST_F(RunIndexTest, FoldersThatAreNoRunsAreSkipped) {
  const std::string run = Finished(0.2);
  fs::create_directories(dir_ / "incidents" / "x");
  fs::copy_file(fs::path(run) / "000000.mbj", dir_ / "incidents" / "000000.mbj");
  fs::copy_file(fs::path(run) / "000000.mbj", dir_ / "incidents" / "x" / "000000.mbj");
  fs::create_directories(dir_ / "20260101T000000Z_empty_1");
  const auto runs = InspectRuns(dir_.string(), false);
  ASSERT_EQ(runs.size(), 1u);
  EXPECT_EQ(runs[0].dir, run);
}

TEST_F(RunIndexTest, InspectSegmentReadsHeadAndSize) {
  const std::string run = Finished(0.2);
  SegmentInfo info;
  std::string error;
  ASSERT_TRUE(InspectSegment(run + "/000000.mbj", &info, &error)) << error;
  EXPECT_EQ(info.index, 0u);
  EXPECT_GT(info.start_ns, 0);
  EXPECT_EQ(info.bytes, fs::file_size(run + "/000000.mbj"));
  std::ofstream(fs::path(run) / "000007.mbj") << "short";
  EXPECT_FALSE(InspectSegment(run + "/000007.mbj", &info, &error));
  EXPECT_EQ(info.index, 7u);
  EXPECT_EQ(info.bytes, 5u);
}

TEST_F(RunIndexTest, TheIndexReadsWhatNoLongerChangesOnce) {
  options_.segment_s = 0.15;
  RunIndex index(dir_.string());
  std::string error;
  auto journal = Journal::Create(options_, &error);
  ASSERT_TRUE(journal) << error;
  const std::string run = journal->GetStats().run_dir;
  FeedUntil(*journal, run, 2);
  const size_t first = index.Refresh(true).at(0).segments.size();
  EXPECT_GE(first, 2u);
  EXPECT_EQ(index.heads_read(), first);
  EXPECT_TRUE(index.Refresh(true).at(0).active);

  FeedUntil(*journal, run, first + 1);
  uint64_t heads = index.heads_read();
  const size_t second = index.Refresh(true).at(0).segments.size();
  EXPECT_GT(second, first);
  // The new segments, and the open one again only if its head was not written yet.
  EXPECT_GE(index.heads_read() - heads, second - first);
  EXPECT_LE(index.heads_read() - heads, second - first + 1);

  journal.reset();
  index.Refresh(true);
  heads = index.heads_read();
  const RunInfo done = index.Refresh(true).at(0);
  EXPECT_FALSE(done.active);
  EXPECT_TRUE(done.ended);
  EXPECT_TRUE(done.segments.back().closed);
  EXPECT_TRUE(done.problem.empty()) << done.problem;
  EXPECT_EQ(index.heads_read(), heads);
  EXPECT_EQ(index.ends_read(), 1u);
  for (const auto& segment : done.segments) EXPECT_EQ(segment.bytes, fs::file_size(segment.path));

  // Another run appears and goes again.
  const fs::path copy = dir_ / "20260101T000000Z_copy_1";
  fs::copy(run, copy);
  heads = index.heads_read();
  const auto& both = index.Refresh(true);
  ASSERT_EQ(both.size(), 2u);
  EXPECT_EQ(both[0].dir, copy.string());
  EXPECT_TRUE(both[0].ended);
  EXPECT_EQ(index.heads_read() - heads, both[0].segments.size());
  EXPECT_EQ(index.ends_read(), 2u);
  fs::remove_all(copy);
  const auto& one = index.Refresh(true);
  ASSERT_EQ(one.size(), 1u);
  EXPECT_EQ(one[0].dir, run);
  EXPECT_EQ(index.ends_read(), 2u);
}

}  // namespace
}  // namespace mowbite_journal
