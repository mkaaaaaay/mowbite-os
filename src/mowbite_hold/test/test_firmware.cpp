#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "mowbite_hold/firmware.h"

namespace mowbite_hold {
namespace {

class FirmwareDir : public ::testing::Test {
 protected:
  void SetUp() override {
    char pattern[] = "/tmp/mowbite_firmware_XXXXXX";
    ASSERT_NE(::mkdtemp(pattern), nullptr);
    dir_ = pattern;
    path_ = dir_ + "/" + kFirmwareHoldFile;
  }
  void TearDown() override {
    std::filesystem::permissions(dir_, std::filesystem::perms::owner_all, std::filesystem::perm_options::add);
    std::filesystem::remove_all(dir_);
  }
  void Put(const std::string& text) {
    std::ofstream(path_ + ".new") << text;
    std::filesystem::rename(path_ + ".new", path_);
  }
  std::string dir_;
  std::string path_;
};

TEST_F(FirmwareDir, ClosedWhileTheFileIsThere) {
  FirmwareHoldWatch watch(path_);
  EXPECT_FALSE(watch.Poll().closed);
  Put(R"({"id": "ab12", "board": "cutter", "to": "0.6.36", "since": 1})");
  EXPECT_TRUE(watch.Poll().closed);
  EXPECT_FALSE(watch.last().unreadable);
  EXPECT_EQ(watch.last().id, "ab12");
  EXPECT_EQ(watch.last().board, "cutter");
  // No time limit and no release: only the end of the file opens it.
  for (int i = 0; i < 5; i++) EXPECT_TRUE(watch.Poll().closed);
  std::filesystem::remove(path_);
  EXPECT_FALSE(watch.Poll().closed);
}

TEST_F(FirmwareDir, WhateverIsInTheFileItIsClosed) {
  FirmwareHoldWatch watch(path_);
  for (const char* text : {"", "{", "[]", "null", "{}", R"({"board": "cutter"})", R"({"id": 7})", R"({"id": ""})"}) {
    Put(text);
    EXPECT_TRUE(watch.Poll().closed) << text;
    EXPECT_TRUE(watch.last().unreadable) << text;
    EXPECT_EQ(watch.last().id, "") << text;
  }
  Put(std::string(1 << 20, ' '));
  EXPECT_TRUE(watch.Poll().closed);
  std::filesystem::remove(path_);
  std::filesystem::create_directory(path_);
  EXPECT_TRUE(watch.Poll().closed);
}

TEST_F(FirmwareDir, ABoardNobodyKnowsClosesToo) {
  Put(R"({"id": "ab12", "board": null})");
  FirmwareHoldWatch watch(path_);
  EXPECT_TRUE(watch.Poll().closed);
  EXPECT_FALSE(watch.last().unreadable);
  EXPECT_EQ(watch.last().board, "");
}

TEST_F(FirmwareDir, ANewIdIsSeen) {
  Put(R"({"id": "ab12", "board": "cutter"})");
  FirmwareHoldWatch watch(path_);
  EXPECT_EQ(watch.Poll().id, "ab12");
  Put(R"({"id": "cd34", "board": "cutter"})");
  EXPECT_EQ(watch.Poll().id, "cd34");
}

TEST_F(FirmwareDir, AFolderThatCannotBeLookedIntoCloses) {
  if (::geteuid() == 0) GTEST_SKIP() << "root looks into every folder";
  Put(R"({"id": "ab12"})");
  FirmwareHoldWatch watch(path_);
  ASSERT_EQ(::chmod(dir_.c_str(), 0), 0);
  EXPECT_TRUE(watch.Poll().closed);
  EXPECT_TRUE(watch.last().unreadable);
  // Readable again: its id counts from the next poll on.
  ASSERT_EQ(::chmod(dir_.c_str(), 0700), 0);
  EXPECT_FALSE(watch.Poll().unreadable);
  EXPECT_EQ(watch.last().id, "ab12");
}

TEST(FirmwareHoldWatch, WithoutAPathNeverClosed) {
  FirmwareHoldWatch watch("");
  EXPECT_FALSE(watch.Poll().closed);
}

}  // namespace
}  // namespace mowbite_hold
