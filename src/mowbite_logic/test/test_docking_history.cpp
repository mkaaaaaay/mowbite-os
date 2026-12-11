#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include "mowbite_logic/docking_history.h"

using namespace mowbite_logic;

namespace {

void AddTry(DockingHistory& history, int n, size_t padding = 0) {
  history.Begin(json{{"try", n}, {"pad", std::string(padding, 'x')}});
  history.End("docked", "");
}

}  // namespace

TEST(DockingHistory, KeepsTheNewestFiftyTries) {
  DockingHistory history;
  for (int n = 1; n <= 55; ++n) AddTry(history, n);
  ASSERT_EQ(history.tries().size(), DockingHistory::kMaxTries);
  EXPECT_EQ(history.tries().front()["try"], 6);
  EXPECT_EQ(history.tries().back()["try"], 55);
  EXPECT_EQ(history.version(), 55u);
}

TEST(DockingHistory, KeepsTheFileWithinItsBytes) {
  DockingHistory history;
  for (int n = 1; n <= 30; ++n) AddTry(history, n, 20000);
  EXPECT_LE(history.Text().size(), DockingHistory::kMaxBytes);
  EXPECT_GT(history.Text().size(), DockingHistory::kMaxBytes - 2 * 20100);
  EXPECT_EQ(history.tries().back()["try"], 30);
  // One try larger than the file is not kept.
  AddTry(history, 31, DockingHistory::kMaxBytes);
  EXPECT_TRUE(history.tries().empty());
  EXPECT_EQ(history.Text(), "");
}

TEST(DockingHistory, EndWithoutAnOpenTryChangesNothing) {
  DockingHistory history;
  history.End("failed", "dock_failed");
  EXPECT_TRUE(history.tries().empty());
  EXPECT_EQ(history.version(), 0u);
  history.Begin(json{{"try", 1}});
  ASSERT_TRUE(history.current());
  history.End("failed", "dock_failed");
  EXPECT_FALSE(history.current());
  EXPECT_EQ(history.tries().back()["reason"], "dock_failed");
  EXPECT_EQ(history.tries().back()["result"], "failed");
}

TEST(DockingHistory, TheFileGoesBackAndForth) {
  DockingHistory history;
  for (int n = 1; n <= 3; ++n) AddTry(history, n);
  const std::string text = history.Text();
  EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 3);
  // Lines that are no object are left out: a broken last line after a power cut, an array.
  const json tries = ParseDockingHistory(text + "[1]\n{\"try\": 4, \"res");
  ASSERT_EQ(tries.size(), 3u);
  DockingHistory restored;
  restored.Begin(json{{"try", 9}});
  restored.Restore(tries);
  EXPECT_EQ(restored.Text(), text);
  EXPECT_TRUE(restored.current()) << "the try on its way stays";
  restored.Restore(json::array());
  EXPECT_TRUE(restored.tries().empty());
}

TEST(DockingHistory, ATooLongFileKeepsItsNewestTries) {
  json tries = json::array();
  for (int n = 1; n <= 60; ++n) tries.push_back(json{{"try", n}});
  DockingHistory history;
  history.Restore(tries);
  ASSERT_EQ(history.tries().size(), DockingHistory::kMaxTries);
  EXPECT_EQ(history.tries().front()["try"], 11);
}
