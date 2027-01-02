#include <gtest/gtest.h>

#include <set>
#include <string>
#include <vector>

#include "mowbite_bridge/marks.h"

namespace mowbite_bridge {

using Verdict = Marks::Verdict;

TEST(Marks, GoodForTenSecondsWithTheCountOfItsState) {
  Marks marks("run");
  const std::string first = marks.Give(100, 3);
  const std::string second = marks.Give(101, 4);
  EXPECT_EQ(marks.Read(first, 101).verdict, Verdict::kGood);
  EXPECT_EQ(marks.Read(first, 101).latch_count, 3u);
  EXPECT_EQ(marks.Read(second, 101).latch_count, 4u);
  EXPECT_EQ(marks.Read(first, 110).verdict, Verdict::kGood);
  // Too old whether or not another state went out since, and for good.
  const Marks::Reading late = marks.Read(first, 110.5);
  EXPECT_EQ(late.verdict, Verdict::kAge);
  EXPECT_DOUBLE_EQ(late.age_s, 10.5);
  marks.Give(1000, 4);
  EXPECT_EQ(marks.Read(first, 1000).verdict, Verdict::kAge);
  EXPECT_DOUBLE_EQ(marks.Read(first, 1000).age_s, 900);
}

TEST(Marks, NeverTheSameTwice) {
  Marks marks("run");
  std::set<std::string> given;
  for (int i = 0; i < 20; ++i) EXPECT_TRUE(given.insert(marks.Give(5, static_cast<uint32_t>(i))).second);
  // Each keeps its own count, though they went out at once.
  uint32_t sum = 0;
  for (const auto& mark : given) sum += marks.Read(mark, 5).latch_count;
  EXPECT_EQ(sum, 190u);
}

TEST(Marks, OfAnEarlierRunOrNeverGiven) {
  Marks before("one"), marks("two");
  const std::string old = before.Give(100, 1);
  const std::string own = marks.Give(100, 1);
  for (const std::string& mark : std::vector<std::string>{
           old, "", "two", "two-", "two-x", "two--5", "two-99999", "two-100001", own + " ", own + "0", "x" + own,
           "two-99999999999999999999999", std::string(5000, '9')}) {
    EXPECT_EQ(marks.Read(mark, 100).verdict, Verdict::kRestart) << mark;
  }
  EXPECT_EQ(marks.Read(own, 100).verdict, Verdict::kGood);
}

TEST(Marks, EveryStartTakesAnotherRun) {
  Marks a, b;
  const std::string mark = a.Give(100, 1);
  b.Give(100, 1);
  EXPECT_EQ(b.Read(mark, 100).verdict, Verdict::kRestart);
  EXPECT_LE(mark.size(), 32u);
}

}  // namespace mowbite_bridge
