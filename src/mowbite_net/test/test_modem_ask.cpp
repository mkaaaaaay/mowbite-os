#include <gtest/gtest.h>

#include "mowbite_net/modem_ask.h"

using mowbite_net::ModemAsk;

TEST(ModemAsk, AsksAnewBeforeTheLastRequestEnds) {
  ModemAsk ask;
  EXPECT_EQ(ask.Next(false, 0), std::nullopt);
  EXPECT_EQ(ask.Next(true, 10), ModemAsk::kSeconds);
  EXPECT_EQ(ask.Next(true, 11), std::nullopt);
  EXPECT_EQ(ask.Next(true, 10 + ModemAsk::kEveryS), ModemAsk::kSeconds);
  EXPECT_GE(ModemAsk::kSeconds, 2 * ModemAsk::kEveryS);
}

TEST(ModemAsk, EndsItOnceAndBeginsAtOnceWithTheNextAlarm) {
  ModemAsk ask;
  ask.Next(true, 10);
  EXPECT_EQ(ask.Next(false, 12), 0);
  EXPECT_EQ(ask.Next(false, 13), std::nullopt);
  EXPECT_EQ(ask.Next(true, 14), ModemAsk::kSeconds);
}
