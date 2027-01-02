#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "tron_gnss/board_link.h"
#include "tron_gnss/gnss_tracker.h"

namespace tron {
namespace {

const std::string kOn = kBoardRtkOn;
const std::string kReset = kBoardReset;

class BoardTest : public ::testing::Test {
 protected:
  BoardLink board{BoardConfig{}};
};

TEST_F(BoardTest, SilentWithoutRtcm) {
  board.OnPortOpened();
  EXPECT_EQ(board.Poll(0), "");
  EXPECT_EQ(board.Poll(100), "");
  EXPECT_FALSE(board.host_correction_age(100));
}

// Without RTCM too, as a board without NTRIP: three times 10 s apart from the first line on, then no more.
TEST_F(BoardTest, AsksForTheVersionAtMostThreeTimes) {
  const std::string ask = kBoardAskVersion;
  board.OnPortOpened();
  EXPECT_EQ(board.Poll(50), "");
  board.OnHeard();
  std::vector<double> asked;
  for (int i = 0; i <= 1000; i++) {
    const std::string out = board.Poll(100.0 + i * 0.1);
    if (out.empty()) continue;
    EXPECT_EQ(out, ask);
    asked.push_back(i * 0.1);
  }
  ASSERT_EQ(asked.size(), 3u);
  for (size_t i = 0; i < 3; i++) EXPECT_NEAR(asked[i], 10.0 * (i + 1), 0.11);
  // A port opened anew starts over, with nothing before its first line.
  board.OnPortOpened();
  EXPECT_EQ(board.Poll(300), "");
  EXPECT_EQ(board.Poll(320), "");
  board.OnHeard();
  EXPECT_EQ(board.Poll(321), "");
  EXPECT_EQ(board.Poll(331.1), ask);
}

TEST_F(BoardTest, DoesNotAskABoardThatToldItsVersion) {
  board.OnPortOpened();
  board.OnHeard();
  EXPECT_EQ(board.Poll(0), "");
  board.OnVersion();
  for (int i = 0; i <= 500; i++) EXPECT_EQ(board.Poll(i * 0.1), "");
}

TEST_F(BoardTest, AskingLeavesTheHandshakeAsItIs) {
  board.OnPortOpened();
  board.OnHeard();
  board.OnRtcm(100, 0);
  EXPECT_EQ(board.Poll(0), kOn);
  board.OnBoardReport(true, 0.5);
  board.OnRtcm(100, 9.0);
  EXPECT_EQ(board.Poll(9.0), kOn);
  board.OnRtcm(100, 10.0);
  EXPECT_EQ(board.Poll(10.0), kBoardAskVersion);
  EXPECT_EQ(board.Poll(13.0), kOn);
  EXPECT_EQ(board.resets(), 0u);
}

TEST_F(BoardTest, FirstRtcmGivesOnWithoutResetAndIsHeldUntilOn) {
  board.OnPortOpened();
  board.OnHeard();
  EXPECT_FALSE(board.OnRtcm(100, 1.0));
  EXPECT_EQ(board.dropped_bytes(), 100u);
  EXPECT_EQ(board.Poll(1.0), kOn);
  EXPECT_EQ(board.Poll(1.1), "");
  board.OnBoardReport(true, 2.4);
  EXPECT_EQ(board.state(), BoardState::kOn);
  EXPECT_TRUE(board.OnRtcm(200, 2.5));
  EXPECT_EQ(board.forwarded_bytes(), 200u);
  // The age starts anew only once the RTCM is written.
  EXPECT_FALSE(board.host_correction_age(3.0));
  board.OnWritten(2.5);
  EXPECT_NEAR(*board.host_correction_age(3.0), 0.5, 1e-9);
  EXPECT_EQ(board.resets(), 0u);
}

TEST_F(BoardTest, KeepAliveEveryFourSecondsWhileRtcmComes) {
  board.OnBoardReport(true, 0);
  board.OnVersion();
  int ons = 0;
  for (int i = 0; i <= 200; i++) {
    const double now = i * 0.1;
    if (i % 10 == 0) board.OnRtcm(50, now);
    if (board.Poll(now) == kOn) ons++;
  }
  // At 0, 4, 8, 12, 16 and 20 s.
  EXPECT_EQ(ons, 6);
}

TEST_F(BoardTest, KeepAliveStopsAfterTheWindowSoTheBoardReturnsToLora) {
  board.OnBoardReport(true, 0);
  board.OnVersion();
  board.OnRtcm(50, 0);
  EXPECT_EQ(board.Poll(0), kOn);
  EXPECT_EQ(board.Poll(8.0), kOn);
  EXPECT_TRUE(board.wanted(10.0));
  EXPECT_EQ(board.Poll(10.1), "");
  EXPECT_EQ(board.Poll(30.0), "");
  // RTCM again: ON at once.
  board.OnRtcm(50, 40.0);
  EXPECT_EQ(board.Poll(40.0), kOn);
}

TEST_F(BoardTest, FallBackFromOnGivesResetAndOn) {
  board.OnBoardReport(true, 0);
  board.OnRtcm(50, 0);
  EXPECT_EQ(board.Poll(0), kOn);
  board.OnBoardReport(false, 1.0);
  EXPECT_EQ(board.Poll(1.0), kReset + kOn);
  EXPECT_EQ(board.resets(), 1u);
  EXPECT_FALSE(board.OnRtcm(50, 1.2));
  EXPECT_EQ(board.Poll(1.2), "");
}

// A board that keeps falling back gets one reset a minute; ON goes on meanwhile.
TEST_F(BoardTest, ResetsAtMostOnceAMinute) {
  board.OnBoardReport(true, 0);
  board.OnRtcm(50, 0);
  EXPECT_EQ(board.Poll(0), kOn);
  board.OnBoardReport(false, 1.0);
  EXPECT_EQ(board.Poll(1.0), kReset + kOn);
  board.OnBoardReport(true, 3.0);
  board.OnRtcm(50, 4.0);
  board.OnBoardReport(false, 5.0);
  EXPECT_EQ(board.Poll(5.0), kOn);
  board.OnRtcm(50, 9.0);
  EXPECT_EQ(board.Poll(9.0), kOn);
  EXPECT_EQ(board.resets(), 1u);
  for (double t = 10.0; t < 61.0; t += 1.0) {
    board.OnRtcm(50, t);
    EXPECT_EQ(board.Poll(t).find(kReset), std::string::npos) << t;
  }
  board.OnRtcm(50, 61.0);
  EXPECT_EQ(board.Poll(61.0), kReset + kOn);
  EXPECT_EQ(board.resets(), 2u);
}

TEST_F(BoardTest, OnAgainBeforeTheGapDropsTheWaitingReset) {
  board.OnBoardReport(true, 0);
  board.OnRtcm(50, 0);
  board.Poll(0);
  board.OnBoardReport(false, 1.0);
  EXPECT_EQ(board.Poll(1.0), kReset + kOn);
  board.OnBoardReport(true, 3.0);
  board.OnBoardReport(false, 5.0);
  board.OnBoardReport(true, 6.0);
  for (double t = 5.0; t <= 70.0; t += 1.0) {
    board.OnRtcm(50, t);
    EXPECT_EQ(board.Poll(t).find(kReset), std::string::npos) << t;
  }
  EXPECT_EQ(board.resets(), 1u);
}

TEST_F(BoardTest, FirstOffOnlyWaitsForOn) {
  board.OnPortOpened();
  board.OnRtcm(50, 0);
  board.OnBoardReport(false, 0.1);
  EXPECT_EQ(board.Poll(0.1), kOn);
  EXPECT_EQ(board.resets(), 0u);
}

TEST_F(BoardTest, NoResetWhenNothingIsWanted) {
  board.OnBoardReport(true, 0);
  board.OnBoardReport(false, 50);
  EXPECT_EQ(board.Poll(50), "");
  EXPECT_EQ(board.resets(), 0u);
}

TEST_F(BoardTest, NoResetWhenSwitchedOff) {
  BoardConfig config;
  config.reset_on_off = false;
  BoardLink link(config);
  link.OnBoardReport(true, 0);
  link.OnRtcm(50, 0);
  link.Poll(0);
  link.OnBoardReport(false, 1);
  EXPECT_EQ(link.Poll(4.0), kOn);
  EXPECT_EQ(link.resets(), 0u);
}

TEST_F(BoardTest, ReopenedPortMakesTheStateUnknownAndOnGoesOutAgain) {
  board.OnBoardReport(true, 0);
  board.OnRtcm(50, 0);
  EXPECT_EQ(board.Poll(0), kOn);
  board.OnPortOpened();
  EXPECT_EQ(board.state(), BoardState::kUnknown);
  EXPECT_FALSE(board.OnRtcm(50, 1));
  EXPECT_EQ(board.Poll(1), "");
  board.OnHeard();
  EXPECT_EQ(board.Poll(1), kOn);
}

TEST_F(BoardTest, WithoutGateEverythingIsForwarded) {
  BoardConfig config;
  config.gate = false;
  BoardLink link(config);
  link.OnHeard();
  EXPECT_TRUE(link.OnRtcm(50, 0));
  EXPECT_EQ(link.Poll(0), kOn);
}

TEST_F(BoardTest, NothingGoesToABoardNotHeard) {
  BoardConfig config;
  config.gate = false;
  BoardLink link(config);
  link.OnPortOpened();
  EXPECT_FALSE(link.OnRtcm(50, 0));
  EXPECT_EQ(link.dropped_bytes(), 50u);
  EXPECT_EQ(link.Poll(0), "");
  EXPECT_EQ(link.Poll(5), "");
  link.OnHeard();
  EXPECT_TRUE(link.OnRtcm(50, 6));
  EXPECT_EQ(link.Poll(6), kOn);
  // A reopened port is unheard again; a board report counts as heard.
  link.OnPortOpened();
  EXPECT_FALSE(link.OnRtcm(50, 7));
  EXPECT_EQ(link.Poll(7), "");
  link.OnBoardReport(false, 7.5);
  EXPECT_EQ(link.Poll(7.5), kOn);
}

// RTK fixed with corrections 1 s old by the receiver's own count.
NmeaMessage FixedGga(double utc_s) {
  NmeaMessage message;
  message.type = NmeaMessage::Type::kGga;
  message.gga.utc_s = utc_s;
  message.gga.quality = 4;
  message.gga.lat_deg = 52.0;
  message.gga.lon_deg = 9.0;
  message.gga.correction_age_s = 1.0;
  return message;
}

// Full analysis 2, os06-b F1: a fix after the board fell back to LoRa may rest on the LoRa base.
TEST_F(BoardTest, AfterTheBoardLeftOnWhatTheHostPassedCountsNoMore) {
  GnssTracker tracker(GnssConfig(), std::nullopt);
  tracker.SetHostCorrectionsRequired(true);
  board.OnBoardReport(true, 0);
  ASSERT_TRUE(board.OnRtcm(100, 0));
  board.OnWritten(0);
  tracker.SetHostCorrectionAge(board.host_correction_age(1.0));
  EXPECT_EQ(tracker.Update(FixedGga(1.0), 1.0)->solution, Solution::kRtkFixed);

  board.OnBoardReport(false, 5.0);
  EXPECT_FALSE(board.host_correction_age(10.0));
  tracker.SetHostCorrectionAge(board.host_correction_age(10.0));
  EXPECT_EQ(tracker.Update(FixedGga(10.0), 10.0)->solution, Solution::kRtkFloat);
  EXPECT_EQ(tracker.fixed_before_host(), 1u);

  // ON again alone is no correction: only RTCM written while ON.
  board.OnBoardReport(true, 12.0);
  EXPECT_FALSE(board.host_correction_age(12.5));
  tracker.SetHostCorrectionAge(board.host_correction_age(12.5));
  EXPECT_EQ(tracker.Update(FixedGga(12.5), 12.5)->solution, Solution::kRtkFloat);
  ASSERT_TRUE(board.OnRtcm(100, 13.0));
  board.OnWritten(13.0);
  tracker.SetHostCorrectionAge(board.host_correction_age(13.5));
  EXPECT_EQ(tracker.Update(FixedGga(13.5), 13.5)->solution, Solution::kRtkFixed);
}

// Nor does the first RTCM after it make one of the LoRa base from before one of NTRIP: the receiver tells how old its
// corrections are.
TEST_F(BoardTest, CorrectionsFromBeforeTheHostPassedAnyAreNotItsOwn) {
  GnssTracker tracker(GnssConfig(), std::nullopt);
  tracker.SetHostCorrectionsRequired(true);
  const auto solution = [&](double now, double age) {
    NmeaMessage gga = FixedGga(now);
    gga.gga.correction_age_s = age;
    tracker.SetHostCorrectionAge(board.host_correction_age(now), board.host_passing(now));
    return tracker.Update(gga, now)->solution;
  };
  board.OnBoardReport(false, 0);
  board.OnBoardReport(true, 12.0);
  ASSERT_TRUE(board.OnRtcm(100, 13.0));
  board.OnWritten(13.0);
  EXPECT_EQ(solution(13.1, 8.0), Solution::kRtkFloat);
  ASSERT_TRUE(board.OnRtcm(100, 14.0));
  board.OnWritten(14.0);
  EXPECT_EQ(solution(14.5, 9.4), Solution::kRtkFloat);
  EXPECT_EQ(solution(14.7, 1.0), Solution::kRtkFixed);
  // Once it is of NTRIP it may grow older.
  EXPECT_EQ(solution(22.0, 8.0), Solution::kRtkFixed);
  board.OnBoardReport(false, 23.0);
  board.OnBoardReport(true, 24.0);
  board.OnWritten(25.0);
  EXPECT_EQ(solution(26.0, 5.0), Solution::kRtkFloat);
}

TEST(BoardWithoutGate, WhatIsWrittenWhileTheBoardIsNotOnIsNoCorrection) {
  BoardConfig config;
  config.gate = false;
  BoardLink board(config);
  board.OnPortOpened();
  board.OnHeard();
  ASSERT_TRUE(board.OnRtcm(100, 1.0));
  board.OnWritten(1.0);
  EXPECT_FALSE(board.host_correction_age(2.0));
  board.OnBoardReport(false, 3.0);
  ASSERT_TRUE(board.OnRtcm(100, 4.0));
  board.OnWritten(4.0);
  EXPECT_FALSE(board.host_correction_age(5.0));
  board.OnBoardReport(true, 6.0);
  ASSERT_TRUE(board.OnRtcm(100, 7.0));
  board.OnWritten(7.0);
  EXPECT_NEAR(*board.host_correction_age(7.5), 0.5, 1e-9);
}

TEST_F(BoardTest, AfterThePortOpenedAgainTheStateIsUnknownAndNothingCountsYet) {
  board.OnBoardReport(true, 0);
  ASSERT_TRUE(board.OnRtcm(100, 0));
  board.OnWritten(0);
  EXPECT_TRUE(board.host_correction_age(1.0));
  board.OnPortOpened();
  EXPECT_FALSE(board.host_correction_age(2.0));
}

}  // namespace
}  // namespace tron
