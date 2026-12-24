#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "tron_gnss/gnss_tracker.h"

namespace tron {
namespace {

// Without a time each GGA is 0.2 s after the one before, as from a receiver at 5 Hz. Corrections 1 s old by default.
NmeaMessage Gga(int quality, double lat, double lon, double alt = 60.0, double utc = -1.0,
                std::optional<double> age = 1.0) {
  static double next_utc = 43200.0;
  if (utc < 0) utc = next_utc += 0.2;
  NmeaMessage m;
  m.type = NmeaMessage::Type::kGga;
  m.gga.quality = quality;
  m.gga.lat_deg = lat;
  m.gga.lon_deg = lon;
  m.gga.altitude_m = alt;
  m.gga.utc_s = utc;
  m.gga.satellites = 18;
  m.gga.correction_age_s = age;
  return m;
}

NmeaMessage Vtg(double speed, double course, bool valid = true) {
  NmeaMessage m;
  m.type = NmeaMessage::Type::kVtg;
  m.vtg.valid = valid;
  m.vtg.speed_mps = speed;
  m.vtg.course_deg = course;
  return m;
}

NmeaMessage Rmc(double speed, double course, bool valid = true) {
  NmeaMessage m;
  m.type = NmeaMessage::Type::kRmc;
  m.rmc.valid = valid;
  m.rmc.speed_mps = speed;
  m.rmc.course_deg = course;
  return m;
}

NmeaMessage Gst(double utc, std::optional<double> major, std::optional<double> lat = std::nullopt,
                std::optional<double> lon = std::nullopt) {
  NmeaMessage m;
  m.type = NmeaMessage::Type::kGst;
  m.gst.utc_s = utc;
  m.gst.semi_major_m = major;
  m.gst.lat_m = lat;
  m.gst.lon_m = lon;
  return m;
}

GnssConfig ReceiverMotion() {
  GnssConfig config;
  config.motion_from_fixes = false;
  return config;
}

// The motion vector from speed and course of the receiver; the poses themselves do not depend on it.
class TrackerTest : public ::testing::Test {
 protected:
  GnssTracker tracker{ReceiverMotion(), LocalFrame(52.0, 9.0, 60.0)};
};

TEST_F(TrackerTest, FixTypesGiveSolutionAndAccuracy) {
  auto fixed = tracker.Update(Gga(4, 52.0, 9.0), 0);
  ASSERT_TRUE(fixed);
  EXPECT_EQ(fixed->solution, Solution::kRtkFixed);
  EXPECT_DOUBLE_EQ(fixed->accuracy_m, 0.02);

  auto flt = tracker.Update(Gga(5, 52.0, 9.0), 0);
  ASSERT_TRUE(flt);
  EXPECT_EQ(flt->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(flt->accuracy_m, 0.3);

  auto dgps = tracker.Update(Gga(2, 52.0, 9.0), 0);
  ASSERT_TRUE(dgps);
  EXPECT_EQ(dgps->solution, Solution::kDgps);
  EXPECT_DOUBLE_EQ(dgps->accuracy_m, 1.0);

  auto single = tracker.Update(Gga(1, 52.0, 9.0), 0);
  ASSERT_TRUE(single);
  EXPECT_EQ(single->solution, Solution::kSingle);
  EXPECT_DOUBLE_EQ(single->accuracy_m, 3.0);

  auto dr = tracker.Update(Gga(6, 52.0, 9.0), 0);
  ASSERT_TRUE(dr);
  EXPECT_EQ(dr->solution, Solution::kDeadReckoning);
}

TEST_F(TrackerTest, NoPoseWithoutFixOrPosition) {
  EXPECT_FALSE(tracker.Update(Gga(0, 52.0, 9.0), 0));
  EXPECT_FALSE(tracker.Update(Gga(3, 52.0, 9.0), 0));
  EXPECT_FALSE(tracker.Update(Gga(8, 52.0, 9.0), 0));
  NmeaMessage empty = Gga(4, 0, 0);
  empty.gga.lat_deg.reset();
  EXPECT_FALSE(tracker.Update(empty, 0));
  empty = Gga(4, 0, 0);
  empty.gga.lon_deg.reset();
  EXPECT_FALSE(tracker.Update(empty, 0));
}

TEST_F(TrackerTest, MotionMessagesAloneGiveNoPose) {
  EXPECT_FALSE(tracker.Update(Vtg(1.0, 90.0), 0));
  EXPECT_FALSE(tracker.Update(Rmc(1.0, 90.0), 0));
}

TEST_F(TrackerTest, HeightIsAboveTheEllipsoid) {
  NmeaMessage gga = Gga(4, 52.0, 9.0, 20.0, 43200.5);
  gga.gga.geoid_separation_m = 41.0;
  auto p = tracker.Update(gga, 0);
  ASSERT_TRUE(p);
  EXPECT_DOUBLE_EQ(p->height_m, 61.0);
  EXPECT_NEAR(p->position.up, 1.0, 1e-3);
}

// No datum yet: every usable GGA still gives its solution and coordinates, judged as with a datum, but no position.
TEST(TrackerWithoutDatum, GivesSolutionAndCoordinatesOnly) {
  GnssTracker tracker(GnssConfig(), std::nullopt);
  for (int i = 0; i < 5; i++) {
    auto p = tracker.Update(Gga(4, 52.0 + i * 1e-5, 9.0), 0);
    ASSERT_TRUE(p);
    EXPECT_EQ(p->solution, Solution::kRtkFixed);
    EXPECT_DOUBLE_EQ(p->accuracy_m, 0.02);
    EXPECT_DOUBLE_EQ(p->lat_deg, 52.0 + i * 1e-5);
    EXPECT_DOUBLE_EQ(p->lon_deg, 9.0);
    EXPECT_DOUBLE_EQ(p->height_m, 60.0);
    EXPECT_EQ(p->satellites, 18);
    EXPECT_FALSE(p->has_position);
    EXPECT_FALSE(p->motion_valid);
  }
  auto old = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 60.0), 0);
  ASSERT_TRUE(old);
  EXPECT_EQ(old->solution, Solution::kRtkFloat);
  EXPECT_FALSE(tracker.Update(Gga(0, 52.0, 9.0), 0));
}

TEST(TrackerWithoutDatum, ADatumThatComesLaterGivesPositionsFromTheNextGga) {
  GnssTracker tracker(GnssConfig(), std::nullopt);
  ASSERT_TRUE(tracker.Update(Gga(4, 52.0003, 9.0004, 61.0, 43200.5), 0));
  tracker.SetFrame(LocalFrame(52.0, 9.0, 60.0));
  auto p = tracker.Update(Gga(4, 52.0003, 9.0004, 61.0, 43201.0), 0);
  ASSERT_TRUE(p);
  EXPECT_TRUE(p->has_position);
  EXPECT_NEAR(p->position.north, 33.4, 0.1);
  EXPECT_NEAR(p->position.up, 1.0, 1e-3);
}

TEST(TrackerWithoutDatum, FixedBeforeNtripCountsAsFloat) {
  GnssTracker tracker(GnssConfig(), std::nullopt);
  tracker.SetHostCorrectionsRequired(true);
  auto p = tracker.Update(Gga(4, 52.0, 9.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
  tracker.SetHostCorrectionAge(0.5);
  p = tracker.Update(Gga(4, 52.0, 9.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, PositionIsEnuFromTheDatum) {
  auto p = tracker.Update(Gga(4, 52.0003, 9.0004, 61.0, 43200.5), 0);
  ASSERT_TRUE(p);
  EXPECT_GT(p->position.north, 30.0);
  EXPECT_GT(p->position.east, 20.0);
  EXPECT_NEAR(p->position.up, 1.0, 1e-3);
  EXPECT_EQ(p->sensor_stamp_ms, 43200500u);
  EXPECT_EQ(p->satellites, 18);
  EXPECT_TRUE(p->has_position);
}

TEST_F(TrackerTest, CourseNorthEastSouthWest) {
  struct Case {
    double course, east, north, heading;
  } cases[] = {
      {0.0, 0.0, 2.0, M_PI / 2},
      {90.0, 2.0, 0.0, 0.0},
      {180.0, 0.0, -2.0, -M_PI / 2},
      {270.0, -2.0, 0.0, M_PI},
      {45.0, std::sqrt(2.0), std::sqrt(2.0), M_PI / 4},
  };
  for (const auto& c : cases) {
    tracker.Update(Vtg(2.0, c.course), 0);
    auto p = tracker.Update(Gga(4, 52.0, 9.0), 0.1);
    ASSERT_TRUE(p) << c.course;
    EXPECT_TRUE(p->motion_valid) << c.course;
    EXPECT_NEAR(p->motion_east_mps, c.east, 1e-9) << c.course;
    EXPECT_NEAR(p->motion_north_mps, c.north, 1e-9) << c.course;
    EXPECT_NEAR(std::cos(p->motion_heading), std::cos(c.heading), 1e-9) << c.course;
    EXPECT_NEAR(std::sin(p->motion_heading), std::sin(c.heading), 1e-9) << c.course;
  }
}

// The receiver's course is by true north, the pose in the grid of the map: a drive to true north at 6 E leans east.
TEST(GnssTracker, CourseOfTheReceiverIsTurnedIntoTheMap) {
  const LocalFrame frame(50.775, 6.084, 60.0);
  GnssTracker tracker(ReceiverMotion(), frame);
  tracker.Update(Vtg(0.5, 0.0), 0);
  const auto pose = tracker.Update(Gga(4, 50.775, 6.084), 0);
  ASSERT_TRUE(pose);
  ASSERT_TRUE(pose->motion_valid);
  const Enu ahead = frame.ToMap(50.7751, 6.084, 60.0);
  EXPECT_NEAR(pose->motion_heading, std::atan2(ahead.north, ahead.east), 1e-5);
  EXPECT_NEAR(pose->motion_heading, M_PI / 2 - 2.2597 * M_PI / 180.0, 1e-5);
  EXPECT_NEAR(std::hypot(pose->motion_east_mps, pose->motion_north_mps), 0.5, 1e-9);
}

TEST_F(TrackerTest, RmcWorksLikeVtg) {
  tracker.Update(Rmc(1.0, 90.0), 0);
  auto p = tracker.Update(Gga(4, 52.0, 9.0), 0.1);
  ASSERT_TRUE(p);
  EXPECT_TRUE(p->motion_valid);
  EXPECT_NEAR(p->motion_east_mps, 1.0, 1e-9);
  // The course of the receiver is momentary.
  EXPECT_EQ(p->motion_window_s, 0.0);
}

TEST_F(TrackerTest, StaleMotionIsNotUsed) {
  tracker.Update(Vtg(1.0, 90.0), 0);
  auto p = tracker.Update(Gga(4, 52.0, 9.0), 1.5);
  ASSERT_TRUE(p);
  EXPECT_FALSE(p->motion_valid);
}

TEST_F(TrackerTest, InvalidMotionRemovesEarlierMotion) {
  tracker.Update(Vtg(1.0, 90.0), 0);
  tracker.Update(Vtg(1.0, 90.0, false), 0.1);
  auto p = tracker.Update(Gga(4, 52.0, 9.0), 0.2);
  ASSERT_TRUE(p);
  EXPECT_FALSE(p->motion_valid);
}

TEST_F(TrackerTest, RepeatedGgaGivesNoPose) {
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0));
  EXPECT_FALSE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0.2));
  EXPECT_FALSE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0.4));
  EXPECT_EQ(tracker.stale_gga(), 2u);
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.2), 0.6));
}

TEST_F(TrackerTest, GgaTimeAcrossMidnightAdvances) {
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 86399.8), 0));
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 0.0), 0.2));
  EXPECT_EQ(tracker.stale_gga(), 0u);
}

TEST_F(TrackerTest, StepBackIsDroppedOnceThenFollowed) {
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0));
  EXPECT_FALSE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 49990.0), 0.2));
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 49990.2), 0.4));
  EXPECT_EQ(tracker.stale_gga(), 1u);
}

TEST_F(TrackerTest, GgaWithoutFixStillCountsForTheTime) {
  EXPECT_FALSE(tracker.Update(Gga(0, 52.0, 9.0, 60.0, 50000.0), 0));
  EXPECT_FALSE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0.2));
  EXPECT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.2), 0.4));
}

TEST_F(TrackerTest, FixedOnOldCorrectionsCountsAsFloat) {
  auto fresh = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 30.0), 0);
  ASSERT_TRUE(fresh);
  EXPECT_EQ(fresh->solution, Solution::kRtkFixed);
  auto old = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 30.5), 0.2);
  ASSERT_TRUE(old);
  EXPECT_EQ(old->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(old->accuracy_m, 0.3);
  EXPECT_EQ(tracker.old_corrections(), 1u);
  ASSERT_TRUE(tracker.last_old_correction_age());
  EXPECT_DOUBLE_EQ(*tracker.last_old_correction_age(), 30.5);
  // Fresh corrections again: fixed with the next sentence.
  auto again = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0.4);
  ASSERT_TRUE(again);
  EXPECT_EQ(again->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, FixedWithoutCorrectionAgeCountsAsFloat) {
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, std::nullopt), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(p->accuracy_m, 0.3);
  EXPECT_EQ(tracker.old_corrections(), 1u);
  EXPECT_FALSE(tracker.last_old_correction_age());
}

TEST_F(TrackerTest, CorrectionAgeLeavesOtherFixTypesAlone) {
  auto flt = tracker.Update(Gga(5, 52.0, 9.0, 60.0, -1.0, 90.0), 0);
  ASSERT_TRUE(flt);
  EXPECT_EQ(flt->solution, Solution::kRtkFloat);
  auto single = tracker.Update(Gga(1, 52.0, 9.0, 60.0, -1.0, std::nullopt), 0);
  ASSERT_TRUE(single);
  EXPECT_DOUBLE_EQ(single->accuracy_m, 3.0);
  EXPECT_EQ(tracker.old_corrections(), 0u);
}

// Float counts for the position from 0.10 m on (rtk_float_counts): only on corrections an RTK fixed could count on.
TEST_F(TrackerTest, FloatOnOldOrOtherCorrectionsIsWorthTheNominalFigure) {
  struct Case {
    const char* name;
    bool ntrip;
    std::optional<double> host_age, age;
    double accuracy;
  } cases[] = {
      {"fresh from NTRIP", true, 1.0, 1.0, 0.05},
      {"at the limit", true, 1.0, 30.0, 0.05},
      {"old at the receiver", true, 1.0, 120.0, 0.3},
      {"old at the host", true, 120.0, 1.0, 0.3},
      {"without its age", true, 1.0, std::nullopt, 0.3},
      {"over LoRa with NTRIP set up", true, std::nullopt, 1.0, 0.3},
      {"over LoRa without NTRIP", false, std::nullopt, 1.0, 0.05},
      {"old over LoRa", false, std::nullopt, 120.0, 0.3},
      {"over LoRa after ntrip.delete", false, 120.0, 1.0, 0.05},
  };
  double utc = 50000.0;
  for (const Case& c : cases) {
    tracker.SetHostCorrectionsRequired(c.ntrip);
    tracker.SetHostCorrectionAge(c.host_age);
    // The receiver is as sure as it gets, then less sure than the nominal figure.
    for (double sigma : {0.05, 0.6}) {
      utc += 1.0;
      tracker.Update(Gst(utc, sigma), 0);
      auto pose = tracker.Update(Gga(5, 52.0, 9.0, 60.0, utc, c.age), 0);
      ASSERT_TRUE(pose) << c.name;
      EXPECT_EQ(pose->solution, Solution::kRtkFloat) << c.name;
      EXPECT_DOUBLE_EQ(pose->accuracy_m, std::max(sigma, c.accuracy)) << c.name;
    }
  }
  // Only fixed solutions are counted down.
  EXPECT_EQ(tracker.old_corrections(), 0u);
  EXPECT_EQ(tracker.fixed_before_host(), 0u);
}

TEST(Tracker, CorrectionAgeLimitIsAParameter) {
  GnssConfig config;
  config.max_correction_age_s = 10.0;
  GnssTracker tracker{config, LocalFrame(52.0, 9.0, 60.0)};
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 12.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, MissingCourseGivesNoMotion) {
  NmeaMessage m = Vtg(0.0, 0.0);
  m.vtg.course_deg.reset();
  tracker.Update(m, 0);
  auto p = tracker.Update(Gga(4, 52.0, 9.0), 0.1);
  ASSERT_TRUE(p);
  EXPECT_FALSE(p->motion_valid);
}

TEST_F(TrackerTest, HostAgeOfTheCorrectionsCountsWhenLarger) {
  tracker.SetHostCorrectionsRequired(true);
  tracker.SetHostCorrectionAge(31.0);
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
  ASSERT_TRUE(tracker.last_old_correction_age());
  EXPECT_DOUBLE_EQ(*tracker.last_old_correction_age(), 31.0);
  tracker.SetHostCorrectionAge(0.5);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 2.0), 0.2);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  // The receiver's age stays the stricter one, and fixed without it counts as float as before.
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 40.0), 0.4);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, std::nullopt), 0.6);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, WithNtripSetUpFixedWaitsForCorrectionsFromTheHost) {
  tracker.SetHostCorrectionsRequired(true);
  // Fixed with fresh corrections of the receiver's own, e.g. from a LoRa base.
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(p->accuracy_m, 0.3);
  EXPECT_EQ(tracker.fixed_before_host(), 1u);
  EXPECT_EQ(tracker.old_corrections(), 0u);
  // The first corrections from NTRIP went to the receiver.
  tracker.SetHostCorrectionAge(0.2);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0.2);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  EXPECT_EQ(tracker.fixed_before_host(), 1u);
  // Other fix types stay as they are.
  p = tracker.Update(Gga(1, 52.0, 9.0, 60.0, -1.0, std::nullopt), 0.4);
  ASSERT_TRUE(p);
  EXPECT_DOUBLE_EQ(p->accuracy_m, 3.0);
}

TEST_F(TrackerTest, WithoutNtripFixedNeedsNoCorrectionsFromTheHost) {
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  // Set up and removed again, e.g. ntrip.delete.
  tracker.SetHostCorrectionsRequired(true);
  tracker.SetHostCorrectionsRequired(false);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0.2);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  EXPECT_EQ(tracker.fixed_before_host(), 0u);
}

// Corrections the host passed while NTRIP was set up do not age a fix over LoRa once the access is removed.
TEST_F(TrackerTest, AfterNtripDeleteTheOldHostAgeNoLongerCounts) {
  tracker.SetHostCorrectionsRequired(true);
  tracker.SetHostCorrectionAge(0.5);
  auto p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  tracker.SetHostCorrectionsRequired(false);
  tracker.SetHostCorrectionAge(120.0);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 120.0);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFixed);
  // Set up again: the old age counts until fresh corrections come.
  tracker.SetHostCorrectionsRequired(true);
  p = tracker.Update(Gga(4, 52.0, 9.0, 60.0, -1.0, 1.0), 120.2);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, BoardReportGivesNoPose) {
  NmeaMessage m;
  m.type = NmeaMessage::Type::kBoardRtk;
  m.board.on = true;
  EXPECT_FALSE(tracker.Update(m, 0));
  m.type = NmeaMessage::Type::kBoardVersion;
  EXPECT_FALSE(tracker.Update(m, 0));
}

// The motion vector from the RTK fixed positions at 10 Hz, as on the Tron; positions in m east and north of the datum.
class FixMotionTest : public ::testing::Test {
 protected:
  static constexpr double kM = 1.0 / 111320.0;

  std::optional<GnssPose> At(double east, double north, int quality = 4) {
    utc_ += 0.1;
    return tracker.Update(Gga(quality, 52.0 + north * kM, 9.0 + east * kM / std::cos(52.0 * M_PI / 180.0), 60.0, utc_),
                          utc_);
  }

  // Drives from (east, north) in direction heading (rad from east) at speed for seconds; the last pose.
  std::optional<GnssPose> Drive(double& east, double& north, double heading, double speed, double seconds,
                                int* valid = nullptr) {
    std::optional<GnssPose> pose;
    for (int i = 0; i < std::lround(seconds * 10.0); i++) {
      east += std::cos(heading) * speed * 0.1;
      north += std::sin(heading) * speed * 0.1;
      // The board of the Tron reports this course whatever the way.
      tracker.Update(Rmc(speed, 285.91), utc_);
      pose = At(east, north);
      if (valid && pose && pose->motion_valid) (*valid)++;
    }
    return pose;
  }

  // One epoch that gives no pose within a straight drive, then 0.5 s more of the drive.
  void DriveAcrossEpochWithoutPose(int quality, bool with_position) {
    double e = 0.0;
    double n = 0.0;
    ASSERT_TRUE(Drive(e, n, 0.0, 0.25, 2.0)->motion_valid);
    e += 0.025;
    utc_ += 0.1;
    NmeaMessage gap = Gga(quality, 52.0, 9.0 + e * kM / std::cos(52.0 * M_PI / 180.0), 60.0, utc_);
    if (!with_position) {
      gap.gga.lat_deg.reset();
      gap.gga.lon_deg.reset();
    }
    ASSERT_FALSE(tracker.Update(gap, utc_));
    int valid = 0;
    // 0.075 m of fixed positions after it: not yet.
    Drive(e, n, 0.0, 0.25, 0.3, &valid);
    EXPECT_EQ(valid, 0);
    EXPECT_TRUE(Drive(e, n, 0.0, 0.25, 0.2)->motion_valid);
  }

  GnssTracker tracker{GnssConfig{}, LocalFrame(52.0, 9.0, 60.0)};
  double utc_ = 43200.0;
};

TEST_F(FixMotionTest, TheWayGivesTheMotionNotTheCourseOfTheBoard) {
  for (const double heading : {0.0, 0.9, M_PI / 2, 2.8, -2.0}) {
    double e = 0.0;
    double n = 0.0;
    const auto pose = Drive(e, n, heading, 0.25, 3.0);
    ASSERT_TRUE(pose && pose->motion_valid) << heading;
    EXPECT_NEAR(std::hypot(pose->motion_east_mps, pose->motion_north_mps), 0.25, 0.005) << heading;
    EXPECT_NEAR(std::remainder(pose->motion_heading - heading, 2.0 * M_PI), 0.0, 0.01) << heading;
  }
}

// The chord ends at the fix of the pose and spans the shortest window with 0.1 m: 0.4 s at 0.3 m/s, 0.7 s at 0.15.
TEST_F(FixMotionTest, TheWindowIsTheChordUpToThisFix) {
  double e = 0.0;
  double n = 0.0;
  const auto pose = Drive(e, n, 0.0, 0.3, 3.0);
  ASSERT_TRUE(pose && pose->motion_valid);
  EXPECT_NEAR(pose->motion_window_s, 0.4, 1e-6);
  const auto slow = Drive(e, n, 0.0, 0.15, 3.0);
  ASSERT_TRUE(slow && slow->motion_valid);
  EXPECT_NEAR(slow->motion_window_s, 0.7, 1e-6);
}

TEST_F(FixMotionTest, NothingBeforeTheWayAndNothingStanding) {
  double e = 0.0;
  double n = 0.0;
  int valid = 0;
  // 0.09 m in 0.9 s: not yet.
  Drive(e, n, 0.0, 0.1, 0.9, &valid);
  EXPECT_EQ(valid, 0);
  const auto pose = Drive(e, n, 0.0, 0.1, 0.2, &valid);
  EXPECT_TRUE(pose && pose->motion_valid);
  // Standing with 5 mm of noise, from 0.3 s after the stop on.
  valid = 0;
  for (int i = 0; i < 50; i++) {
    const auto p = At(e + 0.005 * std::sin(i * 1.7), n + 0.005 * std::cos(i * 2.3));
    if (i >= 3 && p && p->motion_valid) valid++;
  }
  EXPECT_EQ(valid, 0);
}

TEST_F(FixMotionTest, StoppingEndsTheMotionAtOnce) {
  double e = 0.0;
  double n = 0.0;
  ASSERT_TRUE(Drive(e, n, 0.0, 0.25, 2.0)->motion_valid);
  // Standing still: the window still reaches back into the drive, but its second half has no way.
  int valid = 0;
  for (int i = 0; i < 20; i++) {
    const auto p = At(e, n);
    if (i >= 3 && p && p->motion_valid) valid++;
  }
  EXPECT_EQ(valid, 0);
}

TEST_F(FixMotionTest, TooSlowForTheWayInTheWindowGivesNone) {
  double e = 0.0;
  double n = 0.0;
  int valid = 0;
  // 0.06 m/s: 0.09 m within the 1.5 s.
  Drive(e, n, 0.0, 0.06, 5.0, &valid);
  EXPECT_EQ(valid, 0);
}

TEST_F(FixMotionTest, ATurnGivesNone) {
  // 0.25 m/s on a circle of 0.3 m: the halves of a 0.1 m way bend by about 10 degrees.
  int valid = 0;
  for (int i = 1; i <= 60; i++) {
    const double angle = 0.25 * 0.1 * i / 0.3;
    const auto pose = At(0.3 * std::sin(angle), 0.3 - 0.3 * std::cos(angle));
    if (pose && pose->motion_valid) valid++;
  }
  EXPECT_EQ(valid, 0);
}

TEST_F(FixMotionTest, AFixThatIsNotRtkFixedStartsAgain) {
  double e = 0.0;
  double n = 0.0;
  ASSERT_TRUE(Drive(e, n, 0.0, 0.25, 2.0)->motion_valid);
  e += 0.025;
  const auto floating = At(e, n, 5);
  ASSERT_TRUE(floating);
  EXPECT_FALSE(floating->motion_valid);
  int valid = 0;
  // 0.075 m of fixed positions after it: not yet.
  Drive(e, n, 0.0, 0.25, 0.3, &valid);
  EXPECT_EQ(valid, 0);
  EXPECT_TRUE(Drive(e, n, 0.0, 0.25, 0.2)->motion_valid);
}

TEST_F(FixMotionTest, AnEpochWithoutFixStartsAgain) {
  DriveAcrossEpochWithoutPose(0, true);
}

TEST_F(FixMotionTest, AnEpochOfUnknownQualityStartsAgain) {
  DriveAcrossEpochWithoutPose(9, true);
}

TEST_F(FixMotionTest, AnEpochWithoutPositionStartsAgain) {
  DriveAcrossEpochWithoutPose(4, false);
}

TEST_F(FixMotionTest, ReceiverCourseWhenSwitchedBack) {
  GnssTracker receiver(ReceiverMotion(), LocalFrame(52.0, 9.0, 60.0));
  receiver.Update(Rmc(0.25, 285.91), 0.0);
  const auto pose = receiver.Update(Gga(4, 52.0, 9.0), 0.1);
  ASSERT_TRUE(pose && pose->motion_valid);
  EXPECT_NEAR(pose->motion_heading, (90.0 - 285.91) * M_PI / 180.0 + 2.0 * M_PI, 1e-9);
}

TEST_F(TrackerTest, TheReceiverEstimateIsTheAccuracyAboveTheLeastOfItsKind) {
  struct Case {
    int quality;
    double sigma;
    Solution solution;
    double accuracy;
  };
  const Case cases[] = {
      {4, 0.008, Solution::kRtkFixed, 0.02},  // never better than the nominal of fixed
      {4, 0.03, Solution::kRtkFixed, 0.03},
      {4, 0.08, Solution::kRtkFixed, 0.08},
      {5, 0.02, Solution::kRtkFloat, 0.05},  // float never better than min_accuracy_not_fixed
      {5, 0.07, Solution::kRtkFloat, 0.07},
      {2, 0.4, Solution::kDgps, 0.4},
      {1, 1.2, Solution::kSingle, 1.2},
      {6, 0.01, Solution::kDeadReckoning, 0.05},
  };
  double utc = 50000.0;
  for (const Case& c : cases) {
    utc += 1.0;
    EXPECT_FALSE(tracker.Update(Gst(utc, c.sigma), 0));
    auto pose = tracker.Update(Gga(c.quality, 52.0, 9.0, 60.0, utc), 0);
    ASSERT_TRUE(pose) << c.quality;
    EXPECT_EQ(pose->solution, c.solution) << c.quality;
    EXPECT_DOUBLE_EQ(pose->accuracy_m, c.accuracy) << c.quality << " " << c.sigma;
  }
  EXPECT_EQ(tracker.uncertain_fixed(), 0u);
}

TEST_F(TrackerTest, WithoutAnEstimateTheNominalAccuracyCounts) {
  tracker.Update(Gst(50000.0, std::nullopt), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.02);
  pose = tracker.Update(Gga(5, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.3);
}

TEST_F(TrackerTest, FixedTheReceiverDoubtsCountsAsFloat) {
  tracker.Update(Gst(50000.0, 0.15), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.3);
  EXPECT_EQ(tracker.uncertain_fixed(), 1u);
  EXPECT_DOUBLE_EQ(tracker.last_uncertain_sigma(), 0.15);
  EXPECT_EQ(tracker.old_corrections(), 0u);
}

TEST_F(TrackerTest, TheWorstAxisOfTheEstimateCounts) {
  // Semi-major empty, latitude small, longitude above the limit.
  tracker.Update(Gst(50000.0, std::nullopt, 0.01, 0.12), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  tracker.Update(Gst(50001.0, 0.12, 0.01, 0.01), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  // At the limit it still counts as fixed.
  tracker.Update(Gst(50002.0, 0.10, 0.10, 0.10), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50002.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, AnEstimateAfterItsGgaCountsForTheNextOne) {
  // Receivers that send GST after GGA: the epoch before counts, at most gst_max_age_s back.
  auto first = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->solution, Solution::kRtkFixed);
  tracker.Update(Gst(50000.0, 0.15), 0);
  auto next = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->solution, Solution::kRtkFloat);
  // Two seconds later the old estimate counts no more.
  auto later = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50002.0), 0);
  ASSERT_TRUE(later);
  EXPECT_EQ(later->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, TheEstimateOfAFixedEpochSaysNothingAboutTheFloatAfterIt) {
  ASSERT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0));
  tracker.Update(Gst(50000.0, 0.008), 0);
  auto pose = tracker.Update(Gga(5, 52.0, 9.0, 60.0, 50000.1), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.3);
  // The estimate of the first float epoch counts for the next float one.
  tracker.Update(Gst(50000.1, 0.12), 0);
  pose = tracker.Update(Gga(5, 52.0, 9.0, 60.0, 50000.2), 0);
  ASSERT_TRUE(pose);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.12);
}

TEST_F(TrackerTest, TheFirstFixedAfterFloatHasNoEstimateYet) {
  ASSERT_TRUE(tracker.Update(Gga(5, 52.0, 9.0, 60.0, 50000.0), 0));
  tracker.Update(Gst(50000.0, 0.2), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.1), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.02);
  // From the next epoch on the receiver's doubt about the fix counts.
  tracker.Update(Gst(50000.1, 0.15), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.2), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_EQ(tracker.uncertain_fixed(), 1u);
}

TEST_F(TrackerTest, AnEstimateBeforeItsGgaCountsForThatGgaOnly) {
  // The GGA before is of another epoch: its fix quality says nothing about the estimate.
  ASSERT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 49999.9), 0));
  tracker.Update(Gst(50000.0, 0.15), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.1), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, AnEstimateOfALaterEpochDoesNotCount) {
  tracker.Update(Gst(50001.0, 0.15), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, AnEpochWithoutSigmasClearsTheEstimate) {
  ASSERT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0));
  tracker.Update(Gst(50000.0, 0.15), 0);
  tracker.Update(Gst(50000.5, std::nullopt), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, EstimatesAcrossMidnight) {
  ASSERT_TRUE(tracker.Update(Gga(4, 52.0, 9.0, 60.0, 86399.5), 0));
  tracker.Update(Gst(86399.5, 0.15), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 0.2), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, AnotherTalkerOfTheSameEpochTakesNoDoubtAway) {
  // An empty estimate of the same epoch keeps the one before.
  tracker.Update(Gst(50000.0, 0.15), 0);
  tracker.Update(Gst(50000.0, std::nullopt), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  // A smaller one of a single system does not replace the combined one.
  tracker.Update(Gst(50001.0, 0.15), 0);
  tracker.Update(Gst(50001.0, 0.01), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(tracker.last_uncertain_sigma(), 0.15);
  // The worse one coming second counts as well.
  tracker.Update(Gst(50002.0, 0.01), 0);
  tracker.Update(Gst(50002.0, 0.15), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50002.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, AnEstimateADayOldDoesNotCount) {
  // Same time of day, received a day before by the host's clock.
  tracker.Update(Gst(50000.0, 0.15), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 86400.0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.02);
  // Received just before, it counts.
  tracker.Update(Gst(50001.0, 0.15), 86400.9);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 86401.0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
}

TEST_F(TrackerTest, AnEstimateOfTheSameTimeADayLaterIsANewOne) {
  tracker.Update(Gst(50000.0, 0.01), 0);
  tracker.Update(Gst(50000.0, 0.15), 86400.0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 86400.0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
}

TEST(GnssTracker, ConfigErrorNamesFiguresThatTurnChecksOff) {
  EXPECT_EQ(ConfigError(GnssConfig{}), "");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  using Field = double GnssConfig::*;
  for (Field field : {&GnssConfig::accuracy_rtk_fixed_m, &GnssConfig::accuracy_rtk_float_m,
                      &GnssConfig::accuracy_dgps_m, &GnssConfig::accuracy_single_m,
                      &GnssConfig::accuracy_dead_reckoning_m, &GnssConfig::min_accuracy_not_fixed_m,
                      &GnssConfig::gst_max_age_s}) {
    for (double bad : {nan, inf, 0.0, -0.1}) {
      GnssConfig config;
      config.*field = bad;
      EXPECT_NE(ConfigError(config), "") << bad;
    }
  }
  GnssConfig off;
  off.gst_fixed_max_m = 0.0;
  EXPECT_EQ(ConfigError(off), "");
  for (double bad : {nan, inf, -0.1}) {
    GnssConfig config;
    config.gst_fixed_max_m = bad;
    EXPECT_NE(ConfigError(config), "") << bad;
  }
}

TEST(GnssTracker, ZeroLimitIgnoresTheEstimate) {
  GnssConfig config;
  config.gst_fixed_max_m = 0.0;
  GnssTracker tracker(config, LocalFrame(52.0, 9.0, 60.0));
  tracker.Update(Gst(50000.0, 0.5), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFixed);
}

TEST_F(TrackerTest, OldCorrectionsStayTheReasonBeforeTheEstimate) {
  tracker.Update(Gst(50000.0, 0.09), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0, 45.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_EQ(tracker.old_corrections(), 1u);
  EXPECT_EQ(tracker.uncertain_fixed(), 0u);
}

TEST_F(TrackerTest, FixedCountedAsFloatTakesNoSmallEstimate) {
  // The receiver is sure of its fix, but the corrections are old: the float nominal counts.
  tracker.Update(Gst(50000.0, 0.01), 0);
  auto pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0, 45.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->solution, Solution::kRtkFloat);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.3);
  // A doubted fix above the float nominal keeps the receiver's figure.
  tracker.Update(Gst(50001.0, 0.45), 0);
  pose = tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  ASSERT_TRUE(pose);
  EXPECT_DOUBLE_EQ(pose->accuracy_m, 0.45);
}

TEST_F(TrackerTest, StatisticsBySolutionUntilTaken) {
  tracker.Update(Gst(50000.0, 0.01), 0);
  tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50000.0), 0);
  tracker.Update(Gst(50001.0, 0.03), 0);
  tracker.Update(Gga(4, 52.0, 9.0, 60.0, 50001.0), 0);
  tracker.Update(Gst(50002.0, 0.2), 0);
  tracker.Update(Gga(5, 52.0, 9.0, 60.0, 50002.0), 0);
  tracker.Update(Gga(1, 52.0, 9.0, 60.0, 50004.0), 0);
  GstStats stats = tracker.TakeGstStats();
  EXPECT_EQ(stats.fixed.count, 2u);
  EXPECT_NEAR(stats.fixed.sum_m, 0.04, 1e-12);
  EXPECT_DOUBLE_EQ(stats.fixed.max_m, 0.03);
  EXPECT_EQ(stats.float_.count, 1u);
  EXPECT_DOUBLE_EQ(stats.float_.max_m, 0.2);
  EXPECT_EQ(stats.other.count, 0u);
  EXPECT_EQ(stats.without, 1u);
  GstStats empty = tracker.TakeGstStats();
  EXPECT_EQ(empty.fixed.count + empty.float_.count + empty.other.count + empty.without, 0u);
}

}  // namespace
}  // namespace tron
