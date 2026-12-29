// The alarm in the garden: carried or rolled out of the areas from where it stands, and alarm.pause.
#include <gtest/gtest.h>

#include <functional>

#include "logic_test_mower.h"
#include "mowbite_logic/alarm_part.h"

using namespace mowbite_logic;

namespace {

// The mower switched on in the garden off the station, no drive of its own yet.
struct Garden : Mower {
  Garden() {
    hw.dock_contact = hw.dock_contact_raw = false;
    At(1.0);
    Run(1);
  }

  void At(double y, double accuracy = 0.02) {
    PoseSnapshot pose = PoseAt(1.0);
    pose.y = y;
    pose.position_accuracy = static_cast<float>(accuracy);
    core.OnPose(pose);
  }
  void Lift(bool on) {
    hw.emergency = on;
    hw.emergency_reason = on ? kEmergencyLift : 0;
  }
  void Wheels(int left, int right) {
    hw.left.ok = hw.right.ok = true;
    hw.left.rpm = static_cast<int16_t>(left);
    hw.right.rpm = static_cast<int16_t>(right);
  }
  void Stand() {
    Run(AlarmPart::kParkedS + 1);
    ASSERT_EQ(core.Alarm().watch(), AlarmWatch::kGarden);
  }
  bool Alarmed() const {
    return core.Alarm().state() != AlarmState::kNone;
  }
};

// The lawn ends at y = -2: so far outside of it.
double Outside(double by) {
  return -2.0 - by;
}

TEST(AlarmGarden, CarriedOutIsTakenAfterTenSeconds) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.Run(5);
  m.At(Outside(2.5));
  m.Run(AlarmPart::kCarriedOutS);
  EXPECT_FALSE(m.Alarmed());
  m.Run(2);
  ASSERT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
  EXPECT_EQ(m.Count("ALARM"), 1);
  EXPECT_EQ(m.Of("ALARM", "state"), "taken");
  EXPECT_EQ(m.Of("ALARM", "reason"), "OUTSIDE_AREAS");
  // The first tick more than kCarriedOutS after the first one outside.
  EXPECT_NEAR(m.Of("ALARM", "since").get<double>(), static_cast<double>(m.Wall(m.t)), 1);
  EXPECT_NEAR(m.core.Alarm().Why()["distance"].get<double>(), 2.5, 1e-9);
  EXPECT_NEAR(m.core.Alarm().Why()["limit"].get<double>(), 2.04, 1e-6);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  // Told once, whatever goes on.
  m.At(Outside(200));
  m.Run(600);
  EXPECT_EQ(m.Count("ALARM"), 1);
}

TEST(AlarmGarden, LiftedAndCarriedAboutInsideStaysQuiet) {
  Garden m;
  m.Stand();
  for (const int lift : {kEmergencyLift, kEmergencyLiftMultiple}) {
    m.hw.emergency = true;
    m.hw.emergency_reason = lift;
    for (const double y : {1.9, -1.9, Outside(1.9)}) {
      m.At(y);
      m.Run(300);
    }
  }
  EXPECT_FALSE(m.Alarmed());
}

TEST(AlarmGarden, AJumpOfThePositionAloneIsNothing) {
  Garden m;
  m.Stand();
  m.At(Outside(20));
  m.Run(600);
  EXPECT_FALSE(m.Alarmed());
}

TEST(AlarmGarden, StandingLessThanFiveMinutesIsNothing) {
  Garden m;
  m.Run(AlarmPart::kParkedS - 10);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(600);
  EXPECT_FALSE(m.Alarmed());
}

TEST(AlarmGarden, WatchesNothingThatStandsOutside) {
  Garden m;
  m.At(Outside(1.0));
  m.Run(600);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
}

TEST(AlarmGarden, APoorPositionWidensTheLimitOrCountsForNothing) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5.9), 2.0);
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
  m.At(Outside(40), 6.0);
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
  m.At(Outside(6.1), 2.0);
  m.Run(12);
  EXPECT_TRUE(m.Alarmed());
}

// Under a roof on the way out: what was seen before still counts.
TEST(AlarmGarden, WithoutAPositionInBetweenItStillCounts) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(3));
  m.Run(2);
  m.At(Outside(3), 50);
  m.Run(20);
  EXPECT_FALSE(m.Alarmed());
  m.At(Outside(30), 1.0);
  m.Run(1);
  EXPECT_TRUE(m.Alarmed());
}

TEST(AlarmGarden, RolledAwayOnItsWheels) {
  for (const auto& [left, right] : {std::pair{20, 20}, std::pair{0, -AlarmPart::kRollRpm}}) {
    Garden m;
    m.Stand();
    m.Wheels(left, right);
    m.Run(AlarmPart::kRollS + 1);
    m.At(Outside(3));
    m.Run(12);
    EXPECT_TRUE(m.Alarmed()) << left << " " << right;
  }
  // A nudge, and wheels that hold their place.
  for (const auto& [rpm, seconds] : {std::pair{20, 1}, std::pair{AlarmPart::kRollRpm - 1, 60}}) {
    Garden m;
    m.Stand();
    m.Wheels(rpm, rpm);
    m.Run(seconds);
    m.Wheels(0, 0);
    m.At(Outside(3));
    m.Run(60);
    EXPECT_FALSE(m.Alarmed()) << rpm;
  }
}

TEST(AlarmGarden, PutDownInsideForAMinuteForgetsTheLift) {
  for (const bool long_enough : {false, true}) {
    Garden m;
    m.Stand();
    m.Lift(true);
    m.Run(10);
    m.Lift(false);
    m.Run(long_enough ? AlarmPart::kPutDownS + 2 : AlarmPart::kPutDownS - 5);
    m.At(Outside(5));
    m.Run(60);
    EXPECT_EQ(m.Alarmed(), !long_enough);
  }
}

// Grabbed while it mows: no five minutes to wait, also after a STOP first.
TEST(AlarmGarden, GrabbedWhileItMows) {
  for (const bool stop_first : {false, true}) {
    Garden m;
    m.hw.dock_contact = m.hw.dock_contact_raw = true;
    m.core.OnPose(Mower::PoseAt(kDock.x));
    m.Run(1);
    m.Mow(1);
    EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
    m.hw.emergency = true;
    m.hw.emergency_reason = stop_first ? kEmergencyStop : kEmergencyLift;
    m.Run(3);
    EXPECT_EQ(m.core.RobotState().state, "PAUSED");
    EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kGarden);
    m.hw.emergency_reason |= kEmergencyLift;
    m.Run(5);
    m.At(Outside(4));
    m.Run(12);
    EXPECT_EQ(m.core.Alarm().state(), AlarmState::kTaken) << stop_first;
  }
}

// It goes on by itself: what was lifted before is forgotten, and a drive raises nothing.
TEST(AlarmGarden, GoingOnMowingForgetsTheLift) {
  Garden m;
  m.hw.dock_contact = m.hw.dock_contact_raw = true;
  m.core.OnPose(Mower::PoseAt(kDock.x));
  m.Run(1);
  m.Mow(1);
  m.Lift(true);
  m.Run(5);
  m.Lift(false);
  m.Run(2);
  ASSERT_TRUE(m.core.Command("mowing.continue", json::object()).accepted);
  m.Run(3);
  ASSERT_TRUE(m.core.Mowing());
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  ASSERT_TRUE(m.core.Command("mowing.pause", json::object()).accepted);
  m.Run(3);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kGarden);
  m.At(Outside(5));
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
}

TEST(AlarmGarden, WithoutTelemetryOrAreasNothing) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.hw.telemetry_ok = false;
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
  Garden bare;
  bare.core.OnDrivableAreas({}, {});
  bare.Run(600);
  EXPECT_EQ(bare.core.Alarm().watch(), AlarmWatch::kNone);
}

TEST(AlarmGarden, OnTheContactsTheStationIsWatched) {
  Garden m;
  m.Stand();
  m.hw.dock_contact = m.hw.dock_contact_raw = true;
  m.core.OnPose(Mower::PoseAt(kDock.x));
  m.Run(5);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Run(AlarmPart::kDockedS);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kDock);
}

TEST(AlarmGarden, ClearedItWatchesAgainOnlyFromInside) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.Run(12);
  ASSERT_TRUE(m.Alarmed());
  ASSERT_TRUE(m.core.ClearAlarm("app"));
  m.Run(600);
  EXPECT_FALSE(m.Alarmed());
  m.Lift(false);
  m.At(1.0);
  m.Stand();
}

TEST(AlarmGarden, WhileTheAlarmStandsNoSecondOne) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.Run(12);
  ASSERT_TRUE(m.Alarmed());
  m.Lift(false);
  m.At(1.0);
  m.Run(AlarmPart::kParkedS + 5);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(60);
  EXPECT_EQ(m.Count("ALARM"), 1);
}

TEST(AlarmPause, NothingForSoLongThenItWatchesAgain) {
  Garden m;
  m.Stand();
  m.core.PauseAlarm(AlarmPart::kPauseS, m.t, "app");
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  EXPECT_EQ(m.core.Alarm().PausedUntil(), m.Wall(m.t) + AlarmPart::kPauseS);
  EXPECT_EQ(m.Count("ALARM"), 0);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(AlarmPart::kPauseS - 700);
  m.Lift(false);
  m.At(1.0);
  m.Run(690);
  EXPECT_FALSE(m.Alarmed());
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  const uint64_t before = m.core.Alarm().version();
  m.Run(15);
  EXPECT_TRUE(m.core.Alarm().PausedUntil().is_null());
  EXPECT_GT(m.core.Alarm().version(), before);
  m.Stand();
}

TEST(AlarmPause, AlsoAtTheStationAndZeroEndsIt) {
  Mower m;
  m.Run(AlarmPart::kDockedS + 2);
  ASSERT_EQ(m.core.Alarm().watch(), AlarmWatch::kDock);
  m.core.PauseAlarm(600, m.t);
  m.Run(AlarmPart::kDockedS + 2);
  m.hw.emergency_reason = kEmergencyLift;
  m.Run(2);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kNone);
  m.hw.emergency_reason = 0;
  m.core.PauseAlarm(0, m.t);
  EXPECT_TRUE(m.core.Alarm().PausedUntil().is_null());
  m.Run(AlarmPart::kDockedS + 2);
  m.hw.emergency_reason = kEmergencyLift;
  m.Run(2);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kMoved);
}

TEST(AlarmPause, EndsAnAlarmThatStands) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.Run(12);
  ASSERT_TRUE(m.Alarmed());
  m.core.PauseAlarm(600, m.t, "phone");
  EXPECT_FALSE(m.Alarmed());
  EXPECT_EQ(m.Of("ALARM", "reason"), "CLEARED");
  EXPECT_EQ(m.Of("ALARM", "client"), "phone");
}

// Over a restart the clock tells what is left; a time no pause can have, or no clock, pauses nothing.
TEST(AlarmPause, OverARestart) {
  const auto watched = [](double left, bool clock, double run) {
    Garden m;
    m.core.OnClock(clock, clock ? "" : "no time yet", kMorning);
    m.core.RestoreAlarm({{"state", "none"}, {"since", nullptr}, {"paused_until", m.Wall(m.t + left)}});
    m.Run(run);
    return m.core.Alarm().watch() == AlarmWatch::kGarden;
  };
  EXPECT_FALSE(watched(1000, true, 990));
  EXPECT_TRUE(watched(1000, true, 1000 + AlarmPart::kParkedS + 3));
  EXPECT_TRUE(watched(-5, true, AlarmPart::kParkedS + 3));
  EXPECT_TRUE(watched(AlarmPart::kPauseS + 100, true, AlarmPart::kParkedS + 3));
  EXPECT_TRUE(watched(1000, false, AlarmPart::kParkedS + 3));
}

}  // namespace
