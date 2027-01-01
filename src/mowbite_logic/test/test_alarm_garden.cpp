// The alarm in the garden: carried or rolled out of the areas from where it stands, alarm.pause and the settings.
#include <gtest/gtest.h>

#include <functional>

#include "logic_test_mower.h"
#include "mowbite_logic/alarm_part.h"

using namespace mowbite_logic;

namespace {

const double kParkedS = AlarmSettings().garden_minutes * 60;
constexpr double kPauseS = 3600;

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
    Run(kParkedS + 1);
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
  m.Run(kParkedS - 10);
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

// In a car or out of the WLAN there is no RTK: the localization has no position any more, the receiver still has one.
TEST(AlarmGarden, CarriedOffWithoutRtkIsTakenFarOut) {
  Garden m;
  m.Stand();
  const double limit = AlarmPart::kTakenFromDock + 2 * 3.0;
  const auto run = [&m](double by, double accuracy, double seconds) {
    for (int i = 0; i < seconds; ++i) {
      m.core.OnRoughFix(0, Outside(by), accuracy);
      m.Run(1);
    }
  };
  m.At(0, 999);
  run(200, 3.0, 30);
  EXPECT_FALSE(m.Alarmed()) << "nobody moved it";
  m.Lift(true);
  m.Run(1);
  m.Lift(false);
  run(limit - 1, 3.0, 30);
  run(200, 30.0, 30);
  EXPECT_FALSE(m.Alarmed()) << "not far or not good enough";
  run(200, 3.0, 5);
  run(0, 3.0, 2);
  run(200, 3.0, AlarmPart::kCarriedOutS);
  EXPECT_FALSE(m.Alarmed()) << "a jump shorter than kCarriedOutS";
  m.At(0);
  run(200, 3.0, 30);
  EXPECT_FALSE(m.Alarmed()) << "RTK fixed knows better";
  m.At(0, 999);
  m.Run(30);
  EXPECT_FALSE(m.Alarmed()) << "the last position is old";
  run(200, 3.0, AlarmPart::kCarriedOutS + 2);
  ASSERT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
  EXPECT_EQ(m.Of("ALARM", "reason"), "OUTSIDE_AREAS");
  EXPECT_NEAR(m.core.Alarm().Why()["distance"].get<double>(), 200, 1e-9);
  EXPECT_NEAR(m.core.Alarm().Why()["limit"].get<double>(), limit, 1e-9);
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
  m.Run(kParkedS + 5);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(60);
  EXPECT_EQ(m.Count("ALARM"), 1);
}

TEST(AlarmPause, NothingForSoLongThenItWatchesAgain) {
  Garden m;
  m.Stand();
  m.core.PauseAlarm(kPauseS, m.t, "app");
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  EXPECT_EQ(m.core.Alarm().PausedUntil(), m.Wall(m.t) + kPauseS);
  EXPECT_EQ(m.Count("ALARM"), 0);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(kPauseS - 700);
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
  EXPECT_TRUE(watched(1000, true, 1000 + kParkedS + 3));
  EXPECT_TRUE(watched(-5, true, kParkedS + 3));
  EXPECT_TRUE(watched(AlarmPart::kPauseMaxS + 100, true, kParkedS + 3));
  EXPECT_TRUE(watched(1000, false, kParkedS + 3));
}

// The settings with these changed.
json With(const json& change) {
  json settings = AlarmSettings().ToJson();
  settings.update(change);
  return settings;
}

TEST(AlarmSettings, OffThereIsNoAlarmAndOneThatStandsEnds) {
  Garden m;
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.Run(12);
  ASSERT_TRUE(m.Alarmed());
  m.core.SetAlarmSettings(With({{"enabled", false}}), "phone");
  EXPECT_FALSE(m.Alarmed());
  EXPECT_EQ(m.Of("ALARM", "client"), "phone");
  m.Lift(false);
  m.At(1.0);
  m.Run(kParkedS + 5);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.core.SetAlarmSettings(With(json::object()));
  m.Stand();
}

TEST(AlarmSettings, TheGardenAloneOff) {
  Garden m;
  m.core.SetAlarmSettings(With({{"garden", false}}));
  m.Run(kParkedS + 5);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  Mower docked;
  docked.core.SetAlarmSettings(With({{"garden", false}}));
  docked.Run(AlarmPart::kDockedS + 2);
  EXPECT_EQ(docked.core.Alarm().watch(), AlarmWatch::kDock);
}

TEST(AlarmSettings, TheStationAloneOff) {
  Mower docked;
  docked.core.SetAlarmSettings(With({{"dock", false}}));
  docked.Run(AlarmPart::kDockedS + 2);
  docked.hw.emergency_reason = kEmergencyLift;
  docked.Run(5);
  EXPECT_EQ(docked.core.Alarm().state(), AlarmState::kNone);
  Garden m;
  m.core.SetAlarmSettings(With({{"dock", false}}));
  m.Stand();
}

TEST(AlarmSettings, HowLongItStandsAndHowFarItIsOutside) {
  Garden m;
  m.core.SetAlarmSettings(With({{"garden_minutes", 0}, {"distance", 10}}));
  m.Run(2);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kGarden);
  m.Lift(true);
  m.At(Outside(9.9));
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
  m.At(Outside(10.1));
  m.Run(12);
  EXPECT_TRUE(m.Alarmed());
}

// On the station without dock_lift: nothing at the lift, taken once it is carried off, and nothing once it is back.
TEST(AlarmSettings, OnTheStationOnlyOnceItIsCarriedOff) {
  for (const bool back_first : {false, true}) {
    Mower m;
    m.core.SetAlarmSettings(With({{"dock_lift", false}}));
    m.Run(AlarmPart::kDockedS + 2);
    m.hw.emergency_reason = kEmergencyLift;
    m.Run(30);
    EXPECT_EQ(m.core.Alarm().state(), AlarmState::kNone);
    if (back_first) {
      m.hw.emergency_reason = 0;
      m.Run(AlarmPart::kDockedS + 2);
    }
    m.core.OnPose(Mower::PoseAt(kDock.x - 40));
    m.Run(3);
    EXPECT_EQ(m.core.Alarm().state(), back_first ? AlarmState::kNone : AlarmState::kTaken);
    EXPECT_EQ(m.Count("ALARM"), back_first ? 0 : 1);
  }
}

TEST(AlarmSettings, OutsideItsHoursItWatchesNothing) {
  Garden m;
  m.Stand();
  m.core.SetAlarmHours(false);
  m.Run(2);
  EXPECT_EQ(m.core.Alarm().watch(), AlarmWatch::kNone);
  m.Lift(true);
  m.At(Outside(5));
  m.Run(60);
  EXPECT_FALSE(m.Alarmed());
  m.Lift(false);
  m.At(1.0);
  m.core.SetAlarmHours(true);
  m.Stand();
}

TEST(AlarmSettings, WhatBeganWithinTheHoursGoesOnAfterThem) {
  for (const bool lift : {true, false}) {
    Mower m;
    m.core.SetAlarmSettings(With({{"dock_lift", lift}}));
    m.Run(AlarmPart::kDockedS + 2);
    m.hw.emergency_reason = kEmergencyLift;
    m.Run(3);
    m.core.SetAlarmHours(false);
    m.Run(3);
    m.core.OnPose(Mower::PoseAt(kDock.x - 40));
    m.Run(3);
    EXPECT_EQ(m.core.Alarm().state(), AlarmState::kTaken) << lift;
  }
}

TEST(AlarmSettings, TheSirenSoundsFromTakenForItsTime) {
  Garden m;
  m.core.SetAlarmSettings(With({{"siren", true}, {"siren_seconds", 30}}));
  m.Stand();
  m.Lift(true);
  m.Run(5);
  EXPECT_FALSE(m.core.Alarm().siren());
  m.At(Outside(5));
  for (int i = 0; i < 20 && !m.Alarmed(); ++i) m.Run(1);
  ASSERT_TRUE(m.core.Alarm().siren());
  m.Run(29);
  EXPECT_TRUE(m.core.Alarm().siren());
  const uint64_t before = m.core.Alarm().version();
  m.Run(1);
  EXPECT_FALSE(m.core.Alarm().siren());
  EXPECT_GT(m.core.Alarm().version(), before);
  EXPECT_TRUE(m.Alarmed());
}

// Carried out of the areas until it is taken.
void CarryOff(Garden& m) {
  m.Stand();
  m.Lift(true);
  m.At(Outside(5));
  m.Run(12);
  ASSERT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
}

TEST(AlarmSignals, TheLightsFlashFromTakenForTheirTimeUnlessSwitchedOff) {
  Garden m;
  CarryOff(m);
  EXPECT_TRUE(m.core.Alarm().light());
  EXPECT_FALSE(m.core.Alarm().siren());
  m.Run(AlarmSettings().light_seconds - 15);
  EXPECT_TRUE(m.core.Alarm().light());
  m.Run(15);
  EXPECT_FALSE(m.core.Alarm().light());
  EXPECT_TRUE(m.Alarmed());
  Garden off;
  off.core.SetAlarmSettings(With({{"light", false}}));
  CarryOff(off);
  EXPECT_FALSE(off.core.Alarm().light());
  Garden later;
  CarryOff(later);
  later.core.SetAlarmSettings(With({{"light", false}}));
  EXPECT_FALSE(later.core.Alarm().light());
  EXPECT_TRUE(later.Alarmed());
  Garden cleared;
  CarryOff(cleared);
  cleared.core.ClearAlarm();
  EXPECT_FALSE(cleared.core.Alarm().light());
}

TEST(AlarmSignals, FromMovedOnTheStationOnlyWhenTheUserWantsIt) {
  const auto lifted = [](const json& change) {
    Mower m;
    m.core.SetAlarmSettings(With(change));
    m.Run(AlarmPart::kDockedS + 2);
    m.hw.emergency_reason = kEmergencyLift;
    m.Run(3);
    EXPECT_EQ(m.core.Alarm().state(), AlarmState::kMoved);
    return std::pair(m.core.Alarm().siren(), m.core.Alarm().light());
  };
  EXPECT_EQ(lifted({{"siren", true}}), std::pair(false, false));
  EXPECT_EQ(lifted({{"siren", true}, {"siren_from", "moved"}}), std::pair(true, false));
  EXPECT_EQ(lifted({{"siren_from", "moved"}, {"light_from", "moved"}}), std::pair(false, true));
}

TEST(AlarmSignals, TheUserRaisesItInEveryStateWhateverTheSettings) {
  Garden m;
  m.core.SetAlarmSettings(With({{"enabled", false}, {"light", false}}));
  EXPECT_TRUE(m.core.RaiseAlarm(true, true, false, m.t, "phone"));
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
  EXPECT_EQ(m.Of("ALARM", "reason"), "RAISED");
  EXPECT_EQ(m.Of("ALARM", "client"), "phone");
  EXPECT_TRUE(m.core.Alarm().siren() && m.core.Alarm().light());
  m.Run(3);
  EXPECT_TRUE(m.core.Alarm().siren());
  // Another setting leaves its signals alone.
  m.core.SetAlarmSettings(With({{"enabled", false}, {"light", false}, {"siren_seconds", 30}}));
  m.Run(1);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
  EXPECT_TRUE(m.core.Alarm().siren() && m.core.Alarm().light());
  EXPECT_TRUE(m.core.ClearAlarm());
  EXPECT_FALSE(m.core.Alarm().siren() || m.core.Alarm().light());
}

TEST(AlarmSignals, RaisedAgainOnlyTheSignalsBeginAnew) {
  Garden m;
  CarryOff(m);
  const int told = m.Count("ALARM");
  EXPECT_FALSE(m.core.RaiseAlarm(true, false, false, m.t));
  EXPECT_TRUE(m.core.Alarm().siren());
  EXPECT_FALSE(m.core.Alarm().light());
  EXPECT_EQ(m.core.Alarm().Why()["reason"], "OUTSIDE_AREAS");
  m.Run(1);
  EXPECT_EQ(m.Count("ALARM"), told);
}

TEST(AlarmSignals, ARestartOffTheStationBeginsThemAnew) {
  const json taken = {{"state", "taken"}, {"since", 1700000000}, {"reason", "OUTSIDE_AREAS"}};
  Garden off;
  off.core.SetAlarmSettings(With({{"siren", true}}));
  off.core.RestoreAlarm(taken);
  EXPECT_FALSE(off.core.Alarm().siren());
  off.Run(1);
  EXPECT_TRUE(off.core.Alarm().siren() && off.core.Alarm().light());
  // Back on the station nobody needs them, and moved has none.
  Mower docked;
  docked.core.SetAlarmSettings(With({{"siren", true}}));
  docked.core.RestoreAlarm(taken);
  docked.Run(5);
  EXPECT_FALSE(docked.core.Alarm().siren() || docked.core.Alarm().light());
  Garden moved;
  moved.core.SetAlarmSettings(With({{"siren", true}, {"siren_from", "moved"}}));
  moved.core.RestoreAlarm({{"state", "moved"}, {"since", 1700000000}});
  moved.Run(5);
  EXPECT_FALSE(moved.core.Alarm().siren());
}

TEST(AlarmSignals, PhotosGoOnUntilTheAlarmEndsSlowerAfterTenMinutes) {
  Garden m;
  CarryOff(m);
  EXPECT_EQ(m.core.Alarm().photos_every(), 0) << "off without the setting";
  Garden on;
  on.core.SetAlarmSettings(With({{"photos", true}, {"photos_seconds", 7}}));
  on.Stand();
  EXPECT_EQ(on.core.Alarm().photos_every(), 0);
  CarryOff(on);
  EXPECT_EQ(on.core.Alarm().photos_every(), 7);
  on.Run(AlarmPart::kPhotosFastS - 15);
  EXPECT_EQ(on.core.Alarm().photos_every(), 7);
  const uint64_t before = on.core.Alarm().version();
  on.Run(15);
  EXPECT_EQ(on.core.Alarm().photos_every(), AlarmPart::kPhotosSlowS);
  EXPECT_GT(on.core.Alarm().version(), before);
  on.Run(4000);
  EXPECT_EQ(on.core.Alarm().photos_every(), AlarmPart::kPhotosSlowS);
  on.core.ClearAlarm();
  EXPECT_EQ(on.core.Alarm().photos_every(), 0);
}

TEST(AlarmSignals, PhotosBeginWhereTheUserWantsThemAndEndWithTheSetting) {
  const auto lifted = [](const json& change) {
    Mower m;
    m.core.SetAlarmSettings(With(change));
    m.Run(AlarmPart::kDockedS + 2);
    m.hw.emergency_reason = kEmergencyLift;
    m.Run(3);
    return m.core.Alarm().photos_every();
  };
  EXPECT_EQ(lifted({{"photos", true}}), 5);
  EXPECT_EQ(lifted({{"photos", true}, {"photos_from", "taken"}}), 0);
  Garden m;
  m.core.RaiseAlarm(false, false, true, m.t);
  EXPECT_EQ(m.core.Alarm().photos_every(), 5);
  m.core.SetAlarmSettings(With({{"photos", true}}));
  EXPECT_EQ(m.core.Alarm().photos_every(), 5);
  m.core.SetAlarmSettings(With({{"photos", false}}));
  EXPECT_EQ(m.core.Alarm().photos_every(), 0);
}

TEST(AlarmSignals, TheModemIsWantedWhileAnAlarmStands) {
  Garden m;
  m.Stand();
  EXPECT_FALSE(m.core.Alarm().mobile());
  CarryOff(m);
  EXPECT_TRUE(m.core.Alarm().mobile());
  m.core.SetAlarmSettings(With({{"mobile", false}}));
  EXPECT_FALSE(m.core.Alarm().mobile());
  m.core.SetAlarmSettings(With({{"mobile", true}}));
  EXPECT_TRUE(m.core.Alarm().mobile());
  m.core.ClearAlarm();
  EXPECT_FALSE(m.core.Alarm().mobile());

  Mower restarted;
  restarted.core.RestoreAlarm({{"state", "moved"}, {"since", 1700000000}});
  EXPECT_TRUE(restarted.core.Alarm().mobile());
}

TEST(AlarmSignals, ReportsTellThePositionWhileTakenAndThePicturesWhilePhotosAreTaken) {
  Garden m;
  m.Stand();
  EXPECT_TRUE(m.core.Alarm().Report().is_null());
  CarryOff(m);
  EXPECT_EQ(m.core.Alarm().Report(), (json{{"seconds", 300}, {"position", true}, {"photos", false}}));
  m.core.SetAlarmSettings(With({{"report_minutes", 2}, {"report_position", false}, {"report_photos", true}}));
  EXPECT_TRUE(m.core.Alarm().Report().is_null()) << "no photos are taken";
  m.core.ClearAlarm();
  m.core.RaiseAlarm(false, false, true, m.t);
  EXPECT_EQ(m.core.Alarm().Report(), (json{{"seconds", 120}, {"position", false}, {"photos", true}}));
  m.core.ClearAlarm();
  EXPECT_TRUE(m.core.Alarm().Report().is_null());

  Mower lifted;
  lifted.core.SetAlarmSettings(With({{"photos", true}, {"report_photos", true}}));
  lifted.Run(AlarmPart::kDockedS + 2);
  lifted.hw.emergency_reason = kEmergencyLift;
  lifted.Run(3);
  EXPECT_EQ(lifted.core.Alarm().Report(), (json{{"seconds", 300}, {"position", false}, {"photos", true}}));
}

TEST(AlarmSignals, ReportsAreFewerAfterAnHour) {
  Garden m;
  m.core.SetAlarmSettings(With({{"report_minutes", 1}}));
  m.core.RaiseAlarm(false, false, false, m.t);
  m.Run(AlarmPart::kReportFastS - 5);
  EXPECT_EQ(m.core.Alarm().Report()["seconds"], 60);
  const uint64_t before = m.core.Alarm().version();
  m.Run(10);
  EXPECT_EQ(m.core.Alarm().Report()["seconds"], AlarmPart::kReportSlowS);
  EXPECT_GT(m.core.Alarm().version(), before);
  m.core.SetAlarmSettings(With({{"report_minutes", 60}}));
  EXPECT_EQ(m.core.Alarm().Report()["seconds"], 3600);
}

TEST(AlarmSignals, TheEventOfTheCodeNamesWhatAndHowLong) {
  Garden m;
  m.core.TellAlarmCode("code_locked", 300, "button");
  m.Run(1);
  EXPECT_EQ(m.Of("ALARM_SETTINGS", "what"), "code_locked");
  EXPECT_EQ(m.Of("ALARM_SETTINGS", "seconds"), 300);
  EXPECT_EQ(m.Of("ALARM_SETTINGS", "client"), "button");
}

TEST(AlarmSettings, TheSirenEndsWithTheAlarmOrItsSetting) {
  const std::vector<std::function<void(Garden&)>> ends = {
      [](Garden& m) { m.core.ClearAlarm(); }, [](Garden& m) { m.core.PauseAlarm(600, m.t); },
      [](Garden& m) { m.core.SetAlarmSettings(With({{"siren", false}})); },
      [](Garden& m) { m.core.SetAlarmSettings(With({{"siren", true}, {"enabled", false}})); }};
  for (const auto& end : ends) {
    Garden m;
    m.core.SetAlarmSettings(With({{"siren", true}}));
    m.Stand();
    m.Lift(true);
    m.At(Outside(5));
    m.Run(12);
    ASSERT_TRUE(m.core.Alarm().siren());
    end(m);
    EXPECT_FALSE(m.core.Alarm().siren());
  }
  // Without the setting it stays silent, and moved on the station has none.
  Garden quiet;
  quiet.Stand();
  quiet.Lift(true);
  quiet.At(Outside(5));
  quiet.Run(12);
  EXPECT_TRUE(quiet.Alarmed());
  EXPECT_FALSE(quiet.core.Alarm().siren());
  Mower docked;
  docked.core.SetAlarmSettings(With({{"siren", true}}));
  docked.Run(AlarmPart::kDockedS + 2);
  docked.hw.emergency_reason = kEmergencyLift;
  docked.Run(3);
  EXPECT_EQ(docked.core.Alarm().state(), AlarmState::kMoved);
  EXPECT_FALSE(docked.core.Alarm().siren());
}

TEST(AlarmSettings, TakesWhatFitsAllOrNothing) {
  AlarmSettings settings;
  std::string field, reason;
  EXPECT_TRUE(settings.Take({{"distance", 5}, {"hours", {{"mode", "time"}, {"from", "21:30"}, {"to", "06:00"}}}},
                            &field, &reason));
  EXPECT_EQ(settings.distance, 5);
  EXPECT_EQ(settings.ToJson()["hours"], json({{"mode", "time"}, {"from", "21:30"}, {"to", "06:00"}}));
  EXPECT_TRUE(settings.garden);
  const json before = settings.ToJson();
  // What it says of itself it takes again.
  EXPECT_TRUE(settings.Take(before, &field, &reason)) << field << " " << reason;
  EXPECT_EQ(settings.ToJson(), before);
  const std::vector<std::pair<json, std::string>> bad = {
      {{{"garden", false}, {"distance", 0.5}}, "distance"},
      {{{"garden_minutes", 61}}, "garden_minutes"},
      {{{"siren_seconds", 601}}, "siren_seconds"},
      {{{"pause_minutes", 5}}, "pause_minutes"},
      {{{"enabled", 1}}, "enabled"},
      {{{"loud", true}}, "loud"},
      {{{"hours", {{"mode", "never"}}}}, "hours"},
      {{{"hours", {{"mode", "time"}, {"from", "21:30"}}}}, "hours.to"},
      {{{"hours", {{"mode", "time"}, {"from", "21:30"}, {"to", "21:30"}}}}, "hours.to"},
      {json::array(), ""}};
  for (const auto& [change, at] : bad) {
    EXPECT_FALSE(settings.Take(change, &field, &reason)) << change;
    EXPECT_EQ(field, at) << change;
    EXPECT_FALSE(reason.empty()) << change;
    EXPECT_EQ(settings.ToJson(), before) << change;
  }
}

TEST(AlarmSettings, WithoutAClockOrAPlaceItWatches) {
  AlarmSettings settings;
  std::string field, reason;
  mowbite_time::QuietState state;
  EXPECT_TRUE(settings.Watches(state));
  ASSERT_TRUE(settings.Take({{"hours", {{"mode", "dark"}}}}, &field, &reason));
  EXPECT_FALSE(settings.Watches(state));
  state.now = true;
  EXPECT_TRUE(settings.Watches(state));
  for (const char* off : {"clock_unsafe", "no_datum"}) {
    state = {};
    state.off_reason = off;
    EXPECT_TRUE(settings.Watches(state)) << off;
  }
}

// A station 6 m outside of the areas: lifted there is not carried off, 3 m further is.
TEST(AlarmSettings, AStationOutsideOfTheAreasIsNoWayCarried) {
  Mower m;
  m.core.SetAlarmSettings(With({{"dock_lift", false}, {"distance", 1}}));
  const double edge = kDock.x - 6;
  m.core.OnDrivableAreas({{{edge, -5}, {edge, 5}, {edge - 14, 5}, {edge - 14, -5}}}, {});
  m.Run(AlarmPart::kDockedS + 2);
  m.hw.emergency_reason = kEmergencyLift;
  m.Run(5);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kNone);
  PoseSnapshot carried = Mower::PoseAt(kDock.x + 3);
  carried.position_accuracy = 2;
  m.core.OnPose(carried);
  m.Run(3);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kNone);
  m.core.OnPose(Mower::PoseAt(kDock.x + 3));
  m.Run(3);
  EXPECT_EQ(m.core.Alarm().state(), AlarmState::kTaken);
}

TEST(AlarmSettings, EveryChangeAndPauseIsTold) {
  Garden m;
  const auto told = [&m] {
    m.Collect();
    return m.Count("ALARM_SETTINGS");
  };
  const auto last = [&m](const char* key) { return m.Of("ALARM_SETTINGS", key); };
  m.core.RestoreAlarmSettings(With({{"distance", 4}}));
  EXPECT_EQ(told(), 0);
  m.core.SetAlarmSettings(With({{"distance", 4}}), "phone");
  EXPECT_EQ(told(), 0);
  m.core.SetAlarmSettings(With({{"garden", false}}), "phone");
  EXPECT_EQ(told(), 1);
  EXPECT_EQ(last("what"), "changed");
  EXPECT_EQ(last("changed"), json({"garden", "distance"}));
  EXPECT_EQ(last("client"), "phone");
  m.core.SetAlarmSettings(With({{"enabled", false}}));
  EXPECT_EQ(last("what"), "off");
  m.core.SetAlarmSettings(With(json::object()));
  EXPECT_EQ(last("what"), "on");
  m.core.PauseAlarm(600, m.t, "phone");
  EXPECT_EQ(last("what"), "paused");
  EXPECT_EQ(last("seconds"), 600);
  m.core.PauseAlarm(0, m.t);
  EXPECT_EQ(last("what"), "resumed");
  m.core.PauseAlarm(0, m.t);
  EXPECT_EQ(told(), 5);
}

}  // namespace
