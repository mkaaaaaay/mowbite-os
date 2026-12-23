#include <gtest/gtest.h>

#include <deque>

#include "mowbite_logic/dock_learner.h"

using namespace mowbite_logic;

namespace {

DockedSample At(double along, double across, double heading_deg = 0.0) {
  DockedSample sample;
  sample.station = StationOffset{along, across, heading_deg * M_PI / 180.0};
  return sample;
}

json Docked(double charge_s, double current, int nudges = 0) {
  return json{{"result", "docked"}, {"nudges", nudges}, {"contact", {{"charge_s", charge_s}, {"current", current}}}};
}

}  // namespace

TEST(DockLearner, LearnsTheMedianFromThreeSamples) {
  DockLearner learner;
  learner.AddDocked(At(0.01, 0.02));
  learner.AddDocked(At(0.03, -0.01));
  EXPECT_FALSE(learner.Station());
  learner.AddDocked(At(0.02, 0.01, 1.0));
  const auto station = learner.Station();
  ASSERT_TRUE(station);
  EXPECT_DOUBLE_EQ(station->along, 0.02);
  EXPECT_DOUBLE_EQ(station->across, 0.01);
  EXPECT_DOUBLE_EQ(station->heading, 0.0);
}

TEST(DockLearner, KeepsTheLastFiveSamples) {
  DockLearner learner;
  for (int i = 0; i < 5; i++) learner.AddDocked(At(0.04, 0.0));
  for (int i = 0; i < 3; i++) learner.AddDocked(At(0.0, 0.0));
  ASSERT_TRUE(learner.Station());
  EXPECT_DOUBLE_EQ(learner.Station()->along, 0.0);
}

TEST(DockLearner, AMedianBeyondTheLimitsMovesNothing) {
  DockLearner learner;
  for (int i = 0; i < 3; i++) learner.AddDocked(At(0.0, 0.031));
  EXPECT_FALSE(learner.Station());
  ASSERT_TRUE(learner.StationMedian());
  EXPECT_DOUBLE_EQ(learner.StationMedian()->across, 0.031);
  DockLearner turned;
  for (int i = 0; i < 3; i++) turned.AddDocked(At(0.0, 0.0, 3.5));
  EXPECT_FALSE(turned.Station());
  DockLearner along;
  for (int i = 0; i < 3; i++) along.AddDocked(At(-0.06, 0.0));
  EXPECT_FALSE(along.Station());
}

TEST(DockLearner, ThreeInARowOutsideTellOnce) {
  DockLearner learner;
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.05)));
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.05)));
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.0)));
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.05)));
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.05)));
  EXPECT_TRUE(learner.AddDocked(At(0.0, 0.05)));
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.05)));
  // One within the limits ends the row, the next row tells again.
  EXPECT_FALSE(learner.AddDocked(At(0.0, 0.0)));
  learner.AddDocked(At(0.1, 0.0));
  learner.AddDocked(At(0.1, 0.0));
  EXPECT_TRUE(learner.AddDocked(At(0.1, 0.0)));
}

TEST(DockLearner, ContactEndStaysBetweenTheStationAndTheOvershoot) {
  DockLearner learner;
  DockedSample s;
  for (double v : {-0.01, -0.02, -0.015}) {
    s.contact_along = v;
    learner.AddDocked(s);
  }
  ASSERT_TRUE(learner.ContactEnd(0.05));
  EXPECT_NEAR(*learner.ContactEnd(0.05), 0.015, 1e-9);
  DockLearner early;
  for (double v : {-0.08, -0.07, -0.09}) {
    s.contact_along = v;
    early.AddDocked(s);
  }
  EXPECT_DOUBLE_EQ(*early.ContactEnd(0.05), 0.0);
  DockLearner late;
  for (double v : {0.04, 0.05, 0.045}) {
    s.contact_along = v;
    late.AddDocked(s);
  }
  EXPECT_DOUBLE_EQ(*late.ContactEnd(0.05), 0.05);
}

TEST(DockLearner, OdometryOffsetWithinItsLimit) {
  DockLearner learner;
  DockedSample s;
  for (double v : {0.05, 0.04, 0.06}) {
    s.odometry = v;
    learner.AddDocked(s);
  }
  EXPECT_DOUBLE_EQ(*learner.OdometryOffset(), 0.02);
  DockLearner small;
  for (double v : {-0.01, -0.012, -0.008}) {
    s.odometry = v;
    small.AddDocked(s);
  }
  EXPECT_NEAR(*small.OdometryOffset(), -0.01, 1e-9);
}

TEST(DockLearner, ResetForgetsTheSamplesNotTheLosses) {
  DockLearner learner;
  for (int i = 0; i < 3; i++) learner.AddDocked(At(0.01, 0.0));
  learner.AddLoss(1000);
  const uint64_t before = learner.version();
  learner.Reset();
  EXPECT_GT(learner.version(), before);
  EXPECT_FALSE(learner.Station());
  EXPECT_EQ(learner.LossesSince(0), 1);
}

TEST(DockLearner, RestoresWhatItSaved) {
  DockLearner learner;
  DockedSample s = At(0.01, 0.02, 1.0);
  s.contact_along = -0.01;
  s.odometry = 0.005;
  for (int i = 0; i < 3; i++) learner.AddDocked(s);
  learner.AddLoss(500);
  learner.ContactsCheckDue(ContactQuality{std::nullopt, std::nullopt, 3, 0}, 5.0, 700);
  DockLearner back;
  back.Restore(json::parse(learner.ToJson().dump()));
  EXPECT_EQ(back.ToJson(), learner.ToJson());
  ASSERT_TRUE(back.Station());
  EXPECT_DOUBLE_EQ(back.Station()->across, 0.02);
  // A broken file leaves nothing.
  back.Restore(json{{"station", {{0.0, "x", 0.0}}}, {"contact", {"a"}}, {"losses", {1.5}}});
  EXPECT_FALSE(back.StationMedian());
  EXPECT_FALSE(back.ContactMedian());
  EXPECT_EQ(back.LossesSince(0), 0);
}

TEST(DockLearner, ContactsCheckAtMostOnceAWeek) {
  DockLearner learner;
  const ContactQuality good{4.0, 1.5, 2, 2};
  EXPECT_FALSE(learner.ContactsCheckDue(good, 5.0, 1000));
  const ContactQuality slow{10.5, 1.5, 0, 0};
  EXPECT_TRUE(learner.ContactsCheckDue(slow, 5.0, 1000));
  EXPECT_FALSE(learner.ContactsCheckDue(slow, 5.0, 1000 + 6 * 86400));
  EXPECT_TRUE(learner.ContactsCheckDue(ContactQuality{std::nullopt, std::nullopt, 3, 0}, 5.0, 1000 + 7 * 86400));
  DockLearner nudged;
  EXPECT_TRUE(nudged.ContactsCheckDue(ContactQuality{std::nullopt, std::nullopt, 0, 3}, 5.0, 0));
}

TEST(DockLearner, QualityFromTheLastTenTriesAndAWeekOfLosses) {
  std::deque<json> tries;
  for (int i = 0; i < 5; i++) tries.push_back(Docked(20.0, 0.5, 1));
  for (int i = 0; i < 10; i++) tries.push_back(Docked(4.0 + i % 3, 1.2));
  tries.push_back(json{{"result", "retry"}, {"nudges", 1}, {"contact", nullptr}});
  DockLearner learner;
  const int64_t now = 30 * 86400;
  learner.AddLoss(now - 8 * 86400);
  learner.AddLoss(now - 6 * 86400);
  learner.AddLoss(now - 1);
  const ContactQuality q = ContactQualityOf(tries, learner, now);
  ASSERT_TRUE(q.confirm_time);
  EXPECT_DOUBLE_EQ(*q.confirm_time, 5.0);
  EXPECT_DOUBLE_EQ(*q.current, 1.2);
  EXPECT_EQ(q.nudges, 1);
  EXPECT_EQ(q.losses, 2);
}

TEST(DockLearner, ContactEndFollowsTheMovedLine) {
  DockLearner learner;
  DockedSample s;
  for (double v : {0.0, 0.0, 0.0}) {
    s.contact_along = v;
    learner.AddDocked(s);
  }
  EXPECT_NEAR(*learner.ContactEnd(0.05, 0.02), 0.01, 1e-9);
  EXPECT_DOUBLE_EQ(*learner.ContactEnd(0.05, 0.04), 0.0);
}

TEST(DockLearner, AnotherStationForgetsTheSamples) {
  DockLearner learner;
  learner.SetStation(1.0, 2.0, 0.5);
  for (int i = 0; i < 3; i++) learner.AddDocked(At(0.01, 0.0));
  learner.SetStation(1.0005, 2.0, 0.5);
  EXPECT_TRUE(learner.Station());
  const json saved = learner.ToJson();
  learner.SetStation(1.1, 2.0, 0.5);
  EXPECT_FALSE(learner.Station());
  // A file of another station than the map's keeps its losses only.
  DockLearner other;
  other.SetStation(0.0, 0.0, 0.0);
  json file = saved;
  file["losses"] = {100};
  other.Restore(file);
  EXPECT_FALSE(other.StationMedian());
  EXPECT_EQ(other.LossesSince(0), 1);
  // Restored before the map tells its station: the file's, then checked against the map.
  DockLearner first;
  first.Restore(saved);
  EXPECT_TRUE(first.Station());
  first.SetStation(1.0, 2.0, 0.5);
  EXPECT_TRUE(first.Station());
  first.SetStation(3.0, 2.0, 0.5);
  EXPECT_FALSE(first.Station());
}

TEST(DockLearner, TheLastDockingBelongsToItsStation) {
  DockLearner learner;
  learner.SetStation(1.0, 2.0, 0.5);
  EXPECT_FALSE(learner.docked_last());
  learner.SetDockedLast(true);
  const uint64_t version = learner.version();
  learner.SetDockedLast(true);
  EXPECT_EQ(learner.version(), version);
  // What was learned goes with the user's reset, the docking stays one.
  learner.Reset();
  EXPECT_TRUE(learner.docked_last());
  const json saved = learner.ToJson();
  learner.SetStation(1.1, 2.0, 0.5);
  EXPECT_FALSE(learner.docked_last());
  // Across a restart the file and the map come in any order.
  for (const double x : {1.0, 1.1}) {
    DockLearner file_first;
    file_first.Restore(saved);
    file_first.SetStation(x, 2.0, 0.5);
    EXPECT_EQ(file_first.docked_last(), x == 1.0);
    DockLearner map_first;
    map_first.SetStation(x, 2.0, 0.5);
    map_first.Restore(saved);
    EXPECT_EQ(map_first.docked_last(), x == 1.0);
  }
  learner.Restore(json{{"docked_last", "yes"}});
  EXPECT_FALSE(learner.docked_last());
}

TEST(DockLearner, TheRowOutsideComesBackFromAnyWholeNumber) {
  DockLearner learner;
  learner.Restore(json{{"station", {{0.0, 0.05, 0.0}, {0.0, 0.05, 0.0}}}, {"moved_in_row", 2}});
  EXPECT_TRUE(learner.AddDocked(At(0.0, 0.05)));
  DockLearner negative;
  negative.Restore(json{{"moved_in_row", -2}});
  EXPECT_FALSE(negative.AddDocked(At(0.0, 0.05)));
}
