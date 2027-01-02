#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "mowbite_obstacles/local_tracker.h"

namespace mowbite_obstacles {
namespace {

constexpr double kDeg = M_PI / 180.0;

// A person ahead of base_link at x, y.
Find Person(double x, double y) {
  Find find;
  find.kind = Kind::kPerson;
  find.class_name = "person";
  find.score = 0.9;
  find.x = x;
  find.y = y;
  find.radius = 0.2;
  find.height = 1.7;
  find.cov_xx = find.cov_yy = 0.0025;
  return find;
}

Frame At(double stamp, std::vector<Find> finds) {
  Frame frame;
  frame.source = "stereo";
  frame.stamp = stamp;
  frame.sight = true;
  frame.view = {0.466, 0.0, 43.0 * kDeg, -43.0 * kDeg, 0.4, 4.0, 3.0};
  frame.finds = std::move(finds);
  return frame;
}

class LocalTrackerTest : public ::testing::Test {
 protected:
  LocalTrackerTest() {
    local.SetSources({"stereo"});
    local.SetBody({0.605, 0.12, 0.235});
  }

  // s of motion with 50 poses and 5 frames a second. thing: where the person stands at first from base_link, kept
  // where it is while the mower moves.
  void Run(double seconds, double speed = 0.0, double turn = 0.0, const std::vector<Find>& things = {}) {
    for (const int end = step + static_cast<int>(std::lround(seconds * 50)); step < end;) {
      ++step;
      t = 0.02 * step;
      const double middle = heading + 0.01 * turn;
      x += 0.02 * speed * std::cos(middle);
      y += 0.02 * speed * std::sin(middle);
      heading += 0.02 * turn;
      local.OnMotion(t, speed, turn, t);
      if (step % 10 != 0) continue;
      std::vector<Find> seen;
      for (const Find& thing : things) {
        const double dx = thing.x - x, dy = thing.y - y;
        seen.push_back(Person(std::cos(heading) * dx + std::sin(heading) * dy,
                              -std::sin(heading) * dx + std::cos(heading) * dy));
      }
      local.OnFrame(At(t, seen), t);
    }
  }

  LocalTracker local;
  int step = 0;
  double t = 0.0;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
};

TEST_F(LocalTrackerTest, APersonAheadStopsTheMowerThatDoesNotKnowItsHeading) {
  Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
  const auto status = local.StatusAt(t);
  ASSERT_TRUE(status);
  EXPECT_TRUE(status->sight);
  EXPECT_TRUE(status->stop);
  EXPECT_EQ(status->stop_kind, Kind::kPerson);
  ASSERT_EQ(status->tracks.size(), 1u);
  EXPECT_NEAR(status->tracks[0].ahead, 1.5 - 0.605 - 0.2, 0.1);
}

TEST_F(LocalTrackerTest, OneFarAheadStopsItOnceTheDriveComesNear) {
  const std::vector<Find> person = {Person(2.6, 0.0)};
  Run(1.0, 0.0, 0.0, person);
  EXPECT_FALSE(local.StatusAt(t)->stop);
  Run(2.0, 0.2, 0.0, person);
  EXPECT_FALSE(local.StatusAt(t)->stop);
  Run(3.0, 0.2, 0.0, person);
  const auto status = local.StatusAt(t);
  EXPECT_TRUE(status->stop);
  ASSERT_EQ(status->tracks.size(), 1u);
  // Found again and again it stands still in the frame.
  EXPECT_NEAR(status->tracks[0].track->x, 2.6, 0.05);
  EXPECT_NEAR(status->tracks[0].track->y, 0.0, 0.05);
}

TEST_F(LocalTrackerTest, AThingThatLeftTheViewStaysWhereItWasAsTheMowerTurns) {
  Run(1.0, 0.0, 0.0, {Person(1.4, 0.0)});
  ASSERT_TRUE(local.StatusAt(t)->stop);
  // A quarter turn to the left: the person lies beside the body on its right, out of view, and no frame finds it.
  Run(2.0, 0.0, 45.0 * kDeg);
  const auto status = local.StatusAt(t);
  ASSERT_EQ(status->tracks.size(), 1u);
  EXPECT_FALSE(status->tracks[0].track->in_view);
  EXPECT_NEAR(status->tracks[0].aside, -1.4, 0.1);
}

// It got dark with a person ahead, or the camera ended: they stop the mower as before, and bar a start for a minute.
TEST_F(LocalTrackerTest, WhatWasSeenBeforeTheDarkIsInViewAMinuteLonger) {
  for (const bool frames : {true, false}) {
    Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
    const double last = t;
    const auto dark = [&](double until) {
      for (; t < last + until; t += 0.2) {
        local.OnMotion(t, 0.0, 0.0, t);
        Frame frame = At(t, {});
        frame.sight = false;
        frame.reason = "TOO_DARK";
        if (frames) local.OnFrame(frame, t);
      }
      const auto status = local.StatusAt(t);
      EXPECT_TRUE(status && !status->sight && status->stop);
      return status && status->tracks.size() == 1 && status->tracks[0].in_view;
    };
    EXPECT_TRUE(dark(59.0)) << frames;
    EXPECT_FALSE(dark(61.0)) << frames;
    // Seen again they are in view at once.
    step = static_cast<int>(std::lround(t * 50));
    Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
    const auto status = local.StatusAt(t);
    ASSERT_TRUE(status && status->tracks.size() == 1);
    EXPECT_TRUE(status->tracks[0].in_view);
  }
}

TEST_F(LocalTrackerTest, WithTheHeadingItTellsNothingAndForgetsWhatStoodThere) {
  Tracker map;
  Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
  ASSERT_TRUE(local.StatusAt(t)->stop);
  local.OnHeading(true, map);
  EXPECT_FALSE(local.StatusAt(t));
  Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
  EXPECT_FALSE(local.StatusAt(t));
  local.OnHeading(false, map);
  const auto status = local.StatusAt(t);
  ASSERT_TRUE(status);
  EXPECT_TRUE(status->tracks.empty());
  EXPECT_FALSE(status->stop);
}

// A person beside the mower, out of view, stays there as the heading becomes known and as it is lost again.
TEST_F(LocalTrackerTest, WhoStandsBesideTheMowerStaysAsTheHeadingComesAndGoes) {
  Tracker map;
  map.SetSources({"stereo"});
  map.SetBody({0.605, 0.12, 0.235});
  Run(1.0, 0.0, 0.0, {Person(0.9, 0.5)});
  ASSERT_TRUE(local.StatusAt(t)->stop);
  // A quarter turn to the left: on its right now.
  Run(2.0, 0.0, 45.0 * kDeg);
  ASSERT_TRUE(local.StatusAt(t)->stop);
  const double ahead = local.StatusAt(t)->tracks[0].ahead, aside = local.StatusAt(t)->tracks[0].aside;
  ASSERT_LT(aside, -0.8);
  map.OnPose({t, 20.0, -7.0, 200.0 * kDeg, 0.02, 0.01}, t);
  const std::vector<uint32_t> taken = local.OnHeading(true, map);
  ASSERT_EQ(taken.size(), 1u);
  EXPECT_EQ(map.TrackOf(taken[0])->kind, Kind::kPerson);
  map.Tick(t);
  Status status = map.StatusAt(t);
  EXPECT_TRUE(status.stop);
  EXPECT_EQ(status.stop_id, taken[0]);
  ASSERT_EQ(status.tracks.size(), 1u);
  EXPECT_NEAR(status.tracks[0].ahead, ahead, 0.02);
  EXPECT_NEAR(status.tracks[0].aside, aside, 0.01);
  // Told again it is the same.
  EXPECT_TRUE(local.OnHeading(true, map).empty());
  // It backs up by 0.3 m and loses the heading.
  Run(1.0, -0.3, 0.0);
  map.OnPose({t, 20.0 - 0.3 * std::cos(200.0 * kDeg), -7.0 - 0.3 * std::sin(200.0 * kDeg), 200.0 * kDeg, 0.02, 0.01},
             t);
  EXPECT_TRUE(local.OnHeading(false, map).empty());
  const auto back = local.StatusAt(t);
  ASSERT_TRUE(back && back->tracks.size() == 1);
  EXPECT_NEAR(back->tracks[0].ahead, ahead + 0.3, 0.02);
  EXPECT_NEAR(back->tracks[0].aside, aside, 0.01);
  // Known again: one the map still has is not there twice.
  EXPECT_TRUE(local.OnHeading(true, map).empty());
  EXPECT_EQ(map.tracks().size(), 1u);
}

// One find alone is no person yet, and none goes over without a pose.
TEST_F(LocalTrackerTest, OnlyWhatIsConfirmedGoesOver) {
  Tracker map;
  map.OnPose({t, 0.0, 0.0, 0.0, 0.02, 0.01}, t);
  Run(0.2, 0.0, 0.0, {Person(1.5, 0.0)});
  EXPECT_TRUE(local.OnHeading(true, map).empty());
  local.OnHeading(false, map);
  Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
  Tracker without_pose;
  EXPECT_TRUE(local.OnHeading(true, without_pose).empty());
}

TEST_F(LocalTrackerTest, WithoutMotionItSeesNothing) {
  local.OnFrame(At(1.0, {Person(1.5, 0.0)}), 1.0);
  auto status = local.StatusAt(1.0);
  ASSERT_TRUE(status);
  EXPECT_FALSE(status->sight);
  EXPECT_EQ(status->reason, "NO_POSE");
  Run(1.0, 0.0, 0.0, {Person(1.5, 0.0)});
  EXPECT_TRUE(local.StatusAt(t)->stop);
  // A gap: the mower may stand anywhere after it.
  t += kLocalMotionGap + 0.1;
  local.OnMotion(t, 0.0, 0.0, t);
  status = local.StatusAt(t);
  EXPECT_TRUE(status->tracks.empty());
  // Numbers that cannot be read move nothing.
  local.OnMotion(t + 0.02, std::nan(""), 0.0, t + 0.02);
  local.OnMotion(t + 0.04, 0.0, 0.0, t + 0.04);
  local.OnFrame(At(t + 0.04, {}), t + 0.04);
  EXPECT_TRUE(local.StatusAt(t + 0.04)->sight);
}

TEST(LocalTracker, WithoutASensorItTellsNothing) {
  LocalTracker local;
  local.OnMotion(1.0, 0.0, 0.0, 1.0);
  EXPECT_FALSE(local.StatusAt(1.0));
}

}  // namespace
}  // namespace mowbite_obstacles
