#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <set>

#include "mowbite_obstacles/tracker.h"

namespace mowbite_obstacles {
namespace {

constexpr double kDeg = M_PI / 180.0;

// The view of a camera on the nose: 43 deg to each side, from 0.4 to 4 m, things by their shape alone up to 3 m.
ViewSector Front() {
  return {0.466, 0.0, 43.0 * kDeg, -43.0 * kDeg, 0.4, 4.0, 3.0};
}

Find Thing(Kind kind, double x, double y, double score = 0.8) {
  Find find;
  find.kind = kind;
  find.class_name = kind == Kind::kPerson ? "person" : kind == Kind::kAnimal ? "hedgehog" : "ball";
  find.score = kind == Kind::kUnknown ? 1.0 : score;
  find.x = x;
  find.y = y;
  find.radius = 0.1;
  find.height = 0.2;
  find.cov_xx = 0.01;
  find.cov_yy = 0.0025;
  find.box_w = 20;
  find.box_h = 30;
  return find;
}

Frame At(double stamp, std::vector<Find> finds = {}) {
  Frame frame;
  frame.source = "stereo";
  frame.stamp = stamp;
  frame.sight = true;
  frame.view = Front();
  frame.finds = std::move(finds);
  return frame;
}

class TrackerTest : public ::testing::Test {
 protected:
  TrackerTest() {
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
  }

  void SetUpAgain() {
    tracker = Tracker();
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
  }

  // The mower stands here from now on.
  void Stand(double x, double y, double heading) { pose = {0.0, x, y, heading, 0.0}; }

  // A frame with the pose of the mower at its stamp.
  FrameResult Feed(double stamp, std::vector<Find> finds = {}) {
    pose.stamp = stamp;
    tracker.OnPose(pose, pose.stamp);
    return tracker.OnFrame(At(stamp, std::move(finds)), stamp + 0.05);
  }

  Tracker tracker;
  Pose pose;
};

TEST_F(TrackerTest, AFindGoesIntoTheMapWithThePoseOfItsFrame) {
  Tracker moving;
  moving.SetSources({"stereo"});
  moving.OnPose({1.0, 10.0, 5.0, 90.0 * kDeg, 0.0}, 1.0);
  moving.OnPose({1.2, 10.0, 5.2, 90.0 * kDeg, 0.0}, 1.2);
  moving.OnFrame(At(1.1, {Thing(Kind::kObject, 2.0, 0.5)}), 1.15);
  ASSERT_EQ(moving.tracks().size(), 1u);
  const Track& track = moving.tracks().begin()->second;
  EXPECT_NEAR(track.x, 9.5, 1e-9);
  EXPECT_NEAR(track.y, 7.1, 1e-9);
  // Its spread along the view of the camera lies along y of the map now.
  EXPECT_NEAR(track.cov_xx, 0.0025, 1e-12);
  EXPECT_NEAR(track.cov_yy, 0.01, 1e-12);
}

TEST_F(TrackerTest, AFrameWithoutAPoseNearItsStampIsLeftOut) {
  Tracker lost;
  lost.SetSources({"stereo"});
  lost.OnPose({1.0, 0.0, 0.0, 0.0, 0.0}, 1.0);
  const FrameResult result = lost.OnFrame(At(2.0, {Thing(Kind::kObject, 2.0, 0.0)}), 2.0);
  EXPECT_TRUE(result.no_pose);
  EXPECT_TRUE(lost.tracks().empty());
}

TEST_F(TrackerTest, FramesWithoutAPoseOrAnOldPoseLeaveNoSight) {
  Feed(1.0);
  ASSERT_TRUE(tracker.StatusAt(1.1).sight);
  // The poses stop: the next frame cannot be placed.
  tracker.OnFrame(At(1.6), 1.65);
  Status status = tracker.StatusAt(1.7);
  EXPECT_FALSE(status.sight);
  // The picture is there, the pose is not: its own reason.
  EXPECT_EQ(status.reason, "NO_POSE");
  // A frame with its pose again sees.
  Feed(1.8);
  EXPECT_TRUE(tracker.StatusAt(1.9).sight);
}

// Of several sensors the one that does not run is told before one that only lacks the pose, in any order.
TEST(Sight, ASensorThatDoesNotRunIsToldBeforeAMissingPose) {
  using Names = std::vector<std::string>;
  for (const Names& sources : {Names{"stereo", "other"}, Names{"other", "stereo"}}) {
    Tracker two{TrackerConfig{}};
    two.SetSources(sources);
    two.OnFrame(At(1.6), 1.65);
    const Status status = two.StatusAt(1.7);
    EXPECT_FALSE(status.sight);
    EXPECT_EQ(status.source, "other");
    EXPECT_EQ(status.reason, "NO_SIGNAL");
  }
}

// A box cut at the lower edge of the image: the thing may reach down to where the view begins.
TEST_F(TrackerTest, AFindCutAtTheBottomReachesToTheStartOfTheView) {
  Stand(0, 0, 0);
  Find cut = Thing(Kind::kObject, 2.0, 0.0);
  cut.cut_bottom = true;
  Feed(1.0, {cut});
  Feed(1.2, {cut});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const Track& track = tracker.tracks().begin()->second;
  EXPECT_NEAR(track.x, (0.866 + 2.0) / 2, 0.02);
  EXPECT_NEAR(track.radius, 0.1 + 0.5 * (2.0 - 0.466 - 0.4), 1e-6);
  EXPECT_TRUE(tracker.StatusAt(1.3).stop);
  // The same thing whole is beyond the zone.
  Tracker whole;
  whole.SetSources({"stereo"});
  whole.SetBody({0.605, 0.12, 0.235});
  for (double t : {1.0, 1.2}) {
    whole.OnPose({t, 0.0, 0.0, 0.0, 0.0}, t);
    whole.OnFrame(At(t, {Thing(Kind::kObject, 2.0, 0.0)}), t + 0.05);
  }
  EXPECT_FALSE(whole.StatusAt(1.3).stop);
}

// Two sensors: frames of the rear one, which does not see the place ahead, leave the front one to see it free.
TEST_F(TrackerTest, AThingIsSeenFreeBetweenFramesOfAnotherSensor) {
  tracker.SetSources({"stereo", "rear"});
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.1, {Thing(Kind::kObject, 2.0, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  bool ended = false;
  for (double t = 1.2; t < 3.0 && !ended; t += 0.1) {
    ended = !Feed(t).ended.empty();
    Frame rear = At(t + 0.05);
    rear.source = "rear";
    rear.view = {-0.12, 0.0, -150.0 * kDeg, 150.0 * kDeg, 0.4, 4.0};
    pose.stamp = t + 0.05;
    tracker.OnPose(pose, pose.stamp);
    tracker.OnFrame(rear, t + 0.06);
  }
  EXPECT_TRUE(ended);
}

TEST_F(TrackerTest, AFrameOfAnotherSensorIsIgnored) {
  Frame frame = At(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  frame.source = "rear";
  EXPECT_FALSE(tracker.OnFrame(frame, 1.0).used);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, TwoFindsInARowConfirmAThing) {
  EXPECT_TRUE(Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)}).confirmed.empty());
  const FrameResult second = Feed(1.2, {Thing(Kind::kObject, 2.02, 0.01)});
  ASSERT_EQ(second.confirmed.size(), 1u);
  EXPECT_TRUE(tracker.TrackOf(second.confirmed[0])->confirmed);
  EXPECT_TRUE(Feed(1.4, {Thing(Kind::kObject, 2.0, 0.0)}).confirmed.empty());
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST_F(TrackerTest, TwoOfThreeFramesConfirm) {
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.2);
  EXPECT_EQ(Feed(1.4, {Thing(Kind::kObject, 2.0, 0.0)}).confirmed.size(), 1u);
}

TEST_F(TrackerTest, OneFindInThreeFramesIsDropped) {
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.2);
  const FrameResult third = Feed(1.4);
  EXPECT_EQ(third.ended.size(), 1u);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, AnObjectBelowItsScoreDoesNotCount) {
  Feed(1.0, {Thing(Kind::kObject, 1.2, 0.0, 0.3)});
  EXPECT_TRUE(tracker.tracks().empty());
  EXPECT_FALSE(tracker.StatusAt(1.1).slow);
}

TEST_F(TrackerTest, APersonOrAnimalBelowItsScoreSlowsButDoesNotStop) {
  for (const Kind kind : {Kind::kPerson, Kind::kAnimal}) {
    SetUpAgain();
    for (double t = 1.0; t < 2.1; t += 0.2) Feed(t, {Thing(kind, 1.2, 0.0, 0.3)});
    EXPECT_TRUE(tracker.tracks().empty());
    EXPECT_TRUE(tracker.StatusAt(2.1).slow);
    EXPECT_FALSE(tracker.StatusAt(2.1).stop);
    // Gone: as fast as before after a second.
    EXPECT_FALSE(tracker.StatusAt(3.2).slow);
    // Far beside the way it slows nothing, like a sure one.
    Feed(4.0, {Thing(kind, 3.0, 2.3, 0.3)});
    EXPECT_FALSE(tracker.StatusAt(4.1).slow);
  }
}

TEST_F(TrackerTest, APersonThatStopsIsKeptByWeakFindsAndFollowed) {
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  ASSERT_TRUE(tracker.StatusAt(1.3).stop);
  const uint32_t id = tracker.tracks().begin()->first;
  for (double t = 1.4; t < 6.0; t += 0.2) {
    EXPECT_TRUE(Feed(t, {Thing(Kind::kPerson, 1.4, 0.0, 0.4)}).ended.empty()) << t;
  }
  EXPECT_TRUE(tracker.StatusAt(6.0).stop);
  // It walks on within the zones, weak all the way: the same track, at the new place.
  double y = 0.0;
  for (double t = 6.0; t < 8.0; t += 0.2, y += 0.03) Feed(t, {Thing(Kind::kPerson, 1.4, y, 0.3)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->first, id);
  EXPECT_NEAR(tracker.tracks().begin()->second.y, y - 0.03, 0.1);
  EXPECT_TRUE(tracker.StatusAt(8.0).stop);
  // Gone from the image it is seen free.
  for (double t = 8.0; t < 9.5; t += 0.2) Feed(t);
  EXPECT_TRUE(tracker.tracks().empty());
}

// A bush taken for a person now and then: the person leaves, the track does not go over to it.
TEST_F(TrackerTest, AWeakFindBesideAPersonThatLeftHoldsNothing) {
  for (const Kind kind : {Kind::kPerson, Kind::kObject}) {
    SetUpAgain();
    const Find bush = Thing(Kind::kPerson, 1.9, 0.4, 0.3);
    Feed(1.0, {Thing(kind, 1.4, 0.0), bush});
    Feed(1.2, {Thing(kind, 1.4, 0.0), bush});
    ASSERT_TRUE(tracker.StatusAt(1.3).stop);
    for (double t = 1.4; t < 4.0; t += 0.2) Feed(t, {bush});
    EXPECT_FALSE(tracker.StatusAt(4.0).stop);
    EXPECT_TRUE(tracker.StatusAt(4.0).slow);
  }
}

// The surer weak find lies beside the person: hers is the nearest one.
TEST_F(TrackerTest, APersonIsHeldByTheNearestWeakFind) {
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  for (double t = 1.4; t < 4.0; t += 0.2) {
    Feed(t, {Thing(Kind::kPerson, 1.4, 0.0, 0.3), Thing(Kind::kPerson, 1.7, 0.25, 0.45),
             Thing(Kind::kPerson, 2.0, 1.4, 0.4)});
    ASSERT_TRUE(tracker.StatusAt(t + 0.1).stop) << t;
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_NEAR(tracker.tracks().begin()->second.x, 1.4, 0.05);
}

// Across at 1.5 m/s with a frame that missed the person, then standing: the track went along.
TEST_F(TrackerTest, AWalkingPersonIsFollowedByWeakFindsOverAMissedFrame) {
  Feed(1.0, {Thing(Kind::kPerson, 1.6, -0.6)});
  Feed(1.2, {Thing(Kind::kPerson, 1.6, -0.6)});
  Feed(1.4, {Thing(Kind::kPerson, 1.6, -0.3, 0.35)});
  Feed(1.6);
  Feed(1.8, {Thing(Kind::kPerson, 1.6, 0.3, 0.35)});
  for (double t = 2.0; t < 5.0; t += 0.2) Feed(t, {Thing(Kind::kPerson, 1.6, 0.3, 0.35)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_NEAR(tracker.tracks().begin()->second.y, 0.3, 0.05);
  EXPECT_TRUE(tracker.StatusAt(5.0).stop);
}

// The person's score fell; what comes up beside, sure, starts a track of its own.
TEST_F(TrackerTest, ASureFindBesideAWeaklySeenPersonDoesNotTakeTheTrack) {
  for (const Kind kind : {Kind::kObject, Kind::kPerson}) {
    SetUpAgain();
    Feed(1.0, {Thing(Kind::kPerson, 1.5, 0.3)});
    Feed(1.2, {Thing(Kind::kPerson, 1.5, 0.3)});
    const uint32_t id = tracker.tracks().begin()->first;
    for (double t = 1.4; t < 4.0; t += 0.2) {
      Feed(t, {Thing(Kind::kPerson, 1.5, 0.3, 0.35), Thing(kind, 2.0, 1.0)});
      ASSERT_TRUE(tracker.StatusAt(t + 0.1).stop) << t;
    }
    ASSERT_EQ(tracker.tracks().size(), 2u);
    EXPECT_NEAR(tracker.tracks().at(id).y, 0.3, 0.05);
  }
}

// Two persons seen weakly, the nearer one missed for two frames: its track does not go over to the other's find.
TEST_F(TrackerTest, TwoTracksDoNotFollowOneWeakFind) {
  const Find near = Thing(Kind::kPerson, 1.5, 0.3), far = Thing(Kind::kPerson, 2.0, 1.0);
  Feed(1.0, {near, far});
  Feed(1.2, {near, far});
  const auto weak = [](Find find) {
    find.score = 0.35;
    return find;
  };
  Feed(1.4, {weak(far)});
  Feed(1.6, {weak(far)});
  for (double t = 1.8; t < 4.0; t += 0.2) Feed(t, {weak(near), weak(far)});
  ASSERT_EQ(tracker.tracks().size(), 2u);
  EXPECT_NEAR(tracker.tracks().begin()->second.y, 0.3, 0.05);
  EXPECT_TRUE(tracker.StatusAt(4.0).stop);
}

// A person beside the view is still there: a weak find in view farther off is not that person.
TEST_F(TrackerTest, AWeakFindInViewDoesNotTakeThePersonBesideTheMower) {
  Feed(1.0, {Thing(Kind::kPerson, 1.2, 0.5)});
  Feed(1.2, {Thing(Kind::kPerson, 1.2, 0.5)});
  Stand(0.0, 0.0, -45.0 * kDeg);
  const Track before = tracker.tracks().begin()->second;
  Feed(2.0, {Thing(Kind::kPerson, 1.2, 0.5, 0.35)});
  for (double t = 2.2; t < 5.0; t += 0.2) Feed(t);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_NEAR(tracker.tracks().begin()->second.x, before.x, 1e-9);
  EXPECT_NEAR(tracker.tracks().begin()->second.y, before.y, 1e-9);
}

// A second box on the person does not make the person's own weak find an old one.
TEST_F(TrackerTest, ASecondBoxOnAPersonLeavesTheTrackToThem) {
  for (const double t : {1.0, 1.2, 1.4}) {
    Feed(t, {Thing(Kind::kPerson, 1.5, 0.3), Thing(Kind::kAnimal, 1.5, 0.3, 0.3)});
  }
  for (double t = 1.6; t < 4.0; t += 0.2) {
    Feed(t, {Thing(Kind::kPerson, 1.5, 0.3, 0.35), Thing(Kind::kObject, 2.0, 1.0)});
    ASSERT_TRUE(tracker.StatusAt(t + 0.1).stop) << t;
  }
}

TEST_F(TrackerTest, AWeakFindChangesNoKind) {
  Feed(1.0, {Thing(Kind::kAnimal, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kAnimal, 1.4, 0.0)});
  Feed(1.4, {Thing(Kind::kPerson, 1.4, 0.0, 0.3)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kAnimal);
  EXPECT_DOUBLE_EQ(tracker.tracks().begin()->second.score, 0.8);
}

// Found while the position was in doubt, gone when it is good again: seen free like any other.
TEST_F(TrackerTest, AThingFoundWithThePositionInDoubtIsSeenFree) {
  for (const double accuracy : {1.0, 999.0}) {
    SetUpAgain();
    pose.accuracy = accuracy;
    Feed(1.0, {Thing(Kind::kPerson, 1.9, 0.0)});
    Feed(1.2, {Thing(Kind::kPerson, 1.9, 0.0)});
    EXPECT_TRUE(tracker.StatusAt(1.3).stop);
    pose.accuracy = 0.02;
    for (double t = 1.4; t < 4.0; t += 0.2) Feed(t);
    EXPECT_FALSE(tracker.StatusAt(4.0).stop) << accuracy;
  }
}

// After a jump the heading is in doubt until the mower drives: near it too the place is seen free.
TEST_F(TrackerTest, AThingFoundNearTheMowerWithTheHeadingInDoubtIsSeenFree) {
  pose.accuracy = 1.0;
  pose.heading_accuracy = 20.0 * kDeg;
  Feed(1.0, {Thing(Kind::kPerson, 1.6, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.6, 0.0)});
  EXPECT_TRUE(tracker.StatusAt(1.3).stop);
  for (double t = 1.4; t < 4.0; t += 0.2) Feed(t);
  EXPECT_FALSE(tracker.StatusAt(4.0).stop);
}

TEST_F(TrackerTest, WeakFindsConfirmNothingAndKeepAThingThatStops) {
  // One sure find and weak ones: never confirmed.
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  for (double t = 1.2; t < 2.5; t += 0.2) EXPECT_TRUE(Feed(t, {Thing(Kind::kPerson, 1.4, 0.0, 0.4)}).confirmed.empty());
  SetUpAgain();
  Feed(1.0, {Thing(Kind::kObject, 1.2, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 1.2, 0.0)});
  for (double t = 1.4; t < 4.0; t += 0.2) Feed(t, {Thing(Kind::kPerson, 1.2, 0.0, 0.3)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kObject);
  EXPECT_TRUE(tracker.StatusAt(4.0).stop);
}

// A person beside the mower, out of the view: a single find of a thing in view does not take its track.
TEST_F(TrackerTest, AThingInViewDoesNotTakeThePersonBesideTheMower) {
  for (const Find& thing : {Thing(Kind::kObject, 1.4, 0.3), Thing(Kind::kObject, 1.7, 0.5),
                            Thing(Kind::kAnimal, 1.5, 0.4), Thing(Kind::kUnknown, 1.4, 0.3)}) {
    SetUpAgain();
    Feed(1.0, {Thing(Kind::kPerson, 1.2, 0.5)});
    Feed(1.2, {Thing(Kind::kPerson, 1.2, 0.5)});
    ASSERT_EQ(tracker.tracks().size(), 1u);
    const uint32_t id = tracker.tracks().begin()->first;
    // The mower turns away: the person lies 1 m to its left now.
    Stand(0.0, 0.0, -45.0 * kDeg);
    const double c = std::cos(pose.heading), s = std::sin(pose.heading);
    const auto place = [&](const Track& track) {
      return std::pair(c * track.x + s * track.y, -s * track.x + c * track.y);
    };
    ASSERT_GT(place(tracker.tracks().begin()->second).second, 1.0);
    Feed(1.4);
    Feed(1.6, {thing});
    for (double t = 1.8; t < 6.0; t += 0.2) Feed(t);
    ASSERT_NE(tracker.TrackOf(id), nullptr);
    EXPECT_GT(place(*tracker.TrackOf(id)).second, 1.0);
    EXPECT_TRUE(tracker.StatusAt(6.0).stop);
    Stand(0.0, 0.0, 0.0);
  }
}

// Nor does another person who comes into view and leaves again.
TEST_F(TrackerTest, AnotherPersonInViewDoesNotTakeThePersonBesideTheMower) {
  Feed(1.0, {Thing(Kind::kPerson, 1.2, 0.5)});
  Feed(1.2, {Thing(Kind::kPerson, 1.2, 0.5)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const uint32_t id = tracker.tracks().begin()->first;
  const double x = tracker.TrackOf(id)->x, y = tracker.TrackOf(id)->y;
  Stand(0.0, 0.0, -45.0 * kDeg);
  Feed(1.4);
  for (double t = 1.6; t < 3.0; t += 0.2) Feed(t, {Thing(Kind::kPerson, 1.4, 0.3)});
  EXPECT_EQ(tracker.tracks().size(), 2u);
  for (double t = 3.0; t < 8.0; t += 0.2) Feed(t);
  // The one who left is forgotten, the one beside the mower holds it.
  ASSERT_EQ(tracker.tracks().size(), 1u);
  ASSERT_NE(tracker.TrackOf(id), nullptr);
  EXPECT_NEAR(tracker.TrackOf(id)->x, x, 0.05);
  EXPECT_NEAR(tracker.TrackOf(id)->y, y, 0.05);
  EXPECT_TRUE(tracker.StatusAt(8.0).stop);
}

// A person beside the mower who may have left through the view holds it for passed_timeout more, one nobody was seen
// leaving holds it on.
TEST_F(TrackerTest, APersonBesideTheMowerWhoMayHaveLeftHoldsItAWhile) {
  for (const bool leaves : {false, true}) {
    SetUpAgain();
    Stand(0.0, 0.0, 0.0);
    Feed(1.0, {Thing(Kind::kPerson, 1.2, 0.5)});
    Feed(1.2, {Thing(Kind::kPerson, 1.2, 0.5)});
    Stand(0.0, 0.0, -45.0 * kDeg);
    double left = 0.0;
    for (int i = 7; i < 300; ++i) {
      const double t = 0.2 * i;
      const double x = 1.2 + 0.1 * (i - 7);
      const bool seen = leaves && x < 5.0;
      Feed(t, seen ? std::vector<Find>{Thing(Kind::kPerson, x, 0.0)} : std::vector<Find>{});
      tracker.Tick(t);
      if (seen) left = t;
    }
    EXPECT_TRUE(tracker.StatusAt(59.8).stop);
    for (double t = 60.0; t < 61.0 + left; t += 0.2) {
      Feed(t);
      tracker.Tick(t);
    }
    EXPECT_EQ(tracker.StatusAt(61.0 + left).stop, !leaves);
    EXPECT_EQ(tracker.tracks().empty(), leaves);
  }
}

// Somebody else who was there beside them from the start and leaves lets nobody go.
TEST_F(TrackerTest, APersonBesideTheMowerIsHeldWhenTheOtherOneLeaves) {
  const auto two = [](double x, double y) {
    return std::vector<Find>{Thing(Kind::kPerson, 1.2, 0.5), Thing(Kind::kPerson, x, y)};
  };
  Feed(1.0, two(1.6, -0.6));
  Feed(1.2, two(1.6, -0.6));
  ASSERT_EQ(tracker.tracks().size(), 2u);
  const uint32_t id = tracker.tracks().begin()->first;
  ASSERT_NEAR(tracker.TrackOf(id)->y, 0.5, 0.01);
  Stand(0.0, 0.0, -45.0 * kDeg);
  for (double t = 1.4; t < 90.0; t += 0.2) {
    // Where they stood, as the turned mower sees it, and on ahead.
    const double x = 1.556 + 0.3 * (t - 1.4);
    Feed(t, x < 5.0 ? std::vector<Find>{Thing(Kind::kPerson, x, 0.707)} : std::vector<Find>{});
    ASSERT_LE(tracker.tracks().size(), 2u);
    tracker.Tick(t);
  }
  ASSERT_NE(tracker.TrackOf(id), nullptr);
  EXPECT_TRUE(tracker.StatusAt(90.0).stop);
}

// A person partly too near for the view, whom nothing found for a while, is not the one who comes up behind them.
TEST_F(TrackerTest, AnotherPersonDoesNotTakeThePersonPartlyTooNear) {
  Feed(1.0, {Thing(Kind::kPerson, 1.0, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.0, 0.0)});
  const uint32_t id = tracker.tracks().begin()->first;
  const Frame frame = At(1.4, {});
  const double near = frame.view.x + frame.view.range_min + 0.1;
  Stand(tracker.TrackOf(id)->x - near, 0.0, 0.0);
  const double x = tracker.TrackOf(id)->x;
  for (double t = 1.4; t < 3.4; t += 0.2) Feed(t);
  for (double t = 3.4; t < 9.0; t += 0.2) Feed(t, {Thing(Kind::kPerson, near + 1.2, 0.5)});
  ASSERT_NE(tracker.TrackOf(id), nullptr);
  EXPECT_NEAR(tracker.TrackOf(id)->x, x, 0.01);
  EXPECT_EQ(tracker.tracks().size(), 2u);
  EXPECT_TRUE(tracker.StatusAt(9.0).stop);
}

// Nor does another person take the one at the nose, too near for the view.
TEST_F(TrackerTest, AnotherPersonDoesNotTakeThePersonAtTheNose) {
  Feed(1.0, {Thing(Kind::kPerson, 1.0, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.0, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const uint32_t id = tracker.tracks().begin()->first;
  const Frame frame = At(1.4, {});
  // The mower stands nearer now: the place lies just below where the view begins.
  const double near = frame.view.x + 0.9 * frame.view.range_min;
  Stand(tracker.TrackOf(id)->x - near, 0.0, 0.0);
  ASSERT_GT(frame.view.range_min, 0.0);
  for (double t = 1.6; t < 4.0; t += 0.2) Feed(t, {Thing(Kind::kPerson, near + 0.6 + 0.2 * (t - 1.6), 0.0)});
  for (double t = 4.0; t < 9.0; t += 0.2) Feed(t);
  ASSERT_NE(tracker.TrackOf(id), nullptr);
  EXPECT_TRUE(tracker.StatusAt(9.0).stop);
}

// Nor one seen toward its place without a place of its own.
TEST_F(TrackerTest, AnotherPersonDoesNotTakeThePersonSeenWithoutAPlace) {
  for (const bool seen : {false, true}) {
    SetUpAgain();
    Stand(0.0, 0.0, 0.0);
    Feed(1.0, {Thing(Kind::kPerson, 1.5, 0.0)});
    Feed(1.2, {Thing(Kind::kPerson, 1.5, 0.0)});
    const uint32_t id = tracker.tracks().begin()->first;
    for (double t = 1.4; t < 4.0; t += 0.2) {
      pose.stamp = t;
      tracker.OnPose(pose, t);
      Frame frame = At(t, {Thing(Kind::kPerson, 1.9 + 0.3 * (t - 1.4), 0.5)});
      if (seen) frame.unplaced.push_back({Kind::kPerson, 0.05, -0.05});
      tracker.OnFrame(frame, t + 0.05);
    }
    const Track* track = tracker.TrackOf(id);
    ASSERT_NE(track, nullptr);
    EXPECT_EQ(std::abs(track->x - 1.5) < 0.05, seen) << track->x;
  }
}

// The time of one who may have left does not run while another one stands right beside, nor once they are seen again.
TEST_F(TrackerTest, ThePersonWhoMayHaveLeftIsHeldWhileOneStandsBesideOrTheyAreSeen) {
  for (const bool seen : {false, true}) {
    SetUpAgain();
    Stand(0.0, 0.0, 0.0);
    Feed(1.0, {Thing(Kind::kPerson, 1.232, 0.643)});
    Feed(1.2, {Thing(Kind::kPerson, 1.232, 0.643)});
    const uint32_t id = tracker.tracks().begin()->first;
    // Just beside the view now; another one comes up to them within it.
    Stand(0.0, 0.0, -6.0 * kDeg);
    double t = 1.4;
    for (double y = -0.6; y < 0.57; y += 0.1, t += 0.2) Feed(t, {Thing(Kind::kPerson, 1.308, y)});
    ASSERT_EQ(tracker.tracks().size(), 2u);
    ASSERT_GE(tracker.TrackOf(id)->passed_at, 0.0);
    for (; t < 80.0; t += 0.2) {
      if (!seen) {
        Feed(t, {Thing(Kind::kPerson, 1.308, 0.568)});
      } else {
        pose.stamp = t;
        tracker.OnPose(pose, t);
        Frame frame = At(t);
        frame.unplaced.push_back({Kind::kPerson, 43.0 * kDeg, 35.0 * kDeg});
        tracker.OnFrame(frame, t + 0.05);
      }
      tracker.Tick(t);
    }
    EXPECT_NE(tracker.TrackOf(id), nullptr) << seen;
  }
}

// A person at the edge of the view keeps one track, also where the find lies in it and the track just beside.
TEST_F(TrackerTest, APersonAtTheEdgeOfTheViewKeepsOneTrack) {
  Feed(1.0, {Thing(Kind::kPerson, 1.2, 0.5)});
  Feed(1.2, {Thing(Kind::kPerson, 1.2, 0.5)});
  Stand(0.0, 0.0, -45.0 * kDeg);
  Feed(1.4);
  const Track& track = tracker.tracks().begin()->second;
  const double c = std::cos(pose.heading), s = std::sin(pose.heading);
  const double x = c * track.x + s * track.y, y = -s * track.x + c * track.y;
  Feed(1.6, {Thing(Kind::kPerson, x + 0.2, y - 0.2)});
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST_F(TrackerTest, ThingsOfOtherKindsStaySeparate) {
  Feed(1.0, {Thing(Kind::kPerson, 2.0, 0.0), Thing(Kind::kObject, 2.1, 0.0)});
  EXPECT_EQ(tracker.tracks().size(), 2u);
}

TEST_F(TrackerTest, APersonSeenAsAnObjectForAWhileStaysAPerson) {
  Feed(1.0, {Thing(Kind::kPerson, 1.5, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.5, 0.0)});
  for (double t = 1.4; t < 3.5; t += 0.2) Feed(t, {Thing(Kind::kObject, 1.5, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kPerson);
  EXPECT_TRUE(tracker.tracks().begin()->second.confirmed);
  // An animal seen as a person becomes one, never the other way.
  Feed(3.6, {Thing(Kind::kAnimal, 1.5, 0.0)});
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kPerson);
}

// A thing and a person nearer to each other than the scatter of their finds keep one track each, also when the find
// of the thing lies nearer the person's track and comes first in the frame.
TEST_F(TrackerTest, AFindTakesATrackOfItsOwnKindFirst) {
  Feed(1.0, {Thing(Kind::kObject, 1.20, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 1.20, 0.0)});
  Feed(1.4, {Thing(Kind::kObject, 1.20, 0.0), Thing(Kind::kPerson, 1.26, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 2u);
  for (double t = 1.6; t < 2.5; t += 0.2) {
    Feed(t, {Thing(Kind::kObject, 1.25, 0.0), Thing(Kind::kPerson, 1.21, 0.0)});
  }
  ASSERT_EQ(tracker.tracks().size(), 2u);
  std::multiset<Kind> kinds;
  for (const auto& [id, track] : tracker.tracks()) kinds.insert(track.kind);
  EXPECT_EQ(kinds, (std::multiset<Kind>{Kind::kObject, Kind::kPerson}));
}

// A surer find of a thing beside a person does not take the person's track: the person's find keeps it.
TEST_F(TrackerTest, ASurerThingBesideAPersonLeavesItsTrack) {
  Feed(1.0, {Thing(Kind::kPerson, 1.5, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.5, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const uint32_t person = tracker.tracks().begin()->first;
  Feed(1.4, {Thing(Kind::kObject, 1.5, 0.0, 0.95), Thing(Kind::kPerson, 1.56, 0.0, 0.6)});
  ASSERT_EQ(tracker.tracks().size(), 2u);
  for (const auto& [id, track] : tracker.tracks()) {
    EXPECT_EQ(track.kind, id == person ? Kind::kPerson : Kind::kObject) << id;
  }
}

// A frame whose stamp lies far behind the newest pose sees nothing now, even when it comes at once.
TEST_F(TrackerTest, ALateFrameSeesNothing) {
  Feed(1.0, {Thing(Kind::kPerson, 1.5, 0.0)});
  pose.stamp = 3.0;
  tracker.OnPose(pose, 3.0);
  const FrameResult result = tracker.OnFrame(At(1.5, {}), 3.05);
  EXPECT_TRUE(result.late);
  EXPECT_FALSE(result.used);
}

TEST_F(TrackerTest, WhereDepthAloneStopsAClassOfTheModelNamesTheSameThing) {
  TrackerConfig config;
  config.unknown_stops = true;
  tracker = Tracker(config);
  tracker.SetSources({"stereo"});
  Feed(1.0, {Thing(Kind::kUnknown, 2.0, 0.0)});
  Feed(1.2, {Thing(Kind::kAnimal, 2.0, 0.0)});
  for (double t = 1.4; t < 4.0; t += 0.2) Feed(t, {Thing(Kind::kUnknown, 2.0, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kAnimal);
  EXPECT_EQ(tracker.tracks().begin()->second.class_name, "hedgehog");
}

TEST_F(TrackerTest, WhileItStopsNothingDepthAloneHasNoPartInOtherTracks) {
  const Find lump = Thing(Kind::kUnknown, 1.4, 0.0), person = Thing(Kind::kPerson, 1.4, 0.0);
  Feed(1.0, {lump});
  Feed(1.2, {lump});
  // One find of a person there confirms nobody.
  EXPECT_TRUE(Feed(1.4, {person, lump}).confirmed.empty());
  ASSERT_EQ(tracker.tracks().size(), 2u);
  EXPECT_FALSE(tracker.StatusAt(1.5).stop);
  Feed(1.6, {person, lump});
  EXPECT_TRUE(tracker.StatusAt(1.7).stop);
  // The person leaves, the thing stays: it does not hold the place for the person.
  for (double t = 1.8; t < 3.3; t += 0.2) Feed(t, {lump});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks().begin()->second.kind, Kind::kUnknown);
  EXPECT_FALSE(tracker.StatusAt(3.3).stop);
}

TEST_F(TrackerTest, DepthAloneCountsAnywhereAndIsSeenFreeOnlyWhereTheGroundWasSeen) {
  Feed(1.0, {Thing(Kind::kUnknown, 0.466 + 3.2, 0.0)});
  Feed(1.2, {Thing(Kind::kUnknown, 0.466 + 3.2, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_TRUE(tracker.tracks().begin()->second.confirmed);
  // In the view, but beyond where the ground was seen.
  for (double t = 1.4; t < 5.0; t += 0.2) EXPECT_TRUE(Feed(t).ended.empty()) << t;
  Stand(0.9, 0.0, 0.0);
  for (double t = 5.0; t < 6.5; t += 0.2) Feed(t);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, AWalkingPersonKeepsItsTrack) {
  for (int i = 0; i < 10; ++i) Feed(1.0 + 0.2 * i, {Thing(Kind::kPerson, 3.5 - 0.25 * i, 0.5)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_NEAR(tracker.tracks().begin()->second.x, 3.5 - 0.25 * 9, 0.1);
}

TEST_F(TrackerTest, AThingEndsOnlyOnceItsPlaceIsSeenFreeLongEnough) {
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 2.0, 0.0)});
  for (double t = 1.4; t < 2.3; t += 0.2) EXPECT_TRUE(Feed(t).ended.empty()) << t;
  Feed(2.4);
  Feed(2.6);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, SeenFreeCountsOnlyFramesInARowThatSee) {
  enum class Gap { kNoSight, kNoPose, kSilence };
  for (const Gap gap : {Gap::kNoSight, Gap::kNoPose, Gap::kSilence}) {
    tracker = Tracker();
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
    Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
    Feed(1.2, {Thing(Kind::kObject, 2.0, 0.0)});
    // One frame misses it, then the sensor sees nothing for 5 s.
    EXPECT_TRUE(Feed(1.4).ended.empty());
    for (double t = 1.6; t < 6.5 && gap != Gap::kSilence; t += 0.2) {
      Frame frame = At(t);
      frame.sight = gap != Gap::kNoSight;
      tracker.OnFrame(frame, t + 0.05);
    }
    // Two more misses are not a second of its place seen free.
    EXPECT_TRUE(Feed(6.6).ended.empty()) << static_cast<int>(gap);
    EXPECT_TRUE(Feed(6.8).ended.empty()) << static_cast<int>(gap);
    EXPECT_TRUE(Feed(7.0).ended.empty()) << static_cast<int>(gap);
    EXPECT_TRUE(Feed(7.2).ended.empty()) << static_cast<int>(gap);
    EXPECT_TRUE(Feed(7.4).ended.empty()) << static_cast<int>(gap);
    Feed(7.6);
    Feed(7.8);
    EXPECT_TRUE(tracker.tracks().empty()) << static_cast<int>(gap);
  }
}

TEST_F(TrackerTest, AThingTooNearToSeeIsNotSeenFree) {
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 2.0, 0.0)});
  // The mower drove up: the thing lies 0.2 m ahead of the camera, under its view.
  Stand(1.3, 0.0, 0.0);
  for (double t = 1.4; t < 5.0; t += 0.2) Feed(t);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_FALSE(tracker.tracks().begin()->second.in_view);
  // Right at the nose it lies in the stop zone: out of view it never runs out of time there.
  EXPECT_TRUE(tracker.Tick(20.0).empty());
  EXPECT_TRUE(tracker.Tick(31.3).empty());
  // Once the mower left it behind, it does.
  Stand(-2.0, 0.0, 0.0);
  pose.stamp = 31.4;
  tracker.OnPose(pose, pose.stamp);
  EXPECT_EQ(tracker.Tick(31.4).size(), 1u);
}

TEST_F(TrackerTest, AThingOutOfViewAndOutOfTheZonesRunsOutOfTime) {
  Feed(1.0, {Thing(Kind::kObject, 3.5, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 3.5, 0.0)});
  // Turned away: the thing lies behind the view, farther than any zone.
  Stand(0.0, 0.0, M_PI);
  for (double t = 1.4; t < 3.0; t += 0.2) Feed(t);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.Tick(31.3).size(), 1u);
}

TEST_F(TrackerTest, EachTrackCarriesItsZone) {
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 0.5, 0.0);
  Find dog = Thing(Kind::kAnimal, 0.605 + 0.1 + 1.5, 0.0);
  ball.cov_xx = ball.cov_yy = dog.cov_xx = dog.cov_yy = 0.0;
  dog.y = 0.6;
  for (const double t : {1.0, 1.2}) {
    pose.stamp = t;
    tracker.OnPose(pose, pose.stamp);
    tracker.OnFrame(At(t, {ball, dog}), t);
  }
  const Status status = tracker.StatusAt(1.3);
  ASSERT_EQ(status.tracks.size(), 2u);
  for (const TrackView& view : status.tracks) {
    EXPECT_EQ(view.zone, view.track->kind == Kind::kObject ? Zone::kStop : Zone::kSlow);
  }
  EXPECT_TRUE(status.stop);
  EXPECT_EQ(status.stop_kind, Kind::kObject);
  EXPECT_TRUE(status.slow);
}

TEST_F(TrackerTest, WithoutSightNothingIsSeenFree) {
  Feed(1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  Feed(1.2, {Thing(Kind::kObject, 2.0, 0.0)});
  for (double t = 1.4; t < 5.0; t += 0.2) {
    Frame frame = At(t);
    frame.sight = false;
    frame.reason = "TOO_DARK";
    tracker.OnFrame(frame, t);
  }
  EXPECT_EQ(tracker.tracks().size(), 1u);
  const Status status = tracker.StatusAt(5.0);
  EXPECT_FALSE(status.sight);
  EXPECT_EQ(status.reason, "TOO_DARK");
  EXPECT_EQ(status.source, "stereo");
}

TEST_F(TrackerTest, ASensorWithoutFramesHasNoSight) {
  const Status status = tracker.StatusAt(0.5);
  EXPECT_FALSE(status.sight);
  EXPECT_EQ(status.reason, "NO_SIGNAL");
  Feed(1.6);
  EXPECT_TRUE(tracker.StatusAt(1.7).sight);
  EXPECT_FALSE(tracker.StatusAt(2.7).sight);
}

TEST_F(TrackerTest, WithoutSensorsThereIsSight) {
  Tracker none;
  EXPECT_TRUE(none.StatusAt(100.0).sight);
}

TEST_F(TrackerTest, AnUnconfirmedThingNeverStops) {
  Feed(1.0, {Thing(Kind::kPerson, 1.0, 0.0)});
  const Status status = tracker.StatusAt(1.1);
  EXPECT_FALSE(status.stop);
  ASSERT_EQ(status.tracks.size(), 1u);
}

// Confirms one thing in base_link of the mower at this pose and returns the status.
Status Confirmed(Tracker& tracker, const Find& find, Pose pose = {}) {
  for (const double t : {1.0, 1.2}) {
    pose.stamp = t;
    tracker.OnPose(pose, pose.stamp);
    tracker.OnFrame(At(t, {find}), t);
  }
  return tracker.StatusAt(1.3);
}

TEST_F(TrackerTest, AnObjectRightAheadStops) {
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 0.8, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  const Status status = Confirmed(tracker, ball);
  EXPECT_TRUE(status.stop);
  EXPECT_EQ(status.stop_kind, Kind::kObject);
  EXPECT_FALSE(status.slow);
  ASSERT_EQ(status.tracks.size(), 1u);
  EXPECT_NEAR(status.tracks[0].ahead, 0.8, 1e-9);
}

TEST_F(TrackerTest, AnObjectBesideTheCorridorDoesNotStop) {
  Find ball = Thing(Kind::kObject, 1.5, 0.235 + 0.15 + 0.1 + 0.05);
  ball.cov_xx = ball.cov_yy = 0.0;
  EXPECT_FALSE(Confirmed(tracker, ball).stop);
}

TEST_F(TrackerTest, AnObjectFartherThanItsZoneDoesNotStop) {
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 1.2, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  EXPECT_FALSE(Confirmed(tracker, ball).stop);
}

TEST_F(TrackerTest, TheSpreadOfAThingCountsNearer) {
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 1.0, 0.0);
  ball.cov_xx = 0.09;
  ball.cov_yy = 0.0;
  EXPECT_TRUE(Confirmed(tracker, ball).stop);
}

TEST_F(TrackerTest, APersonStopsFartherAndSlowsFartherStill) {
  Find person = Thing(Kind::kPerson, 0.605 + 0.1 + 0.9, 0.5);
  person.cov_xx = person.cov_yy = 0.0;
  Status status = Confirmed(tracker, person);
  EXPECT_TRUE(status.stop);
  EXPECT_EQ(status.stop_kind, Kind::kPerson);

  Tracker far;
  far.SetSources({"stereo"});
  far.SetBody({0.605, 0.12, 0.235});
  person.x = 0.605 + 0.1 + 1.8;
  status = Confirmed(far, person);
  EXPECT_FALSE(status.stop);
  EXPECT_TRUE(status.slow);
}

TEST_F(TrackerTest, AnAnimalBesideTheBodyStops) {
  Find animal = Thing(Kind::kAnimal, 0.3, 0.235 + 0.1 + 0.8);
  animal.cov_xx = animal.cov_yy = 0.0;
  // Outside the view of the camera, but a find is a find.
  const Status status = Confirmed(tracker, animal);
  EXPECT_TRUE(status.stop);
  EXPECT_FALSE(status.slow);
}

TEST_F(TrackerTest, DepthAloneStopsOnlyWhenAsked) {
  Find lump = Thing(Kind::kUnknown, 1.3, 0.0);
  lump.cov_xx = lump.cov_yy = 0.0;
  const Status shown = Confirmed(tracker, lump);
  EXPECT_FALSE(shown.stop);
  EXPECT_FALSE(shown.slow);
  ASSERT_EQ(shown.tracks.size(), 1u);
  EXPECT_EQ(shown.tracks[0].zone, Zone::kNone);
  EXPECT_TRUE(shown.tracks[0].in_way);
  SetUpAgain();
  Find beside = lump;
  beside.y = 0.7;
  const Status passed = Confirmed(tracker, beside);
  ASSERT_EQ(passed.tracks.size(), 1u);
  EXPECT_FALSE(passed.tracks[0].in_way);
  TrackerConfig config;
  config.unknown_stops = true;
  Tracker strict(config);
  strict.SetSources({"stereo"});
  strict.SetBody({0.605, 0.12, 0.235});
  EXPECT_TRUE(Confirmed(strict, lump).stop);
}

TEST_F(TrackerTest, TheNearestOfSeveralStopsIsNamed) {
  Find near = Thing(Kind::kObject, 1.2, 0.0);
  Find person = Thing(Kind::kPerson, 2.0, 0.3);
  near.cov_xx = near.cov_yy = person.cov_xx = person.cov_yy = 0.0;
  Feed(1.0, {near, person});
  Feed(1.2, {near, person});
  const Status status = tracker.StatusAt(1.3);
  EXPECT_TRUE(status.stop);
  EXPECT_EQ(status.stop_kind, Kind::kObject);
}

TEST_F(TrackerTest, TheZonesFollowTheHeadingOfTheMower) {
  Tracker turned;
  turned.SetSources({"stereo"});
  turned.SetBody({0.605, 0.12, 0.235});
  Find ball = Thing(Kind::kObject, 1.3, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  EXPECT_TRUE(Confirmed(turned, ball, {0.0, 4.0, 4.0, 90.0 * kDeg, 0.0}).stop);
  // Now it faces the other way: the ball lies behind it.
  turned.OnPose({1.4, 4.0, 4.0, -90.0 * kDeg, 0.0}, 1.4);
  EXPECT_FALSE(turned.StatusAt(1.5).stop);
}

TEST(Inside, ADiscCountsOnlyWhollyInsideTheSector) {
  const ViewSector view = Front();
  EXPECT_TRUE(Inside(view, 2.0, 0.0, 0.1));
  EXPECT_FALSE(Inside(view, 0.466 + 0.45, 0.0, 0.1)) << "reaches under range_min";
  EXPECT_FALSE(Inside(view, 0.466 + 3.95, 0.0, 0.1)) << "reaches past range_max";
  const double edge = 43.0 * kDeg;
  EXPECT_FALSE(Inside(view, 0.466 + 2.0 * std::cos(edge), 2.0 * std::sin(edge), 0.05));
  EXPECT_TRUE(Inside(view, 0.466 + 2.0 * std::cos(edge - 0.1), 2.0 * std::sin(edge - 0.1), 0.05));
}

TEST(Inside, ASectorAcrossTheBackWorks) {
  const ViewSector rear{-0.2, 0.0, -150.0 * kDeg, 150.0 * kDeg, 0.3, 3.0};
  EXPECT_TRUE(Inside(rear, -2.0, 0.0, 0.1));
  EXPECT_FALSE(Inside(rear, 2.0, 0.0, 0.1));
  EXPECT_FALSE(Inside(rear, -0.2, 2.0, 0.1));
}

TEST(Kinds, NamesGoBothWays) {
  for (Kind kind : {Kind::kPerson, Kind::kAnimal, Kind::kObject, Kind::kUnknown}) {
    Kind parsed;
    ASSERT_TRUE(ParseKind(KindName(kind), &parsed));
    EXPECT_EQ(parsed, kind);
  }
  Kind parsed;
  EXPECT_FALSE(ParseKind("dog", &parsed));
}

}  // namespace
TEST_F(TrackerTest, AThingTheEdgeOfTheViewCutsIsNotSeenFree) {
  // At 37 deg from the camera its disc lies in the view, with the margin and its spread it reaches past 43 deg.
  const double d = 1.5, angle = 37.0 * kDeg;
  Find dog = Thing(Kind::kAnimal, 0.466 + d * std::cos(angle), d * std::sin(angle));
  Feed(1.0, {dog});
  Feed(1.2, {dog});
  for (double t = 1.4; t < 5.0; t += 0.2) EXPECT_TRUE(Feed(t).ended.empty()) << t;
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_FALSE(tracker.tracks().begin()->second.in_view);
}

TEST_F(TrackerTest, AThingThatStopsLeavesTheZoneOnlyWellBeyondItsEdge) {
  // A ball right on the edge of the stop zone of objects, 0.8 m ahead of the nose.
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 0.79, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  ASSERT_TRUE(Confirmed(tracker, ball).stop);
  tracker.Tick(1.3);
  // The pose wanders back by 5 cm: it still stops.
  pose = {1.4, -0.05, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.4);
  EXPECT_TRUE(tracker.StatusAt(1.4).stop);
  // Beyond the release it lets go, and needs the zone itself again to stop.
  pose = {1.5, -0.25, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.5);
  EXPECT_FALSE(tracker.StatusAt(1.5).stop);
  pose = {1.6, -0.05, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.6);
  EXPECT_FALSE(tracker.StatusAt(1.6).stop);
}

TEST_F(TrackerTest, APersonThatStopsHoldsWhileInTheWayWithinTheSlowZone) {
  Find person = Thing(Kind::kPerson, 0.605 + 0.1 + 0.9, 0.0);
  person.cov_xx = person.cov_yy = 0.0;
  ASSERT_TRUE(Confirmed(tracker, person).stop);
  tracker.Tick(1.3);
  // Its place comes out 0.5 m farther (beyond the release of 0.2 m): it still stops.
  pose = {1.4, -0.5, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.4);
  EXPECT_TRUE(tracker.StatusAt(1.4).stop);
  // Beyond the slow zone it lets go, and needs the stop zone itself again to stop.
  pose = {1.5, -1.2, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.5);
  EXPECT_FALSE(tracker.StatusAt(1.5).stop);
  pose = {1.6, -0.5, 0.0, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.6);
  const Status status = tracker.StatusAt(1.6);
  EXPECT_FALSE(status.stop);
  EXPECT_TRUE(status.slow);
}

TEST_F(TrackerTest, APersonThatStopsLetsGoOnceOutOfTheWay) {
  Find person = Thing(Kind::kPerson, 0.605 + 0.1 + 0.9, 0.0);
  person.cov_xx = person.cov_yy = 0.0;
  ASSERT_TRUE(Confirmed(tracker, person).stop);
  tracker.Tick(1.3);
  // The mower stands 1.5 m aside: the person is out of its corridor and out of reach around it.
  pose = {1.4, 0.0, -1.5, 0.0, 0.0};
  tracker.OnPose(pose, pose.stamp);
  tracker.Tick(1.4);
  EXPECT_FALSE(tracker.StatusAt(1.4).stop);
}

TEST(Body, WithoutItTheSensorsAreNotSetUp) {
  Tracker tracker;
  tracker.SetSources({"stereo"});
  tracker.OnPose({1.0, 0.0, 0.0, 0.0, 0.0}, 1.0);
  tracker.OnFrame(At(1.0), 1.0);
  Status status = tracker.StatusAt(1.1);
  EXPECT_FALSE(status.sight);
  EXPECT_EQ(status.reason, "NOT_SET_UP");
  tracker.SetBody({0.605, 0.12, 0.235});
  EXPECT_TRUE(tracker.StatusAt(1.1).sight);
}

TEST(Pose, TheErrorOfTheHeadingWidensAFindByItsDistance) {
  Tracker tracker;
  tracker.SetSources({"stereo"});
  tracker.SetBody({0.605, 0.12, 0.235});
  Pose pose{1.0, 0.0, 0.0, 0.0, 0.0};
  pose.heading_accuracy = 0.1;
  tracker.OnPose(pose, pose.stamp);
  tracker.OnFrame(At(1.0, {Thing(Kind::kObject, 2.0, 0.0)}), 1.0);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const Track& track = tracker.tracks().begin()->second;
  EXPECT_NEAR(track.cov_yy, 0.0025 + 0.04, 1e-9);
  EXPECT_NEAR(track.cov_xx, 0.01 + 0.04, 1e-9);
}

TEST(Pose, OneThatIsNotFiniteIsLeftOut) {
  Tracker tracker;
  tracker.SetSources({"stereo"});
  tracker.SetBody({0.605, 0.12, 0.235});
  tracker.OnPose({1.0, 0.0, 0.0, 0.0, std::nan("")}, 1.0);
  EXPECT_TRUE(tracker.OnFrame(At(1.0, {Thing(Kind::kObject, 2.0, 0.0)}), 1.0).no_pose);
  EXPECT_TRUE(tracker.tracks().empty());
}

// The stamps run on a clock that is set while the mower works; ages count by when things arrived.
class ClockTest : public TrackerTest {
 protected:
  // A frame and its pose that arrive at now with this stamp.
  FrameResult FeedAt(double now, double stamp, std::vector<Find> finds = {}) {
    pose.stamp = stamp;
    tracker.OnPose(pose, now);
    return tracker.OnFrame(At(stamp, std::move(finds)), now);
  }
};

TEST_F(ClockTest, ASensorOrPoseThatStoppedIsOldWhateverTheStampsSay) {
  for (const double offset : {3600.0, -3600.0}) {
    tracker = Tracker();
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
    FeedAt(10.0, 10.0 + offset);
    EXPECT_TRUE(tracker.StatusAt(10.5).sight) << offset;
    EXPECT_FALSE(tracker.StatusAt(11.5).sight) << offset;
    // The frames go on, the poses stopped.
    FeedAt(12.0, 12.0 + offset);
    for (double t = 12.2; t < 14.0; t += 0.2) tracker.OnFrame(At(12.0 + offset), t);
    const Status status = tracker.StatusAt(14.0);
    EXPECT_FALSE(status.sight) << offset;
    EXPECT_EQ(status.reason, "NO_POSE") << offset;
  }
}

TEST_F(ClockTest, TheStampsSetBackLeaveASilentSensorWithoutSight) {
  FeedAt(100.0, 5000.0);
  ASSERT_TRUE(tracker.StatusAt(100.1).sight);
  // The clock of the stamps goes back a minute: poses come again, the sensor says nothing more.
  for (double t = 100.2; t < 102.0; t += 0.2) {
    pose.stamp = 4840.0 + t;
    tracker.OnPose(pose, t);
  }
  const Status status = tracker.StatusAt(102.0);
  EXPECT_FALSE(status.sight);
  EXPECT_EQ(status.source, "stereo");
}

TEST_F(ClockTest, ATrackRunsOutOfTimeByArrival) {
  FeedAt(1.0, 5001.0, {Thing(Kind::kObject, 3.0, 0.0)});
  FeedAt(1.2, 5001.2, {Thing(Kind::kObject, 3.0, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_TRUE(tracker.Tick(31.0).empty());
  EXPECT_EQ(tracker.Tick(31.3).size(), 1u);
}

TEST_F(ClockTest, AJumpOfTheStampsSeesNothingFree) {
  FeedAt(1.0, 1.0, {Thing(Kind::kObject, 2.0, 0.0)});
  FeedAt(1.2, 1.2, {Thing(Kind::kObject, 2.0, 0.0)});
  EXPECT_TRUE(FeedAt(1.4, 1.4).ended.empty());
  EXPECT_TRUE(FeedAt(1.6, 1.6).ended.empty());
  // The clock is set an hour ahead between two frames.
  EXPECT_TRUE(FeedAt(1.8, 3601.8).ended.empty());
  EXPECT_TRUE(FeedAt(2.0, 3602.0).ended.empty());
  EXPECT_EQ(tracker.tracks().size(), 1u);
  FeedAt(2.2, 3602.2);
  FeedAt(2.4, 3602.4);
  FeedAt(2.6, 3602.6);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, AFrameWithAFindThatCannotBeReadSeesNothing) {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  const auto spoil = [&](int which, Find* find) {
    switch (which) {
      case 0: find->x = nan; break;
      case 1: find->y = inf; break;
      case 2: find->score = nan; break;
      case 3: find->radius = nan; break;
      case 4: find->cov_xx = nan; break;
      case 5: find->cov_xy = -inf; break;
      default: find->cov_yy = nan; break;
    }
  };
  for (int which = 0; which < 7; which++) {
    tracker = Tracker();
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
    Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
    Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
    ASSERT_EQ(tracker.tracks().size(), 1u);
    // The person is there still, the sensor gives it a number nobody can use: 3 s of that free nothing.
    for (double t = 1.4; t < 4.5; t += 0.2) {
      Find find = Thing(Kind::kPerson, 1.4, 0.0);
      spoil(which, &find);
      const FrameResult result = Feed(t, {find});
      EXPECT_TRUE(result.unreadable) << which;
      EXPECT_FALSE(result.used) << which;
    }
    EXPECT_EQ(tracker.tracks().size(), 1u) << which;
    const Status status = tracker.StatusAt(4.5);
    EXPECT_FALSE(status.sight) << which;
    EXPECT_EQ(status.reason, "NO_SIGNAL") << which;
    EXPECT_TRUE(status.stop) << which;
  }
  // A height nobody knows is no fault.
  Find cut = Thing(Kind::kPerson, 1.4, 0.0);
  cut.height = nan;
  EXPECT_TRUE(Feed(5.0, {cut}).used);
}

TEST_F(TrackerTest, AFrameWithAViewThatCannotBeReadSeesNothing) {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  const ViewSector views[] = {{0.466, 0.0, 0.75, -0.75, 0.4, nan},  {0.466, 0.0, 0.75, -0.75, 0.4, inf},
                              {0.466, 0.0, 0.75, -0.75, nan, 4.0},  {0.466, 0.0, 0.75, -0.75, -0.1, 4.0},
                              {0.466, 0.0, 0.75, -0.75, 4.0, 0.4},  {0.466, 0.0, nan, -0.75, 0.4, 4.0},
                              {0.466, 0.0, 0.75, inf, 0.4, 4.0},    {nan, 0.0, 0.75, -0.75, 0.4, 4.0},
                              {0.466, nan, 0.75, -0.75, 0.4, 4.0},  {0.466, 0.0, 0.75, -0.75, 0.4, 4.0, nan},
                              {0.466, 0.0, 0.75, -0.75, 0.4, 4.0, -0.1}};
  for (const ViewSector& view : views) {
    tracker = Tracker();
    tracker.SetSources({"stereo"});
    tracker.SetBody({0.605, 0.12, 0.235});
    // A thing 0.2 m ahead of the nose, nearer than the camera sees.
    Feed(1.0, {Thing(Kind::kObject, 1.2, 0.0)});
    Feed(1.2, {Thing(Kind::kObject, 1.2, 0.0)});
    ASSERT_EQ(tracker.tracks().size(), 1u);
    for (double t = 1.4; t < 4.5; t += 0.2) {
      pose.stamp = t;
      tracker.OnPose(pose, t);
      Frame frame = At(t);
      frame.view = view;
      EXPECT_TRUE(tracker.OnFrame(frame, t + 0.05).unreadable);
    }
    EXPECT_EQ(tracker.tracks().size(), 1u);
    EXPECT_FALSE(tracker.StatusAt(4.5).sight);
  }
}

// A person 1.4 m ahead the sensor sees without a place for it (no depth), as a direction inside its view.
Frame Unplaced(double stamp, Kind kind, double angle_left, double angle_right) {
  Frame frame = At(stamp);
  frame.unplaced.push_back({kind, angle_left, angle_right});
  return frame;
}

TEST_F(TrackerTest, AThingSeenWithoutAPlaceInItsDirectionIsNotSeenFree) {
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  // The camera sees the person still, without a place for it: its track stays, however long.
  for (double t = 1.4; t < 6.0; t += 0.2) {
    pose.stamp = t;
    tracker.OnPose(pose, t);
    EXPECT_TRUE(tracker.OnFrame(Unplaced(t, Kind::kPerson, 5.0 * kDeg, -5.0 * kDeg), t + 0.05).ended.empty()) << t;
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const Track& track = tracker.tracks().begin()->second;
  EXPECT_LT(track.free_since, 0.0);
  // No find: its place and the stamp of its last find are as they were.
  EXPECT_NEAR(track.last_seen, 1.2, 1e-9);
  EXPECT_TRUE(tracker.StatusAt(6.0).stop);
  // Gone from the image, it is seen free after its second.
  for (double t = 6.0; t < 7.5; t += 0.2) Feed(t);
  EXPECT_TRUE(tracker.tracks().empty());
}

// A person that stopped the mower walks away ahead and has no place any more beyond 3 m, only its direction: its track
// went along, the stop ends where the slow zone does, and the mower stays slow.
TEST_F(TrackerTest, APersonThatWalkedAwayBeforeItLostItsPlaceStopsNoMore) {
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  ASSERT_TRUE(tracker.StatusAt(1.2).stop);
  double x = 1.4;
  double t = 1.4;
  for (; x < 3.4; t += 0.2) {
    x += 0.2;
    Feed(t, {Thing(Kind::kPerson, x, 0.0)});
    tracker.Tick(t);
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  for (const double end = t + 5.0; t < end; t += 0.2) {
    pose.stamp = t;
    tracker.OnPose(pose, t);
    tracker.OnFrame(Unplaced(t, Kind::kPerson, 5.0 * kDeg, -5.0 * kDeg), t + 0.05);
    tracker.Tick(t);
    EXPECT_FALSE(tracker.StatusAt(t).stop) << t;
    EXPECT_TRUE(tracker.StatusAt(t + 0.1).slow) << t;
  }
}

// A person whose place the ground puts too far comes as a find there and by its direction: the nearer track of it from
// before keeps the stop, and once nobody is seen any more both end.
TEST_F(TrackerTest, APersonToldBothWaysKeepsTheStopUntilItIsGone) {
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  ASSERT_TRUE(tracker.StatusAt(1.2).stop);
  double t = 1.4;
  for (; t < 6.0; t += 0.2) {
    pose.stamp = t;
    tracker.OnPose(pose, t);
    Frame both = Unplaced(t, Kind::kPerson, 5.0 * kDeg, -5.0 * kDeg);
    both.finds = {Thing(Kind::kPerson, 3.1, 0.0)};
    tracker.OnFrame(both, t + 0.05);
    tracker.Tick(t + 0.05);
    EXPECT_TRUE(tracker.StatusAt(t + 0.1).stop) << t;
    EXPECT_TRUE(tracker.StatusAt(t + 0.1).slow) << t;
  }
  EXPECT_EQ(tracker.tracks().size(), 2u);
  for (const double end = t + 1.5; t < end; t += 0.2) {
    Feed(t);
    tracker.Tick(t + 0.05);
  }
  EXPECT_TRUE(tracker.tracks().empty());
  EXPECT_FALSE(tracker.StatusAt(t).stop);
  EXPECT_FALSE(tracker.StatusAt(t).slow);
}

TEST_F(TrackerTest, APersonWithoutAPlaceSlowsTheMowerWhileItIsSeen) {
  Feed(1.0);
  EXPECT_FALSE(tracker.StatusAt(1.1).slow);
  pose.stamp = 1.2;
  tracker.OnPose(pose, 1.2);
  tracker.OnFrame(Unplaced(1.2, Kind::kPerson, 5.0 * kDeg, -5.0 * kDeg), 1.25);
  EXPECT_TRUE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.StatusAt(1.3).slow);
  EXPECT_TRUE(tracker.StatusAt(2.2).slow);
  EXPECT_FALSE(tracker.StatusAt(2.3).slow);
  // A thing that is not living slows nothing.
  pose.stamp = 3.0;
  tracker.OnPose(pose, 3.0);
  Frame object = At(3.0);
  object.unplaced.push_back({Kind::kObject, 5.0 * kDeg, -5.0 * kDeg});
  tracker.OnFrame(object, 3.05);
  EXPECT_FALSE(tracker.StatusAt(3.1).slow);
}

TEST_F(TrackerTest, ADirectionWithoutAPlaceKeepsOnlyWhatLiesInItAndCouldBeIt) {
  // A person to the left, a ball to the right, both in view.
  Feed(1.0, {Thing(Kind::kPerson, 2.0, 0.8), Thing(Kind::kObject, 2.0, -0.8)});
  Feed(1.2, {Thing(Kind::kPerson, 2.0, 0.8), Thing(Kind::kObject, 2.0, -0.8)});
  ASSERT_EQ(tracker.tracks().size(), 2u);
  // A person without a place to the right, where the ball lay: the ball is seen free, the person to the left as well.
  for (double t = 1.4; t < 3.0; t += 0.2) {
    pose.stamp = t;
    tracker.OnPose(pose, t);
    tracker.OnFrame(Unplaced(t, Kind::kPerson, -20.0 * kDeg, -35.0 * kDeg), t + 0.05);
  }
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST_F(TrackerTest, AnAnimalWithoutAPlaceKeepsAPersonInItsDirection) {
  // What a find with a place could have been matched to is kept: a person seen as an animal for a while.
  Feed(1.0, {Thing(Kind::kPerson, 1.4, 0.0)});
  Feed(1.2, {Thing(Kind::kPerson, 1.4, 0.0)});
  for (double t = 1.4; t < 4.0; t += 0.2) {
    pose.stamp = t;
    tracker.OnPose(pose, t);
    tracker.OnFrame(Unplaced(t, Kind::kAnimal, 5.0 * kDeg, -5.0 * kDeg), t + 0.05);
  }
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST_F(TrackerTest, AFrameWithADirectionThatCannotBeReadSeesNothing) {
  const double nan = std::nan("");
  Frame odd = Unplaced(1.0, Kind::kPerson, nan, 0.0);
  EXPECT_FALSE(Readable(odd));
  odd = Unplaced(1.0, Kind::kPerson, 0.1, std::numeric_limits<double>::infinity());
  EXPECT_FALSE(Readable(odd));
  // Outside the view of its sensor (43 deg to each side).
  EXPECT_FALSE(Readable(Unplaced(1.0, Kind::kPerson, 60.0 * kDeg, 30.0 * kDeg)));
  EXPECT_FALSE(Readable(Unplaced(1.0, Kind::kPerson, -30.0 * kDeg, -60.0 * kDeg)));
  // Left and right swapped: it would span the back.
  EXPECT_FALSE(Readable(Unplaced(1.0, Kind::kPerson, -5.0 * kDeg, 5.0 * kDeg)));
  EXPECT_TRUE(Readable(Unplaced(1.0, Kind::kPerson, 43.0 * kDeg, -43.0 * kDeg)));
  // More than a sensor may tell.
  Frame many = At(1.0);
  for (size_t i = 0; i <= kMaxUnplaced; i++) many.unplaced.push_back({Kind::kPerson, 5.0 * kDeg, -5.0 * kDeg});
  EXPECT_FALSE(Readable(many));
  many.unplaced.pop_back();
  EXPECT_TRUE(Readable(many));
  Feed(1.0);
  pose.stamp = 1.2;
  tracker.OnPose(pose, 1.2);
  const FrameResult result = tracker.OnFrame(odd, 1.25);
  EXPECT_TRUE(result.unreadable);
  EXPECT_FALSE(tracker.StatusAt(1.3).sight);
}

namespace {

// The view of a camera at the back: 50 deg to each side of straight back, from 0.2 to 2.5 m.
ViewSector Back() {
  return {-0.12, 0.0, -130.0 * kDeg, 130.0 * kDeg, 0.2, 2.5};
}

Frame Behind(double stamp, std::vector<Find> finds = {}) {
  Frame frame = At(stamp, std::move(finds));
  frame.source = "rear";
  frame.view = Back();
  return frame;
}

class WatchTest : public TrackerTest {
 protected:
  WatchTest() { tracker.SetSources({"stereo"}, {"rear"}); }

  // A frame of each sensor with the pose of the mower at its stamp.
  void FeedBoth(double stamp, std::vector<Find> behind = {}) {
    Feed(stamp);
    tracker.OnFrame(Behind(stamp, std::move(behind)), stamp + 0.05);
  }
};

// One that is no number would switch its zone off without a word.
TEST(TrackerConfig, EveryValueHasItsRange) {
  EXPECT_EQ(TrackerConfig().Problem(), "");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (double TrackerConfig::*value :
       {&TrackerConfig::min_score_person, &TrackerConfig::min_score_animal, &TrackerConfig::min_score_object,
        &TrackerConfig::match_distance, &TrackerConfig::match_max, &TrackerConfig::living_speed,
        &TrackerConfig::object_speed, &TrackerConfig::free_seen, &TrackerConfig::track_timeout,
        &TrackerConfig::passed_timeout,
        &TrackerConfig::candidate_timeout, &TrackerConfig::pose_gap, &TrackerConfig::stale,
        &TrackerConfig::stop_living_ahead, &TrackerConfig::stop_living_margin, &TrackerConfig::stop_living_around,
        &TrackerConfig::stop_object_ahead, &TrackerConfig::stop_object_margin, &TrackerConfig::slow_ahead,
        &TrackerConfig::zone_sigma, &TrackerConfig::view_margin, &TrackerConfig::zone_release}) {
    for (const double wrong : {nan, -0.5, std::numeric_limits<double>::infinity()}) {
      TrackerConfig config;
      config.*value = wrong;
      EXPECT_NE(config.Problem(), "") << wrong;
    }
  }
  TrackerConfig config;
  config.stop_living_ahead = 0.0;
  EXPECT_EQ(config.Problem(), "stop_living_ahead is 0.1 to 10, not 0");
  config = {};
  config.confirm_hits = 4;
  EXPECT_EQ(config.Problem(), "confirm_hits is 1 to confirm_frames");
}

}  // namespace

TEST_F(WatchTest, AWatchSensorCountsOnlyForTheSightOfTheWatch) {
  Feed(1.0);
  Status status = tracker.StatusAt(1.1);
  EXPECT_TRUE(status.sight);
  EXPECT_FALSE(status.watch_sight);
  EXPECT_EQ(status.watch_reason, "NO_SIGNAL");
  EXPECT_EQ(status.watch_source, "rear");
  FeedBoth(1.2);
  status = tracker.StatusAt(1.3);
  EXPECT_TRUE(status.sight);
  EXPECT_TRUE(status.watch_sight);
  EXPECT_TRUE(status.watch_reason.empty());
  Frame dark = Behind(1.4);
  dark.sight = false;
  dark.reason = "TOO_DARK";
  Feed(1.4);
  tracker.OnFrame(dark, 1.45);
  status = tracker.StatusAt(1.5);
  EXPECT_TRUE(status.sight);
  EXPECT_FALSE(status.watch_sight);
  EXPECT_EQ(status.watch_reason, "TOO_DARK");
}

TEST_F(WatchTest, AWatchSensorMaySendSlowerThanTheOthers) {
  FeedBoth(1.0);
  Feed(1.9);
  // 1.2 s after its last frame: within WATCH_STALE_S.
  EXPECT_TRUE(tracker.StatusAt(2.2).watch_sight);
  EXPECT_FALSE(tracker.StatusAt(2.35).watch_sight);
  EXPECT_EQ(tracker.StatusAt(2.35).watch_reason, "NO_SIGNAL");
}

TEST_F(WatchTest, WithoutAPoseTheWatchDoesNotSeeEither) {
  FeedBoth(1.0);
  const Status status = tracker.StatusAt(2.1);
  EXPECT_FALSE(status.sight);
  EXPECT_FALSE(status.watch_sight);
  EXPECT_EQ(status.watch_reason, "NO_POSE");
}

TEST_F(WatchTest, AnObjectBehindTheBackStopsOnlyBackwards) {
  Find ball = Thing(Kind::kObject, -0.12 - 0.1 - 0.5, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  FeedBoth(1.0, {ball});
  FeedBoth(1.2, {ball});
  const Status status = tracker.StatusAt(1.3);
  ASSERT_EQ(status.tracks.size(), 1u);
  const TrackView& view = status.tracks[0];
  EXPECT_EQ(view.zone, Zone::kNone);
  EXPECT_EQ(view.zone_behind, Zone::kStop);
  EXPECT_NEAR(view.behind, 0.5, 1e-9);
  EXPECT_FALSE(status.stop);
}

TEST_F(TrackerTest, AnObjectAheadDoesNotStopBackwards) {
  Find ball = Thing(Kind::kObject, 0.605 + 0.1 + 0.5, 0.0);
  ball.cov_xx = ball.cov_yy = 0.0;
  const Status status = Confirmed(tracker, ball);
  ASSERT_EQ(status.tracks.size(), 1u);
  EXPECT_EQ(status.tracks[0].zone, Zone::kStop);
  EXPECT_EQ(status.tracks[0].zone_behind, Zone::kNone);
}

TEST_F(WatchTest, APersonBehindStopsWithinItsZoneAndSlowsFarther) {
  // 0.9 m behind the back: in the stop zone behind, and around the body, which stops both ways.
  Find far = Thing(Kind::kPerson, -0.12 - 0.1 - 0.9, 0.0);
  far.cov_xx = far.cov_yy = 0.0;
  FeedBoth(1.0, {far});
  FeedBoth(1.2, {far});
  Status status = tracker.StatusAt(1.3);
  ASSERT_EQ(status.tracks.size(), 1u);
  EXPECT_EQ(status.tracks[0].zone, Zone::kStop);
  EXPECT_EQ(status.tracks[0].zone_behind, Zone::kStop);
  // 1.5 m behind the back: slow backwards only.
  tracker.Clear();
  Find farther = far;
  farther.x = -0.12 - 0.1 - 1.5;
  FeedBoth(1.4, {farther});
  FeedBoth(1.6, {farther});
  status = tracker.StatusAt(1.7);
  ASSERT_EQ(status.tracks.size(), 1u);
  EXPECT_EQ(status.tracks[0].zone, Zone::kNone);
  EXPECT_EQ(status.tracks[0].zone_behind, Zone::kSlow);
}

TEST_F(WatchTest, AThingThatStopsBackwardsDoesNotRunOutOfTime) {
  Find ball = Thing(Kind::kObject, -0.12 - 0.1 - 0.5, 0.0);
  FeedBoth(1.0, {ball});
  FeedBoth(1.2, {ball});
  // The watch is not asked any more: no frames of it, nothing sees the place free.
  for (double t = 1.4; t < 40.0; t += 0.2) Feed(t);
  EXPECT_TRUE(tracker.Tick(40.0).empty());
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST_F(WatchTest, TheWatchSeesAThingFreeBehind) {
  Find ball = Thing(Kind::kObject, -0.12 - 0.1 - 0.5, 0.0);
  FeedBoth(1.0, {ball});
  FeedBoth(1.2, {ball});
  for (double t = 1.4; t < 3.0; t += 0.2) FeedBoth(t);
  EXPECT_TRUE(tracker.tracks().empty());
}

}  // namespace mowbite_obstacles
