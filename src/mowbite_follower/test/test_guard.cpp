#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "mowbite_follower/guard.h"

using mowbite_follower::BodyRoom;
using mowbite_follower::CapAngular;
using mowbite_follower::CapLinear;
using mowbite_follower::CheckGuard;
using mowbite_follower::DistanceToRing;
using mowbite_follower::GateLost;
using mowbite_follower::GateOpen;
using mowbite_follower::Geofence;
using mowbite_follower::GuardConfig;
using mowbite_follower::GuardInput;
using mowbite_follower::InsideRing;
using mowbite_follower::LineEscape;
using mowbite_follower::Ring;
using mowbite_follower::StopReason;
using mowbite_follower::TurnFixFresh;

namespace {

const Ring kLawn = {{0, 0}, {10, 0}, {10, 6}, {0, 6}};
const Ring kTree = {{4, 2}, {5, 2}, {5, 3}, {4, 3}};

GuardInput Healthy() {
  GuardInput in;
  in.safety_measured = true;
  in.driver_moves = true;
  in.hw_age = 0.1;
  in.emergency = false;
  in.pose_age = 0.05;
  in.pose = {2, 2, 0};
  in.position_accuracy = 0.02;
  in.heading_valid = true;
  in.cross_track = 0.05;
  return in;
}

}  // namespace

TEST(Geofence, InsideOutsideAndDistance) {
  EXPECT_TRUE(InsideRing(kLawn, 5, 3));
  EXPECT_FALSE(InsideRing(kLawn, -0.1, 3));
  Ring closed = kLawn;
  closed.push_back(closed.front());
  EXPECT_TRUE(InsideRing(closed, 9.9, 5.9));
  EXPECT_NEAR(DistanceToRing(kLawn, -0.3, 3), 0.3, 1e-9);
  EXPECT_NEAR(DistanceToRing(closed, 5, 3), 3.0, 1e-9);
}

TEST(Geofence, MarginObstaclesAndProblems) {
  const Geofence fence({kLawn}, {kTree}, 0.5);
  EXPECT_EQ(fence.Problem(), "");
  EXPECT_EQ(fence.Check(1, 1), "");
  EXPECT_EQ(fence.Check(-0.4, 3), "");
  EXPECT_EQ(fence.Check(-0.6, 3), "the mower is 0.60 m outside of the allowed areas at (-0.60, 3.00)");
  EXPECT_NE(fence.Check(4.5, 2.5).find("in an obstacle"), std::string::npos);
  EXPECT_EQ(Geofence({}, {}, 0.5).Problem(), "no allowed area");
  EXPECT_EQ(Geofence({{{0, 0}, {1, 1}}}, {}, 0.5).Problem(), "an allowed area has fewer than 3 points");
  // A point that is no number would make the area or obstacle what it is not.
  const Ring broken = {{4, 2}, {5, std::nan("")}, {5, 3}, {4, 3}};
  EXPECT_NE(Geofence({kLawn}, {broken}, 0.5).Problem(), "");
  EXPECT_NE(Geofence({broken}, {}, 0.5).Problem(), "");
  // Two areas side by side: the gap between them is outside.
  const Ring other = {{12, 0}, {20, 0}, {20, 6}, {12, 6}};
  const Geofence two({kLawn, other}, {}, 0.5);
  EXPECT_EQ(two.Check(15, 3), "");
  EXPECT_NE(two.Check(11, 3), "");
}

// The user 03.12.: the edge of an obstacle of the map is the line of the mower's middle; base_link may get up to the
// allowance into one. The circles of the camera and the station stay obstacles it must never enter.
TEST(Geofence, ObstaclesOfTheMapAllowSomeDepth) {
  const Ring bed = {{6, 2}, {7, 2}, {7, 3}, {6, 3}};
  Geofence fence({kLawn}, {kTree}, 0.5, {bed}, 0.1);
  EXPECT_EQ(fence.Problem(), "");
  EXPECT_NEAR(fence.LineDepth(6.08, 2.5), 0.08, 1e-9);
  EXPECT_EQ(fence.LineDepth(5.9, 2.5), 0.0);
  EXPECT_EQ(fence.Check(6.08, 2.5), "");
  EXPECT_EQ(fence.Check(6.12, 2.5), "the mower is 0.12 m in an obstacle of the map at (6.12, 2.50), at most 0.10 m");
  EXPECT_NE(fence.Check(4.01, 2.5).find("in an obstacle"), std::string::npos);
  fence.SetLineAllowance(0.15);
  EXPECT_EQ(fence.Check(6.12, 2.5), "");
  // Without an allowance it is an obstacle like the others.
  EXPECT_NE(Geofence({kLawn}, {}, 0.5, {bed}).Check(6.01, 2.5), "");
  const Ring broken = {{6, 2}, {7, std::nan("")}, {7, 3}, {6, 3}};
  EXPECT_NE(Geofence({kLawn}, {}, 0.5, {broken}, 0.1).Problem(), "");
  EXPECT_NE(Geofence({kLawn}, {}, 0.5, {bed}, std::nan("")).Problem(), "");
}

// Tron 1, 03.12.: stopped 0.14 m in a bed, every go on ended at once.
TEST(LineEscape, AStartInAnObstacleOfTheMapGetsOutOfItNeverDeeper) {
  LineEscape escape(0.1, 0.25, 0.02, true);
  EXPECT_NEAR(escape.Step(0.14), 0.16, 1e-9);
  EXPECT_NEAR(escape.Step(0.15), 0.16, 1e-9);
  EXPECT_NEAR(escape.Step(0.12), 0.14, 1e-9);
  // Deeper than it was by more than the noise: the geofence stops it.
  EXPECT_NEAR(escape.Step(0.17), 0.14, 1e-9);
  EXPECT_NEAR(escape.Step(0.08), 0.1, 1e-9);
  // Out once: the tolerance again.
  EXPECT_NEAR(escape.Step(0.13), 0.1, 1e-9);
  // Too deep, or a path that does not begin outside: no such start.
  LineEscape deep(0.1, 0.25, 0.02, true);
  EXPECT_NEAR(deep.Step(0.3), 0.1, 1e-9);
  LineEscape inward(0.1, 0.25, 0.02, false);
  EXPECT_NEAR(inward.Step(0.14), 0.1, 1e-9);
  // Within the tolerance at the start: nothing more.
  LineEscape near(0.1, 0.25, 0.02, true);
  EXPECT_NEAR(near.Step(0.05), 0.1, 1e-9);
  EXPECT_NEAR(near.Step(0.14), 0.1, 1e-9);
}

TEST(Guard, HealthyPasses) {
  const Geofence fence({kLawn}, {kTree}, 0.5);
  EXPECT_EQ(CheckGuard(GuardConfig(), Healthy(), fence).reason, StopReason::kNone);
}

TEST(Guard, EachCheckStops) {
  const Geofence fence({kLawn}, {kTree}, 0.5);
  const GuardConfig config;
  auto expect = [&](GuardInput in, StopReason reason) {
    const auto result = CheckGuard(config, in, fence);
    EXPECT_EQ(result.reason, reason) << result.message;
    EXPECT_FALSE(result.message.empty());
  };
  GuardInput in = Healthy();
  in.safety_measured = false;
  expect(in, StopReason::kNotAllowed);
  in = Healthy();
  in.driver_moves = false;
  expect(in, StopReason::kNotAllowed);
  in = Healthy();
  in.hw_age = 1.5;
  expect(in, StopReason::kEmergency);
  in = Healthy();
  in.emergency = true;
  expect(in, StopReason::kEmergency);
  in = Healthy();
  in.pose_age = 0.6;
  expect(in, StopReason::kPoseLost);
  in = Healthy();
  in.position_accuracy = 0.15;
  expect(in, StopReason::kPositionAccuracy);
  in = Healthy();
  in.position_accuracy = std::nanf("");
  expect(in, StopReason::kPositionAccuracy);
  in = Healthy();
  in.heading_valid = false;
  expect(in, StopReason::kHeading);
  in = Healthy();
  in.pose = {4.5, 2.5, 0};
  expect(in, StopReason::kOutside);
  in = Healthy();
  in.pose = {-1, 3, 0};
  expect(in, StopReason::kOutside);
  in = Healthy();
  in.cross_track = -0.51;
  expect(in, StopReason::kCrossTrack);
}

TEST(Guard, TheMostImportantReasonWins) {
  const Geofence fence({kLawn}, {}, 0.5);
  GuardInput in = Healthy();
  in.emergency = true;
  in.pose_age = 5;
  in.cross_track = 3;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kEmergency);
  in.safety_measured = false;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kNotAllowed);
}

// A path with a limit of its own: off it by more ends the path, wherever beside or past it the mower is.
TEST(Guard, AGoalWithItsOwnLimitStopsFartherOffThePath) {
  const Geofence fence({kLawn}, {}, 0.5);
  GuardInput in = Healthy();
  in.cross_track = 0;
  in.off_path = 0.4;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kNone);
  in.max_off_path = 0.15;
  const auto result = CheckGuard(GuardConfig(), in, fence);
  EXPECT_EQ(result.reason, StopReason::kCrossTrack);
  EXPECT_EQ(result.message, "0.40 m off the path (limit of this path 0.15 m)");
  in.off_path = 0.15;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kNone);
  in.off_path = 0.151;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kCrossTrack);
  // A distance that is no number never passes.
  in.off_path = std::nan("");
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kCrossTrack);
  // The limit of the follower holds besides.
  in.off_path = 0.1;
  in.cross_track = 0.6;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kCrossTrack);
  // What matters more still comes first.
  in.off_path = 0.4;
  in.emergency = true;
  EXPECT_EQ(CheckGuard(GuardConfig(), in, fence).reason, StopReason::kEmergency);
}

// A turn on the spot that slides farther than max_turn_slide from its place ends the path; without the limit and
// outside of a turn nothing does.
TEST(Guard, ATurnThatSlidesTooFarStops) {
  const Geofence fence({kLawn}, {}, 0.5);
  GuardConfig config;
  GuardInput in = Healthy();
  in.turn_slide = 0.4;
  EXPECT_EQ(CheckGuard(config, in, fence).reason, StopReason::kNone);
  config.max_turn_slide = 0.15;
  const auto result = CheckGuard(config, in, fence);
  EXPECT_EQ(result.reason, StopReason::kTurnSlide);
  EXPECT_EQ(result.message, "slid 0.40 m from the place of the turn on the spot (limit 0.15 m)");
  in.turn_slide = 0.15;
  EXPECT_EQ(CheckGuard(config, in, fence).reason, StopReason::kNone);
  // While the follower drives back to the place itself, kTurnSlideAllowance more.
  in.turn_slide_returns = true;
  in.turn_slide = 0.19;
  EXPECT_EQ(CheckGuard(config, in, fence).reason, StopReason::kNone);
  in.turn_slide = 0.21;
  EXPECT_EQ(CheckGuard(config, in, fence).message, "slid 0.21 m from the place of the turn on the spot (limit 0.20 m)");
  in.turn_slide_returns = false;
  in.turn_slide = std::nan("");
  EXPECT_EQ(CheckGuard(config, in, fence).reason, StopReason::kTurnSlide);
  // Outside of the area counts first.
  in.turn_slide = 0.4;
  in.pose = {-1, 3, 0};
  EXPECT_EQ(CheckGuard(config, in, fence).reason, StopReason::kOutside);
}

// The fix counts with its age now: the age it had at the pose plus the time since the pose.
TEST(Guard, TheFixOfATurnCountsWithTheAgeOfThePose) {
  EXPECT_TRUE(TurnFixFresh(0.2, 0.1, 0.5));
  EXPECT_TRUE(TurnFixFresh(0.25, 0.25, 0.5));
  EXPECT_FALSE(TurnFixFresh(0.4, 0.4, 0.5));
  EXPECT_FALSE(TurnFixFresh(0.0, 0.6, 0.5));
  EXPECT_FALSE(TurnFixFresh(0.0, 1e9, 0.5));
  EXPECT_FALSE(TurnFixFresh(std::nan(""), 0.0, 0.5));
  EXPECT_TRUE(TurnFixFresh(999, 1e9, 0));
}

TEST(Gate, APathWithGateMovesOnlyOnAFreshGo) {
  EXPECT_TRUE(GateOpen(false, -1.0, false, 0.5));
  EXPECT_TRUE(GateOpen(true, 0.1, true, 0.5));
  EXPECT_TRUE(GateOpen(true, 0.5, true, 0.5));
  // The logic holds the mower, its gate stopped coming (it hangs), or none came yet.
  EXPECT_FALSE(GateOpen(true, 0.1, false, 0.5));
  EXPECT_FALSE(GateOpen(true, 0.51, true, 0.5));
  EXPECT_FALSE(GateOpen(true, -1.0, true, 0.5));
}

TEST(Gate, APathWhoseLogicIsGoneEnds) {
  EXPECT_FALSE(GateLost(false, -1.0, 100.0, 5.0));
  EXPECT_FALSE(GateLost(true, 4.9, 100.0, 5.0));
  EXPECT_TRUE(GateLost(true, 5.1, 0.0, 5.0));
  EXPECT_FALSE(GateLost(true, -1.0, 4.9, 5.0));
  EXPECT_TRUE(GateLost(true, -1.0, 5.1, 5.0));
}

TEST(Guard, APoseThatIsNoNumberStops) {
  for (int i = 0; i < 3; i++) {
    GuardInput in = Healthy();
    (i == 0 ? in.pose.x : i == 1 ? in.pose.y : in.pose.yaw) = std::nan("");
    EXPECT_EQ(CheckGuard(GuardConfig(), in, Geofence({kLawn}, {}, 0.5)).reason, StopReason::kPoseLost) << i;
  }
}

TEST(Gate, TheDriversTurnLimitKeepsTheCurve) {
  double linear = 0.3, angular = 0.6;
  CapAngular(0.4, &linear, &angular);
  EXPECT_NEAR(angular, 0.4, 1e-12);
  EXPECT_NEAR(linear, 0.2, 1e-12);
  linear = 0.0;
  angular = -0.7;
  CapAngular(0.5, &linear, &angular);
  EXPECT_NEAR(angular, -0.5, 1e-12);
  EXPECT_EQ(linear, 0.0);
}

TEST(Gate, SlowKeepsTheCurve) {
  double linear = 0.55, angular = 0.2;
  CapLinear(0.3, &linear, &angular);
  EXPECT_NEAR(linear, 0.3, 1e-12);
  EXPECT_NEAR(angular, 0.2 * 0.3 / 0.55, 1e-12);
  linear = -0.4;
  angular = -0.1;
  CapLinear(0.3, &linear, &angular);
  EXPECT_NEAR(linear, -0.3, 1e-12);
  EXPECT_NEAR(angular, -0.075, 1e-12);
  // Slower already, or turning on the spot: as it is.
  linear = 0.2;
  angular = 0.5;
  CapLinear(0.3, &linear, &angular);
  EXPECT_EQ(linear, 0.2);
  EXPECT_EQ(angular, 0.5);
  linear = 0.0;
  CapLinear(0.3, &linear, &angular);
  EXPECT_EQ(angular, 0.5);
}

namespace {

// The box of the Tron in base_link: 0.6 m ahead, 0.12 m behind, 0.235 m to each side.
const Ring kBody = {{0.6, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {0.6, -0.235}};

}  // namespace

TEST(TurnRoom, TheSweptBodyStaysInTheLawnOrTheTurnIsRefused) {
  const Geofence fence({kLawn}, {}, 0.5);
  // In the open: any turn.
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 3, 0}, M_PI), "");
  // 0.3 m beside the edge on its left: to the left the front corner (0.644 m) gets 0.34 m over it, to the right the
  // body stays in.
  const std::string left = BodyRoom(fence, kBody, 0.05).Check({5, 5.7, 0}, M_PI / 2);
  EXPECT_NE(left.find("0.34 m further out of the allowed areas"), std::string::npos) << left;
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.7, 0}, -M_PI / 2), "");
  // Start and end in the lawn, the nose over the edge half way: 0.34 m, more than the side reaches over it along the
  // edge. 0.5 m from the edge it is 0.14 m, within that band.
  EXPECT_NE(BodyRoom(fence, kBody, 0.05).Check({5, 5.7, 0}, M_PI), "");
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.7, 0}, -M_PI), "");
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.5, 0}, M_PI), "");
}

TEST(TurnRoom, ABodyOverTheEdgeAlreadyMayTurnAsLongAsItGetsNoFurtherOut) {
  const Geofence fence({kLawn}, {}, 0.5);
  // Its side 0.135 m over the edge, as the planner lets it mow along there.
  // 3 degrees towards it add 0.03 m at the front corner.
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.9, 0}, 3.0 * M_PI / 180.0), "");
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.9, 0}, -M_PI / 2), "");
  // Towards the edge the nose gets 0.54 m over it, from within the band of the edge.
  const std::string left = BodyRoom(fence, kBody, 0.05).Check({5, 5.9, 0}, M_PI / 2);
  EXPECT_NE(left.find("0.54 m further out of the allowed areas"), std::string::npos) << left;
}

TEST(TurnRoom, TheToleranceCountsForTheCornerOfTheBody) {
  const Geofence fence({kLawn}, {}, 0.5);
  // The front corner reaches 0.644 m: 0.26 m over the edge, 0.025 m beyond what the side reaches over it.
  EXPECT_EQ(BodyRoom(fence, kBody, 0.05).Check({5, 5.616, 0}, M_PI / 2), "");
  EXPECT_NE(BodyRoom(fence, kBody, 0.01).Check({5, 5.616, 0}, M_PI / 2), "");
}

TEST(TurnRoom, NeighbouringAreasAreOneRoom) {
  const Ring west = {{0, 0}, {5, 0}, {5, 6}, {0, 6}};
  const Ring east = {{5, 0}, {10, 0}, {10, 6}, {5, 6}};
  EXPECT_EQ(BodyRoom(Geofence({west, east}, {}, 0.5), kBody, 0.05).Check({5, 3, 0}, 2 * M_PI - 0.1), "");
}

TEST(TurnRoom, ObstaclesLargeAndSmall) {
  const Ring stone_ahead = {{2.25, 1.98}, {2.29, 1.98}, {2.29, 2.02}, {2.25, 2.02}};
  const Ring stone_left = {{1.98, 2.48}, {2.02, 2.48}, {2.02, 2.52}, {1.98, 2.52}};
  // 0.5 m to the left, smaller than the body: no point of its edge reaches it, the nose sweeps over it turning left,
  // not turning right.
  const Geofence left({kLawn}, {stone_left}, 0.5);
  const std::string over = BodyRoom(left, kBody, 0.05).Check({2, 2, 0}, M_PI / 2);
  EXPECT_NE(over.find("further into an obstacle"), std::string::npos) << over;
  EXPECT_EQ(BodyRoom(left, kBody, 0.05).Check({2, 2, 0}, -M_PI / 2), "");
  // Under the body already: the turn takes it no deeper.
  EXPECT_EQ(BodyRoom(Geofence({kLawn}, {stone_ahead}, 0.5), kBody, 0.05).Check({2, 2, 0}, 0.5), "");
  // Beside a large obstacle the right side 0.265 m from it: turning right brings the nose 0.14 m into it.
  const Geofence tree({kLawn}, {kTree}, 0.5);
  const std::string nose = BodyRoom(tree, kBody, 0.05).Check({3.5, 2.5, M_PI / 2}, -M_PI / 2);
  EXPECT_NE(nose.find("0.14 m further into an obstacle"), std::string::npos) << nose;
  EXPECT_EQ(BodyRoom(tree, kBody, 0.05).Check({3.2, 2.5, 0}, M_PI), "");
}

TEST(TurnRoom, ABodyInAnObstacleAlreadyMayTurnAsLongAsItGetsNoDeeper) {
  // Lines are the centre of the mower: the planner leaves the nose 0.2 m in the tree ahead (Tron 04.12., a turn
  // that slid there was refused on its way out).
  const Geofence tree({kLawn}, {kTree}, 0.5);
  EXPECT_EQ(BodyRoom(tree, kBody, 0.05).Check({3.6, 2.5, 0}, -M_PI / 2), "");
  EXPECT_EQ(BodyRoom(tree, kBody, 0.05).Check({3.6, 2.5, 0}, M_PI / 2), "");
  // Its corner sweeps 0.04 m deeper: within the tolerance, not with less.
  EXPECT_EQ(BodyRoom(tree, kBody, 0.05).Check({3.6, 2.5, 0}, 0.4), "");
  EXPECT_NE(BodyRoom(tree, kBody, 0.02).Check({3.6, 2.5, 0}, 0.4), "");
}

namespace {

// The cases of the planner c4655a4 (space._body_space, logs of 05.12.): the Tron's outline, obstacles of the map whose
// line is the mower's middle, in a lawn far round them. Its margins (0.01 m, 0.01 m more turning) are not the
// follower's; the follower's tolerance is the noise of the pose.
const Ring kTron = {{0.605, 0.15}, {0.54, 0.235}, {-0.12, 0.235}, {-0.12, -0.235}, {0.54, -0.235}, {0.605, -0.15}};
const Ring kField = {{-10, -10}, {50, -10}, {50, 30}, {-10, 30}};
const Ring kBed = {{23, 3}, {27, 3}, {27, 5}, {23, 5}};
const Ring kInnerCorner = {{30, 3}, {35, 3}, {35, 4}, {31, 4}, {31, 8}, {30, 8}};
const Ring kNarrow = {{23, 10}, {23.3, 10}, {23.3, 12}, {23, 12}};
// The way home of Tron 1, 05.12. 21:51: the obstacle beside the place it stood.
const Ring kHome = {
    {0.8181, 14.7364}, {0.7751, 14.6432}, {0.7255, 14.5548}, {0.676, 14.4662},  {0.6413, 14.3713}, {0.6261, 14.2698},
    {0.6198, 14.1694}, {0.6526, 14.0729}, {0.7093, 13.9894}, {0.772, 13.9115},  {0.8478, 13.8414}, {0.9271, 13.7803},
    {1.0088, 13.7222}, {1.1063, 13.6985}, {1.2022, 13.6663}, {1.3001, 13.6322}, {1.3923, 13.5891}, {1.4885, 13.5491},
    {1.5839, 13.5124}, {1.6815, 13.478},  {1.7783, 13.4522}, {1.8799, 13.46},   {1.9708, 13.5024}, {2.0478, 13.5667},
    {2.1174, 13.6388}, {2.1543, 13.7329}, {2.1943, 13.8256}, {2.234, 13.9197},  {2.2756, 14.0127}, {2.3177, 14.1086},
    {2.3489, 14.2043}, {2.3839, 14.3003}, {2.4209, 14.3971}, {2.4526, 14.4932}, {2.4917, 14.5866}, {2.5212, 14.6835},
    {2.459, 14.7649},  {2.3891, 14.8381}, {2.3043, 14.8922}, {2.221, 14.948},   {2.1315, 14.997},  {2.0435, 15.0473},
    {1.9534, 15.0978}, {1.8619, 15.1455}, {1.768, 15.187},   {1.6779, 15.2332}, {1.579, 15.2684},  {1.4791, 15.2869},
    {1.3787, 15.3183}, {1.2746, 15.3358}, {1.1791, 15.2989}, {1.1045, 15.229},  {1.0309, 15.134},  {0.9944, 15.0388},
    {0.9505, 14.946},  {0.9129, 14.85}};

BodyRoom RoomOf(const Ring& line) {
  return BodyRoom(Geofence({kField}, {}, 0.5, {line}, 0.1), kTron, 0.05);
}

}  // namespace

TEST(BodyRoom, AlongAStraightLineTheBodyReachesOverItByHalfItsWidth) {
  const BodyRoom room = RoomOf(kBed);
  for (double middle : {2.7, 2.85, 2.9, 3.0}) EXPECT_EQ(room.BeyondBand({25, middle, 0}), 0.0) << middle;
  // The middle 0.1 m over the line: the side 0.335 m in, 0.05 m beyond the band and the tolerance.
  EXPECT_GT(room.BeyondBand({25, 3.1, 0}), 0.28);
  // Facing it, the nose over the line: the front swept along the line in either way.
  for (double middle : {2.2, 2.3, 2.38, 2.45}) EXPECT_EQ(room.BeyondBand({25, middle, M_PI / 2}), 0.0) << middle;
}

TEST(BodyRoom, AtCornersTheBodyTurnsFromOneEdgeToTheNext) {
  const BodyRoom outer = RoomOf(kBed);
  EXPECT_EQ(outer.BeyondBand({22.7, 2.7, M_PI / 4}), 0.0);
  EXPECT_EQ(outer.BeyondBand({22.9, 2.9, 0}), 0.0);
  EXPECT_EQ(outer.BeyondBand({22.75, 2.75, M_PI / 4}), 0.0);
  EXPECT_EQ(outer.BeyondBand({23, 2.8, 0}), 0.0);
  EXPECT_EQ(outer.BeyondBand({22.8, 3, M_PI / 2}), 0.0);
  const BodyRoom inner = RoomOf(kInnerCorner);
  for (double at : {31.3, 31.2, 31.1}) EXPECT_EQ(inner.BeyondBand({at, at - 27, M_PI / 4}), 0.0) << at;
  EXPECT_EQ(inner.BeyondBand({31.25, 4.25, 0}), 0.0);
  EXPECT_EQ(inner.BeyondBand({31.25, 4.25, M_PI / 2}), 0.0);
}

TEST(BodyRoom, AnObstacleOfTheMapNarrowerThanTheBandIsAnEdgeItself) {
  const BodyRoom room = RoomOf(kNarrow);
  EXPECT_EQ(room.BeyondBand({22.7, 11, M_PI / 2}), 0.0);
  EXPECT_EQ(room.BeyondBand({22.75, 11, M_PI / 2}), 0.0);
  EXPECT_EQ(room.BeyondBand({22.76, 11, M_PI / 2}), 0.0);
  // The side 0.035 m over its line, which is its edge.
  EXPECT_NEAR(room.BeyondBand({22.8, 11, M_PI / 2}), 0.035, 0.002);
  // 0.4 m beside it: turning towards it the nose gets into it, away from it not.
  EXPECT_NE(room.Check({22.6, 11, M_PI / 2}, -M_PI / 2), "");
  EXPECT_EQ(room.Check({22.6, 11, M_PI / 2}, M_PI / 2), "");
}

TEST(BodyRoom, TurnsBesideALineOfTheMap) {
  const BodyRoom room = RoomOf(kBed);
  // 0.3 m before the line: turning towards it the front corner sweeps beyond the band, away from it not.
  const std::string towards = room.Check({25, 2.7, 0}, M_PI / 2);
  EXPECT_NE(towards.find("beyond the band of an obstacle of the map"), std::string::npos) << towards;
  EXPECT_EQ(room.Check({25, 2.7, 0}, -M_PI / 2), "");
  EXPECT_EQ(room.Check({25, 2.4, 0}, M_PI), "");
  EXPECT_EQ(room.Check({25, 2.3, 0}, M_PI), "");
  EXPECT_EQ(room.Check({25, 2.9, 0}, -M_PI / 6), "");
  EXPECT_NE(room.Check({25, 2.9, 0}, M_PI / 6), "");
  EXPECT_EQ(room.Check({22.5, 2.5, M_PI / 4}, M_PI), "");
  EXPECT_EQ(room.Check({22.3, 2.3, M_PI / 4}, M_PI), "");
}

TEST(BodyRoom, TheWayHomeOfTron1TurnsWhereThePlannerTurnedIt) {
  // 05.12. 21:51: the turn by 103 degrees reaches 0.075 m into the obstacle, within its band; the raw polygon refused
  // it (OUTSIDE) on every way out.
  const BodyRoom room = RoomOf(kHome);
  EXPECT_EQ(room.BeyondBand({2.7491, 14.8378, 0.841243}), 0.0);
  EXPECT_EQ(room.Check({2.7491, 14.8378, 0.841243}, 1.797689), "");
  EXPECT_EQ(room.BeyondBand({2.7491, 14.8378, 2.638932}), 0.0);
}

TEST(BodyRoom, BeyondTheBandAlreadyATurnMayTakeItNoDeeper) {
  const BodyRoom room = RoomOf(kBed);
  // The middle 0.3 m over the line, the body beyond the band: turning the nose out of it adds 0.03 m at the rear
  // corner, turning it in sweeps the nose 0.4 m deeper.
  EXPECT_GT(room.BeyondBand({25, 3.3, 0}), 0.28);
  EXPECT_EQ(room.Check({25, 3.3, 0}, -M_PI / 2), "");
  EXPECT_NE(room.Check({25, 3.3, 0}, M_PI / 2), "");
}

TEST(TurnRoom, PastAnEdgeOfTheAreasTheBodyTurnsWithinTheBandOfThatEdge) {
  // The edge of an area is a line of the mower's middle like an obstacle of the map (Tron 1, 07.12.: the turn the
  // way home ends with 0.24 m from the edge, and one at the start of a path 0.48 m from it, were refused for 0.07
  // and 0.12 m over the edge, where the planner had planned them).
  const Geofence fence({kLawn}, {}, 0.5);
  const BodyRoom room(fence, kTron, 0.05);
  // 0.48 m from the top edge: the front corner (0.65 m) sweeps 0.17 m over it, the side goes 0.235 m over it.
  EXPECT_EQ(room.Check({5, 5.52, 0}, 129.0 * M_PI / 180.0), "");
  EXPECT_EQ(room.Check({5, 5.52, M_PI}, -129.0 * M_PI / 180.0), "");
  // 0.24 m from it facing along it: round over the lawn, and round over the edge, where the nose gets 0.37 m over it.
  EXPECT_EQ(room.Check({5, 5.76, 0}, -175.0 * M_PI / 180.0), "");
  const std::string over = room.Check({5, 5.76, 0}, 175.0 * M_PI / 180.0);
  EXPECT_NE(over.find("further out of the allowed areas"), std::string::npos) << over;
  // At a corner of the lawn the band is the body turning there from one edge to the next, not round the outside of
  // the corner.
  EXPECT_EQ(room.Check({9.95, 5.95, M_PI / 2}, M_PI / 2), "");
  EXPECT_NE(room.Check({9.9, 5.9, 0}, M_PI / 2), "");
}

namespace {

using mowbite_follower::AlongWay;
using mowbite_follower::EscapeWay;
using mowbite_follower::kEscapeStep;
using mowbite_follower::NormalizeAngle;

// Whether base_link keeps to the lawn and out of the obstacles at every 0.01 m from at along way.
bool BaseStaysIn(const Geofence& fence, const mowbite_follower::Pose2& at, const EscapeWay& way) {
  Geofence areas = fence;
  areas.SetLineAllowance(1e9);
  for (int i = 0; i <= 100; i++) {
    const mowbite_follower::Pose2 p = AlongWay(at, {way.metres * i / 100, way.curve});
    if (!areas.Check(p.x, p.y).empty()) return false;
  }
  return true;
}

// The turn of delta at at, still to go at the end of way: onto the heading it was to reach.
std::string TurnAtEnd(const BodyRoom& room, const mowbite_follower::Pose2& at, double delta, const EscapeWay& way) {
  const mowbite_follower::Pose2 p = AlongWay(at, way);
  return room.Check(p, way.curve == 0 ? delta : NormalizeAngle(delta - (p.yaw - at.yaw)));
}

}  // namespace

TEST(Escape, AlongAWayStraightOrOnAnArc) {
  const mowbite_follower::Pose2 at{1, 2, M_PI / 2};
  const mowbite_follower::Pose2 back = AlongWay(at, {-0.3, 0});
  EXPECT_NEAR(back.x, 1, 1e-9);
  EXPECT_NEAR(back.y, 1.7, 1e-9);
  EXPECT_NEAR(back.yaw, M_PI / 2, 1e-9);
  // A quarter of a circle of 0.5 m to the left: from facing north to facing west, 0.5 m left and ahead.
  const mowbite_follower::Pose2 left = AlongWay(at, {M_PI / 4, 2});
  EXPECT_NEAR(left.x, 0.5, 1e-9);
  EXPECT_NEAR(left.y, 2.5, 1e-9);
  EXPECT_NEAR(left.yaw, M_PI, 1e-9);
  const mowbite_follower::Pose2 right = AlongWay(at, {M_PI / 4, -2});
  EXPECT_NEAR(right.x, 1.5, 1e-9);
  EXPECT_NEAR(right.y, 2.5, 1e-9);
  EXPECT_NEAR(right.yaw, 0, 1e-9);
}

TEST(Escape, AheadToWhereTheTurnGoesAwayFromTheEdge) {
  const Geofence fence({kLawn}, {}, 0.5);
  const BodyRoom room(fence, kBody, 0.05);
  // Backed up to the top edge, facing south: turning round swings the nose 0.49 m out of the lawn, 0.21 m beyond the
  // band of the edge. Straight ahead is the shortest way to where it stays within it, back goes nearer.
  const mowbite_follower::Pose2 at{5, 5.85, -M_PI / 2};
  ASSERT_NE(room.Check(at, M_PI), "");
  const std::vector<EscapeWay> ways = room.Escapes(at, M_PI, 0.5);
  ASSERT_FALSE(ways.empty());
  EXPECT_NEAR(ways[0].metres, 0.25, 1e-9);
  EXPECT_EQ(ways[0].curve, 0.0);
  for (const EscapeWay& way : ways) {
    EXPECT_GT(way.metres, 0.0);
    EXPECT_EQ(TurnAtEnd(room, at, M_PI, way), "");
    EXPECT_TRUE(BaseStaysIn(fence, at, way));
  }
  // Not within 0.2 m.
  EXPECT_TRUE(room.Escapes(at, M_PI, 0.2).empty());
}

TEST(Escape, BehindWhenAheadOnlyGoesDeeper) {
  // An obstacle beside the nose: turning left sweeps it in, ahead stays in it.
  const Ring box{{5.0, 3.1}, {6.0, 3.1}, {6.0, 4.0}, {5.0, 4.0}};
  const Geofence fence({kLawn}, {box}, 0.5);
  const BodyRoom room(fence, kBody, 0.05);
  const mowbite_follower::Pose2 at{5.0, 3.0, 0};
  ASSERT_NE(room.Check(at, M_PI / 2), "");
  const std::vector<EscapeWay> ways = room.Escapes(at, M_PI / 2, 0.5);
  ASSERT_FALSE(ways.empty());
  const auto back = std::find_if(ways.begin(), ways.end(), [](const EscapeWay& w) { return w.metres < 0; });
  ASSERT_NE(back, ways.end());
  EXPECT_EQ(back->curve, 0.0);
  EXPECT_GE(back->metres, -0.5);
  EXPECT_EQ(TurnAtEnd(room, at, M_PI / 2, *back), "");
  EXPECT_NE(TurnAtEnd(room, at, M_PI / 2, {back->metres + kEscapeStep, 0}), "");
  EXPECT_EQ(std::count_if(ways.begin(), ways.end(), [](const EscapeWay& w) { return w.metres > 0 && w.curve == 0; }),
            0);
  for (size_t i = 0; i < ways.size(); i++) {
    EXPECT_TRUE(BaseStaysIn(fence, at, ways[i]));
    EXPECT_EQ(TurnAtEnd(room, at, M_PI / 2, ways[i]), "");
    if (i > 0) {
      EXPECT_LE(std::abs(ways[i - 1].metres), std::abs(ways[i].metres));
    }
  }
}

TEST(Escape, AnArcAwayFromAnEdgeWhereStraightStaysAlongIt) {
  const Geofence fence({kLawn}, {}, 0.5);
  const BodyRoom room(fence, kBody, 0.05);
  // Along the top edge facing east: turning towards it swings the nose out beyond the band of the edge, straight on
  // it stays as near, the arc to the left goes nearer, the one to the right gets away from it.
  const mowbite_follower::Pose2 at{5, 5.75, 0};
  ASSERT_NE(room.Check(at, M_PI / 2), "");
  const std::vector<EscapeWay> ways = room.Escapes(at, M_PI / 2, 0.5);
  ASSERT_EQ(ways.size(), 1u);
  EXPECT_LT(ways[0].curve, 0.0);
  EXPECT_GT(ways[0].metres, 0.0);
  EXPECT_LE(ways[0].metres, 0.5);
  EXPECT_EQ(TurnAtEnd(room, at, M_PI / 2, ways[0]), "");
  EXPECT_NE(TurnAtEnd(room, at, M_PI / 2, {ways[0].metres - kEscapeStep, ways[0].curve}), "");
  EXPECT_TRUE(BaseStaysIn(fence, at, ways[0]));
}

TEST(Escape, NoneAlongAnEdgeAndNeverOutOfTheLawn) {
  const Geofence fence({kLawn}, {}, 0.5);
  const BodyRoom room(fence, kBody, 0.05);
  // Along the top edge, nearer: no way gets far enough from it within 0.5 m.
  ASSERT_NE(room.Check({5, 5.9, 0}, M_PI / 2), "");
  EXPECT_TRUE(room.Escapes({5, 5.9, 0}, M_PI / 2, 0.5).empty());
  // Facing out at the top edge with an obstacle beside: ahead would take base_link out of the lawn.
  const Ring box{{4.0, 5.0}, {4.9, 5.0}, {4.9, 5.6}, {4.0, 5.6}};
  const Geofence boxed({kLawn}, {box}, 0.0);
  const BodyRoom tight(boxed, kBody, 0.05);
  const mowbite_follower::Pose2 at{5.1, 5.9, M_PI / 2};
  for (const EscapeWay& way : tight.Escapes(at, M_PI / 2, 0.5)) {
    EXPECT_FALSE(way.metres > 0 && way.curve == 0);
    EXPECT_TRUE(BaseStaysIn(boxed, at, way));
  }
}

namespace {

using mowbite_follower::kStartDepth;
using mowbite_follower::kStartMargin;

// The room a way may start in, round an obstacle of the map in the field.
BodyRoom StartRoomOf(const Ring& line, std::vector<Ring> hard = {}) {
  return BodyRoom(Geofence({kField}, std::move(hard), 0.5, {line}, 0.1), kTron, kStartDepth - kStartMargin);
}

bool EndsInRoom(const BodyRoom& room, const mowbite_follower::Pose2& at, const EscapeWay& way) {
  return room.InRoom(AlongWay(at, way));
}

}  // namespace

TEST(StartRoom, TheBodyIsInRoomWithinTheBandsOfTheObstaclesOfTheMap) {
  const BodyRoom room = StartRoomOf(kBed);
  EXPECT_TRUE(room.InRoom({25, 1, 0}));
  // Along the line, the middle on it: the side 0.235 m in, as it was recorded. 0.09 m over it (Tron 1, 05.12.): not.
  EXPECT_TRUE(room.InRoom({25, 3.0, 0}));
  EXPECT_FALSE(room.InRoom({25, 3.09, 0}));
  // Facing it: the nose as deep as the side goes along it, 0.12 m deeper not.
  EXPECT_TRUE(room.InRoom({25, 2.6, M_PI / 2}));
  EXPECT_FALSE(room.InRoom({25, 2.75, M_PI / 2}));
  // One narrower than the band is an edge itself: the side 0.015 m over its line, and 0.085 m.
  const BodyRoom narrow = StartRoomOf(kNarrow);
  EXPECT_TRUE(narrow.InRoom({22.78, 11, M_PI / 2}));
  EXPECT_FALSE(narrow.InRoom({22.85, 11, M_PI / 2}));
}

TEST(StartRoom, PastAnEdgeOfTheAreasTheBodyIsInRoomWithinTheBandOfThatEdge) {
  const BodyRoom room(Geofence({kLawn}, {}, 0.5), kTron, kStartDepth - kStartMargin);
  EXPECT_TRUE(room.InRoom({5, 3, 1}));
  // Along the top edge the side reaches over it, also with the middle on it.
  EXPECT_TRUE(room.InRoom({5, 5.95, 0}));
  EXPECT_TRUE(room.InRoom({5, 6.0, M_PI}));
  // Facing it: the nose 0.225 m over it as the side goes, 0.305 m not.
  EXPECT_TRUE(room.InRoom({5, 5.62, M_PI / 2}));
  EXPECT_FALSE(room.InRoom({5, 5.7, M_PI / 2}));
  // The edge between two areas is none.
  const Ring west = {{0, 0}, {5, 0}, {5, 6}, {0, 6}};
  const Ring east = {{5, 0}, {10, 0}, {10, 6}, {5, 6}};
  const BodyRoom both(Geofence({west, east}, {}, 0.5), kTron, kStartDepth - kStartMargin);
  EXPECT_TRUE(both.InRoom({4.7, 3, 0}));
  EXPECT_TRUE(both.InRoom({5.2, 3, M_PI}));
}

TEST(WaysIn, BackOutOfAnObstacleOfTheMapFacedHeadOn) {
  const Geofence fence({kField}, {}, 0.5, {kBed}, 0.1);
  const BodyRoom room = StartRoomOf(kBed);
  // The nose 0.12 m beyond the band: ahead and both arcs take it deeper.
  const mowbite_follower::Pose2 at{25, 2.75, M_PI / 2};
  const std::vector<EscapeWay> ways = room.WaysIn(at, 0.5);
  ASSERT_EQ(ways.size(), 1u);
  EXPECT_EQ(ways[0].curve, 0.0);
  EXPECT_LE(ways[0].metres, -0.1);
  EXPECT_GE(ways[0].metres, -0.2);
  EXPECT_TRUE(EndsInRoom(room, at, ways[0]));
  EXPECT_FALSE(EndsInRoom(room, at, {ways[0].metres + kEscapeStep, 0}));
  EXPECT_TRUE(BaseStaysIn(fence, at, ways[0]));
  // Not within one step.
  EXPECT_TRUE(room.WaysIn(at, 0.05).empty());
}

TEST(WaysIn, OnAnArcThatTurnsTheCornerOutShortestFirst) {
  const Geofence fence({kField}, {}, 0.5, {kBed}, 0.1);
  const BodyRoom room = StartRoomOf(kBed);
  // Before the line at 17 degrees towards it, the front left corner 0.1 m beyond the band: the arc to the right turns
  // it out within 0.15 m, straight back takes 0.25 m, ahead and the arc to the left go deeper.
  const mowbite_follower::Pose2 at{25, 2.95, 0.3};
  ASSERT_FALSE(room.InRoom(at));
  const std::vector<EscapeWay> ways = room.WaysIn(at, 0.5);
  ASSERT_EQ(ways.size(), 2u);
  EXPECT_LT(ways[0].curve, 0.0);
  EXPECT_GT(ways[0].metres, 0.0);
  EXPECT_LE(ways[0].metres, 0.2);
  EXPECT_EQ(ways[1].curve, 0.0);
  EXPECT_LT(ways[1].metres, -ways[0].metres);
  for (const EscapeWay& way : ways) {
    EXPECT_TRUE(EndsInRoom(room, at, way));
    EXPECT_FALSE(EndsInRoom(room, at, {way.metres - std::copysign(kEscapeStep, way.metres), way.curve}));
    EXPECT_TRUE(BaseStaysIn(fence, at, way));
  }
}

TEST(WaysIn, BackFromAnEdgeOfTheAreasTheNoseIsPast) {
  const Geofence fence({kLawn}, {}, 0.5);
  const BodyRoom room(fence, kTron, kStartDepth - kStartMargin);
  // Facing the top edge, the nose 0.07 m beyond its band: nothing ahead gets it back.
  const mowbite_follower::Pose2 at{5, 5.7, M_PI / 2};
  const std::vector<EscapeWay> ways = room.WaysIn(at, 0.5);
  ASSERT_EQ(ways.size(), 1u);
  EXPECT_EQ(ways[0].curve, 0.0);
  EXPECT_LT(ways[0].metres, 0.0);
  EXPECT_GE(ways[0].metres, -0.15);
  EXPECT_TRUE(EndsInRoom(room, at, ways[0]));
  EXPECT_TRUE(BaseStaysIn(fence, at, ways[0]));
}

TEST(WaysIn, NoneForABodyInRoomAndNoneIntoWhatBaseLinkKeepsOutOf) {
  const BodyRoom room = StartRoomOf(kBed);
  EXPECT_TRUE(room.WaysIn({25, 2.6, M_PI / 2}, 0.5).empty());
  // The way back of the mower head on ends in a hard obstacle (the station, an object) right behind it: the body
  // would get into it at the first step.
  const Ring behind = {{24.5, 2.3}, {25.5, 2.3}, {25.5, 2.6}, {24.5, 2.6}};
  const BodyRoom barred = StartRoomOf(kBed, {behind});
  ASSERT_FALSE(barred.InRoom({25, 2.75, M_PI / 2}));
  EXPECT_TRUE(barred.WaysIn({25, 2.75, M_PI / 2}, 0.5).empty());
}

namespace {

using mowbite_follower::HardEdgeWatch;

Geofence HardFence(std::vector<Ring> allowed, std::vector<bool> edges, std::vector<Ring> hard = {},
                   std::vector<Ring> lines = {}) {
  Geofence fence(std::move(allowed), {}, 0.5, std::move(lines), 0.1);
  fence.SetHard(std::move(hard), std::move(edges));
  return fence;
}

}  // namespace

TEST(HardEdge, BaseLinkNeverInAHardObstacleAndNoMoreEdgesThanAreas) {
  Geofence fence = HardFence({kLawn}, {true}, {kTree});
  EXPECT_EQ(fence.Problem(), "");
  EXPECT_NE(fence.Check(4.5, 2.5).find("in an obstacle"), std::string::npos);
  EXPECT_EQ(fence.Check(3.5, 2.5), "");
  EXPECT_NE(HardFence({kLawn}, {true, false}).Problem(), "");
  EXPECT_NE(HardFence({kLawn}, {}, {{{1, 1}, {2, 1}}}).Problem(), "");
}

TEST(HardEdge, TheBodyOverAHardEdgeOfAnAreaAndOnlyThere) {
  const BodyRoom hard(HardFence({kLawn}, {true}), kTron, 0.05);
  const BodyRoom centre(HardFence({kLawn}, {false}), kTron, 0.05);
  EXPECT_EQ(hard.HardDepth({5, 3, 1}), 0.0);
  // Along the top edge the side 0.135 m over it, the nose 0.155 m facing it.
  EXPECT_NEAR(hard.HardDepth({5, 5.9, 0}), 0.135, 1e-9);
  EXPECT_NEAR(hard.HardDepth({5, 5.55, M_PI / 2}), 0.155, 1e-9);
  EXPECT_EQ(centre.HardDepth({5, 5.9, 0}), 0.0);
  // Over the edge of a neighbour whose edge is the line of the mower's middle: nothing, between them nothing either.
  const Ring west = {{0, 0}, {5, 0}, {5, 6}, {0, 6}};
  const Ring east = {{5, 0}, {10, 0}, {10, 6}, {5, 6}};
  const BodyRoom both(HardFence({west, east}, {true}), kTron, 0.05);
  EXPECT_EQ(both.HardDepth({8, 5.9, 0}), 0.0);
  EXPECT_EQ(both.HardDepth({4.8, 3, 0}), 0.0);
  EXPECT_NEAR(both.HardDepth({2, 5.9, 0}), 0.135, 1e-9);
  // An area beyond the list of hard edges (a corridor) has none.
  EXPECT_EQ(both.HardDepth({9.5, 3, 0}), 0.0);
}

// Between two areas the next edge is never farther than half the strip: how far over it the body is counts.
TEST(HardEdge, AStripBetweenTwoAreasCountsAsAWhole) {
  for (const double width : {0.05, 0.12, 0.15, 0.3}) {
    const Ring south = {{0, 0}, {10, 0}, {10, 6}, {0, 6}};
    const Ring north = {{0, 6 + width}, {10, 6 + width}, {10, 12}, {0, 12}};
    const BodyRoom room(HardFence({south, north}, {true, true}), kTron, 0.05);
    const BodyRoom soft(HardFence({south, north}, {false, true}), kTron, 0.05);
    EXPECT_EQ(room.HardDepth({5, 5.3, M_PI / 2}), 0.0) << width;
    // Facing it: the nose 0.03 m over the edge, then beyond the strip, there also with the body turned.
    EXPECT_NEAR(room.HardDepth({5, 5.425, M_PI / 2}), 0.03, 1e-9) << width;
    EXPECT_NEAR(room.HardDepth({5, 5.8, M_PI / 2}), width, 1e-9) << width;
    EXPECT_NEAR(room.HardDepth({5, 5.8, M_PI / 3}), width, 1e-9) << width;
    EXPECT_LE(soft.HardDepth({5, 5.8, M_PI / 2}), width / 2 + 1e-9) << width;
    // Across it by mistake: at the tolerance of 0.1 m it stops, over a narrower strip it goes on.
    HardEdgeWatch watch(0.1);
    double stopped_at = 0;
    for (int n = 0; n < 400 && stopped_at == 0; n++) {
      const double nose = 5.8 + n * 0.02 * 0.3;
      if (watch.Step(room.HardDepth({5, nose - 0.605, M_PI / 2}), 0.0, n * 0.02)) stopped_at = nose;
    }
    if (width < 0.1) {
      EXPECT_EQ(stopped_at, 0) << width;
    } else {
      EXPECT_GT(stopped_at, 6.1) << width;
      EXPECT_LT(stopped_at, 6.3) << width;
    }
    // A path planned across it goes on.
    HardEdgeWatch planned(0.1);
    for (int n = 0; n < 400; n++) {
      const double depth = room.HardDepth({5, 5.2 + n * 0.02 * 0.3, M_PI / 2});
      EXPECT_FALSE(planned.Step(depth, depth, n * 0.02)) << width;
    }
  }
  // Through a neighbour and beyond its far edge: from that one, not from the area base_link is in.
  const Ring lawn = {{0, 0}, {10, 0}, {10, 6}, {0, 6}};
  const Ring path = {{0, 6}, {10, 6}, {10, 6.4}, {0, 6.4}};
  const BodyRoom beyond(HardFence({lawn, path}, {true, true}), kTron, 0.05);
  EXPECT_NEAR(beyond.HardDepth({5, 5.835, M_PI / 2}), 0.04, 1e-9);
}

TEST(HardEdge, TheBodyInAHardObstacleNotInALine) {
  const BodyRoom hard(HardFence({kField}, {}, {kBed}), kTron, 0.05);
  const BodyRoom line(HardFence({kField}, {}, {}, {kBed}), kTron, 0.05);
  // Facing the bed 0.1 m before it, then the nose 0.105 m in it.
  EXPECT_EQ(hard.HardDepth({25, 2.3, M_PI / 2}), 0.0);
  EXPECT_NEAR(hard.HardDepth({25, 2.5, M_PI / 2}), 0.105, 1e-9);
  EXPECT_EQ(line.HardDepth({25, 2.5, M_PI / 2}), 0.0);
  // One within the body: the least way off it, to the side.
  const Ring stone = {{25.2, 0.95}, {25.3, 0.95}, {25.3, 1.05}, {25.2, 1.05}};
  const BodyRoom over(HardFence({kField}, {}, {stone}), kTron, 0.05);
  EXPECT_NEAR(over.HardDepth({25, 1, 0}), 0.285, 1e-9);
}

// A wall or fence narrower than twice the tolerance: how far the body is through counts, not how deep in it.
TEST(HardEdge, TheBodyThroughANarrowHardObstacle) {
  for (const double width : {0.0, 0.05, 0.1, 0.15, 0.2}) {
    const Ring wall = {{22, 2}, {28, 2}, {28, 2 + width}, {22, 2 + width}};
    const BodyRoom room(HardFence({kField}, {}, {wall}), kTron, 0.05);
    // Facing it: the nose before it, 0.05 m and 0.3 m beyond its near edge.
    EXPECT_EQ(room.HardDepth({25, 1.3, M_PI / 2}), 0.0) << width;
    EXPECT_NEAR(room.HardDepth({25, 1.445, M_PI / 2}), 0.05, 1e-9) << width;
    EXPECT_NEAR(room.HardDepth({25, 1.695, M_PI / 2}), 0.3, 1e-9) << width;
    // Beside it: the side 0.12 m over the near edge.
    EXPECT_NEAR(room.HardDepth({25, 1.885, 0}), 0.12, 1e-9) << width;
    // At 45 degrees the front corner first.
    const double corner = (0.54 + 0.235) * M_SQRT1_2;
    EXPECT_NEAR(room.HardDepth({25, 2.12 - corner, M_PI / 4}), 0.12, 1e-9) << width;
    // Where a way may start and what a turn may take the body over follow.
    EXPECT_FALSE(room.InRoom({25, 1.695, M_PI / 2})) << width;
    EXPECT_TRUE(room.InRoom({25, 1.3, M_PI / 2})) << width;
    EXPECT_NE(room.Check({25, 1.7, 0}, M_PI / 2), "") << width;
    EXPECT_EQ(room.Check({25, 1.3, 0}, M_PI / 2), "") << width;
    HardEdgeWatch watch(0.1);
    double stopped_at = 0;
    for (int n = 0; n < 200 && stopped_at == 0; n++) {
      const double nose = 1.7 + n * 0.02 * 0.3;
      if (watch.Step(room.HardDepth({25, nose - 0.605, M_PI / 2}), 0.0, n * 0.02)) stopped_at = nose;
    }
    EXPECT_GT(stopped_at, 2.1) << width;
    EXPECT_LT(stopped_at, 2.21) << width;
  }
}

TEST(HardEdge, NoWayToGetFreeTakesBaseLinkThroughAFence) {
  for (const double ahead : {0.1, 0.2}) {
    const Ring fence = {{20, 2 + ahead}, {30, 2 + ahead}, {30, 2.02 + ahead}, {20, 2.02 + ahead}};
    const BodyRoom room(HardFence({kField}, {}, {fence}), kTron, 0.05);
    for (const EscapeWay& way : room.WaysIn({25, 2, M_PI / 2}, 1.0)) EXPECT_LT(way.metres, 0) << ahead;
  }
}

TEST(HardEdge, TheEndOfAFenceBesideTheBodyCountsNoMoreThanItReachesIn) {
  // From the left, its end 0.04 m under the side.
  const Ring fence = {{25.4, 1.195}, {25.45, 1.195}, {25.45, 3}, {25.4, 3}};
  const BodyRoom room(HardFence({kField}, {}, {fence}), kTron, 0.05);
  EXPECT_NEAR(room.HardDepth({25, 1, 0}), 0.04, 1e-9);
  // Round a corner of walls, 0.04 m over both: no more than that.
  const Ring angle = {{24, 1.195}, {25.565, 1.195}, {25.565, 0}, {25.6, 0}, {25.6, 1.23}, {24, 1.23}};
  EXPECT_NEAR(BodyRoom(HardFence({kField}, {}, {angle}), kTron, 0.05).HardDepth({25, 1, 0}), 0.04, 1e-9);
}

TEST(BackGate, GoesBackOnlyOnTheGateAndOnOnlyOnceTheBladeIsReady) {
  mowbite_follower::BackGate gate;
  EXPECT_TRUE(gate.Open(false, false, false, false));
  EXPECT_FALSE(gate.asked());
  // The gate of before the question says on, not back.
  EXPECT_FALSE(gate.Open(true, true, false, true));
  EXPECT_TRUE(gate.asked());
  EXPECT_FALSE(gate.Open(true, false, true, false));
  EXPECT_TRUE(gate.Open(true, true, true, false));
  // Taken back on the way.
  EXPECT_FALSE(gate.Open(true, true, false, false));
  EXPECT_TRUE(gate.Open(true, true, true, false));
  // At the place of the turn.
  EXPECT_FALSE(gate.Open(false, true, true, false));
  EXPECT_FALSE(gate.Open(false, false, false, true));
  EXPECT_TRUE(gate.Open(false, true, false, true));
  EXPECT_FALSE(gate.asked());
  EXPECT_TRUE(gate.Open(false, false, false, false));
}

TEST(HardEdge, TheGrownBodyIsBeyondWhereTheBodyIsCloserThanThat) {
  const BodyRoom lawn(HardFence({kLawn}, {true}), kTron, 0.05);
  // The side 0.565 m from the top edge, then 0.465 m.
  EXPECT_EQ(lawn.HardDepth({5, 5.2, 0}, 0.5), 0.0);
  EXPECT_NEAR(lawn.HardDepth({5, 5.3, 0}, 0.5), 0.035, 1e-9);
  EXPECT_EQ(lawn.HardDepth({5, 5.3, 0}), 0.0);
  EXPECT_EQ(BodyRoom(HardFence({kLawn}, {false}), kTron, 0.05).HardDepth({5, 5.3, 0}, 0.5), 0.0);
  // The nose 0.595 m before the bed, then 0.095 m.
  const BodyRoom bed(HardFence({kField}, {}, {kBed}), kTron, 0.05);
  EXPECT_EQ(bed.HardDepth({25, 1.8, M_PI / 2}, 0.5), 0.0);
  EXPECT_NEAR(bed.HardDepth({25, 2.3, M_PI / 2}, 0.5), 0.405, 1e-9);
}

TEST(HardEdge, ATurnOnTheSpotHasNoBandAlongAHardEdge) {
  // Half a metre from the edge the nose stays within the band of the line, not within a hard edge.
  EXPECT_EQ(BodyRoom(HardFence({kLawn}, {false}), kBody, 0.05).Check({5, 5.5, 0}, M_PI), "");
  EXPECT_NE(BodyRoom(HardFence({kLawn}, {true}), kBody, 0.05).Check({5, 5.5, 0}, M_PI), "");
  EXPECT_EQ(BodyRoom(HardFence({kLawn}, {true}), kBody, 0.05).Check({5, 5.2, 0}, M_PI), "");
  // A hard obstacle as an obstacle: the turn takes the nose into the bed.
  EXPECT_EQ(BodyRoom(HardFence({kField}, {}, {}, {kBed}), kBody, 0.05).Check({25, 2.5, 0}, M_PI / 2), "");
  EXPECT_NE(BodyRoom(HardFence({kField}, {}, {kBed}), kBody, 0.05).Check({25, 2.5, 0}, M_PI / 2), "");
}

TEST(HardEdge, AWayStartsOnlyWithTheBodyWithinHardEdgesAndGetsBackThere) {
  const double tolerance = kStartDepth - kStartMargin;
  EXPECT_TRUE(BodyRoom(HardFence({kLawn}, {false}), kTron, tolerance).InRoom({5, 5.95, 0}));
  EXPECT_FALSE(BodyRoom(HardFence({kLawn}, {true}), kTron, tolerance).InRoom({5, 5.95, 0}));
  EXPECT_TRUE(BodyRoom(HardFence({kLawn}, {true}), kTron, tolerance).InRoom({5, 5.75, 0}));
  EXPECT_TRUE(StartRoomOf(kBed).InRoom({25, 2.6, M_PI / 2}));
  const BodyRoom bed(HardFence({kField}, {}, {kBed}), kTron, tolerance);
  EXPECT_FALSE(bed.InRoom({25, 2.6, M_PI / 2}));
  EXPECT_TRUE(bed.InRoom({25, 2.37, M_PI / 2}));
  // The nose 0.2 m over the hard edge facing it: back out of it.
  const Geofence fence = HardFence({kLawn}, {true});
  const BodyRoom room(fence, kTron, tolerance);
  const mowbite_follower::Pose2 at{5, 5.6, M_PI / 2};
  const std::vector<EscapeWay> ways = room.WaysIn(at, 0.5);
  ASSERT_FALSE(ways.empty());
  EXPECT_LT(ways[0].metres, -0.1);
  EXPECT_TRUE(EndsInRoom(room, at, ways[0]));
  EXPECT_TRUE(BaseStaysIn(fence, at, ways[0]));
}

TEST(HardEdge, TheWatchStopsOnlyWhenTheBodyStaysDeeperForAWhile) {
  HardEdgeWatch watch(0.1);
  // Nothing before the first kHardEdgeHold s set the least depth.
  EXPECT_FALSE(watch.Step(0.0, 0.0, 0.0));
  EXPECT_FALSE(watch.Step(0.0, 0.0, 0.31));
  EXPECT_NEAR(watch.limit(), 0.1, 1e-12);
  // One pose that jumps and comes back stops nothing.
  EXPECT_FALSE(watch.Step(0.15, 0.0, 1.0));
  EXPECT_FALSE(watch.Step(0.05, 0.0, 1.2));
  EXPECT_FALSE(watch.Step(0.15, 0.0, 2.0));
  EXPECT_FALSE(watch.Step(0.16, 0.0, 2.29));
  EXPECT_TRUE(watch.Step(0.16, 0.0, 2.31));
  // Where the path has the body beyond, that is the limit: a goal beside the areas, a corridor.
  HardEdgeWatch planned(0.1);
  EXPECT_FALSE(planned.Step(0.0, 0.0, 0.0));
  EXPECT_FALSE(planned.Step(0.0, 0.0, 0.31));
  EXPECT_FALSE(planned.Step(0.25, 0.2, 0.5));
  EXPECT_FALSE(planned.Step(0.25, 0.2, 1.0));
  EXPECT_FALSE(planned.Step(0.25, 0.0, 1.1));
  EXPECT_TRUE(planned.Step(0.25, 0.0, 1.41));
  // A path that starts beyond the edge: the deepest of its first kHardEdgeHold s, then less while it gets out.
  HardEdgeWatch out(0.1);
  EXPECT_FALSE(out.Step(0.3, 0.0, 0.0));
  EXPECT_FALSE(out.Step(0.38, 0.0, 0.31));
  EXPECT_NEAR(out.limit(), 0.48, 1e-12);
  EXPECT_FALSE(out.Step(0.1, 0.0, 1.0));
  EXPECT_FALSE(out.Step(0.1, 0.0, 1.31));
  EXPECT_NEAR(out.limit(), 0.2, 1e-12);
  EXPECT_FALSE(out.Step(0.25, 0.0, 1.4));
  EXPECT_TRUE(out.Step(0.25, 0.0, 1.71));
  // A pose that jumps inwards does not lower the least depth.
  HardEdgeWatch jump(0.1);
  EXPECT_FALSE(jump.Step(0.25, 0.0, 0.0));
  EXPECT_FALSE(jump.Step(0.25, 0.0, 0.31));
  EXPECT_FALSE(jump.Step(0.05, 0.0, 0.4));
  EXPECT_FALSE(jump.Step(0.25, 0.0, 0.5));
  EXPECT_FALSE(jump.Step(0.25, 0.0, 0.9));
  EXPECT_NEAR(jump.limit(), 0.35, 1e-12);
  // A depth that is no number counts as beyond.
  HardEdgeWatch broken(0.1);
  EXPECT_FALSE(broken.Step(std::nan(""), 0.0, 0.0));
  EXPECT_TRUE(broken.Step(std::nan(""), 0.0, 0.3));
}

namespace {

using mowbite_follower::FreeWay;

const mowbite_follower::Pose2 kAtWestEdge{0.52, 3, 0};

}  // namespace

TEST(StuckWays, InTheOpenBackFirstThenTheArcsLeftFirst) {
  const BodyRoom room(Geofence({kField}, {}, 0.5), kTron, kStartDepth - kStartMargin);
  const std::vector<FreeWay> ways = room.StuckWays({10, 10, 0.4}, 0.3);
  ASSERT_EQ(ways.size(), 3u);
  EXPECT_EQ(ways[0].way, (EscapeWay{-0.3, 0}));
  EXPECT_EQ(ways[1].way, (EscapeWay{0.3, 1 / mowbite_follower::kEscapeRadius}));
  EXPECT_EQ(ways[2].way, (EscapeWay{0.3, -1 / mowbite_follower::kEscapeRadius}));
  for (const FreeWay& way : ways) EXPECT_NEAR(way.free, mowbite_follower::kStuckLook, 1e-9);
}

TEST(StuckWays, AHardEdgeBehindLeavesTheArcs) {
  const BodyRoom room(HardFence({kLawn}, {true}), kTron, kStartDepth - kStartMargin);
  // Facing east, the back of the body 0.4 m from the west edge: back is free for 0.4 m, short of 0.3 m and the
  // clearance; the arcs turn the back away from the edge.
  EXPECT_NEAR(room.FreeLength(kAtWestEdge, {-1, 0}, 1.0), 0.4, 1e-9);
  const std::vector<FreeWay> ways = room.StuckWays(kAtWestEdge, 0.3);
  ASSERT_EQ(ways.size(), 2u);
  EXPECT_GT(ways[0].way.curve, 0.0);
  EXPECT_LT(ways[1].way.curve, 0.0);
  for (const FreeWay& way : ways) EXPECT_EQ(way.way.metres, 0.3);
  // 0.1 m to get unstuck fits behind.
  const std::vector<FreeWay> short_ways = room.StuckWays(kAtWestEdge, 0.1);
  ASSERT_EQ(short_ways.size(), 3u);
  EXPECT_EQ(short_ways[0].way, (EscapeWay{-0.1, 0}));
}

TEST(StuckWays, AHardObstacleBehindCountsLikeTheEdge) {
  const Ring stone = {{-1, 2}, {0.3, 2}, {0.3, 4}, {-1, 4}};
  const BodyRoom room(HardFence({kField}, {}, {stone}), kTron, kStartDepth - kStartMargin);
  EXPECT_NEAR(room.FreeLength(kAtWestEdge, {-1, 0}, 1.0), 0.1, 1e-9);
  const std::vector<FreeWay> ways = room.StuckWays(kAtWestEdge, 0.3);
  ASSERT_FALSE(ways.empty());
  EXPECT_GT(ways[0].way.metres, 0.0);
}

TEST(StuckWays, TheFreerArcFirst) {
  // A hard obstacle ahead to the left ends the arc to the left before kStuckLook, not before 0.6 m.
  const Ring bed = {{0.3, 4.2}, {1.6, 4.2}, {1.6, 5}, {0.3, 5}};
  const BodyRoom room(HardFence({kLawn}, {true}, {bed}), kTron, kStartDepth - kStartMargin);
  const double left = room.FreeLength(kAtWestEdge, {1, 1 / mowbite_follower::kEscapeRadius}, 1.0);
  EXPECT_GE(left, 0.6 - 1e-9);
  EXPECT_LT(left, 1.0 - 1e-9);
  const std::vector<FreeWay> ways = room.StuckWays(kAtWestEdge, 0.3);
  ASSERT_EQ(ways.size(), 2u);
  EXPECT_LT(ways[0].way.curve, 0.0);
  EXPECT_NEAR(ways[0].free, 1.0, 1e-9);
  EXPECT_GT(ways[1].way.curve, 0.0);
  EXPECT_NEAR(ways[1].free, left, 1e-9);
}

TEST(StuckWays, NoneWhereNothingIsFreeAndNoneWithoutRoomForBaseLink) {
  // A strip of lawn as wide as the body with hard edges: the arcs take the body over them, behind is the end.
  const Ring strip = {{0, 0}, {3, 0}, {3, 0.6}, {0, 0.6}};
  const BodyRoom room(HardFence({strip}, {true}), kTron, kStartDepth - kStartMargin);
  EXPECT_TRUE(room.StuckWays({0.4, 0.3, 0}, 0.3).empty());
  // Back is free further along it.
  const std::vector<FreeWay> ways = room.StuckWays({1.5, 0.3, 0}, 0.3);
  ASSERT_EQ(ways.size(), 1u);
  EXPECT_EQ(ways[0].way, (EscapeWay{-0.3, 0}));
}
