#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "stereo_scene.h"
#include "test_util.h"
#include "tron_vision/shape.h"
#include "tron_vision/shape_worker.h"
#include "tron_vision/stereo_depth.h"
#include "tron_vision/stereo_lens.h"

namespace tron_vision {
namespace {

using mowbite_obstacles::Mount;
using test::Block;
using test::Scene;

constexpr double kDeg = M_PI / 180.0;
constexpr double kWheelRadius = 0.1125;

// The left eye of the first Tron as its drive measured it (18.11.).
Scene OnTheTron() {
  Scene s;
  s.mount = {0.4726, 0.0307, 0.1394, 0.00087, 0.02862, 0.00436};
  s.ground_z = -kWheelRadius;
  s.cell = 0.02;
  s.scales = true;
  return s;
}

// A block so far ahead of the camera, its middle so far to the left of it.
Block Ahead(const Scene& s, double range, double left, double width, double height, double bottom = 0.0) {
  const double x = s.mount.x + range;
  const double y = s.mount.y + left;
  return {x, x + 0.1, y - 0.5 * width, y + 0.5 * width, height, bottom};
}

// Both eyes as Halve() makes them, from one ray per pixel.
HalfPair Eyes(const Scene& s) {
  HalfPair half;
  half.width = s.calibration.width / 2;
  half.height = s.calibration.height / 2;
  for (const bool right : {false, true}) {
    std::vector<uint16_t>& eye = right ? half.right : half.left;
    const test::V3 origin = s.Origin(right);
    for (uint32_t y = 0; y < 2 * half.height; y += 2) {
      for (uint32_t x = 0; x < 2 * half.width; x += 2) {
        eye.push_back(static_cast<uint16_t>(s.Sample(x, y, origin, right) + s.Sample(x + 1, y, origin, right) +
                                            s.Sample(x, y + 1, origin, right) + s.Sample(x + 1, y + 1, origin, right)));
      }
    }
  }
  return half;
}

ShapeResult LookAt(const Scene& s, const HalfPair& half, const ShapeParams& params, const Mount& mount) {
  ShapeFinder finder;
  std::string error;
  EXPECT_TRUE(finder.Prepare(s.calibration, mount, kWheelRadius, params, error)) << error;
  ShapeResult result = finder.Find(half);
  // A number that is none would make the whole report count as without sight.
  EXPECT_TRUE(std::isfinite(result.range));
  for (const ShapeFind& f : result.finds) {
    EXPECT_TRUE(std::isfinite(f.spot.x + f.spot.y + f.spot.cov_xx + f.spot.cov_xy + f.spot.cov_yy + f.radius));
    EXPECT_TRUE(std::isfinite(f.box.x1 + f.box.y1 + f.box.x2 + f.box.y2));
  }
  return result;
}

ShapeResult Look(const Scene& s, const ShapeParams& params, const Mount& mount) {
  return LookAt(s, Eyes(s), params, mount);
}

ShapeResult Look(const Scene& s, const ShapeParams& params = {}) {
  return Look(s, params, s.mount);
}

std::string Told(const ShapeResult& result) {
  std::string text = "seen up to " + std::to_string(result.range);
  for (const ShapeFind& f : result.finds) {
    text += "; at " + std::to_string(f.range) + " left " + std::to_string(f.spot.y) + " radius " +
            std::to_string(f.radius) + " height " + std::to_string(f.height);
  }
  return text;
}

TEST(Halve, SumsFourPixelsOfLuma) {
  // Two eyes of 4 x 2 pixels side by side as YUYV.
  std::vector<uint8_t> frame(2 * 16, 255);
  for (int i = 0; i < 16; i++) frame[2 * i] = static_cast<uint8_t>(i);
  HalfPair half;
  Halve(PairOf(frame.data(), 4, 2, 16), half);
  EXPECT_EQ(half.width, 2U);
  EXPECT_EQ(half.height, 1U);
  EXPECT_EQ(half.left, (std::vector<uint16_t>{0 + 1 + 8 + 9, 2 + 3 + 10 + 11}));
  EXPECT_EQ(half.right, (std::vector<uint16_t>{4 + 5 + 12 + 13, 6 + 7 + 14 + 15}));
}

TEST(ShapeFinder, SeesFlatGroundAsNothing) {
  const ShapeResult result = Look(OnTheTron());
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  // The last row before range_max.
  EXPECT_GT(result.range, 2.2);
  EXPECT_LE(result.range, ShapeParams{}.range_max);
}

TEST(ShapeFinder, FindsABlockWhereItStands) {
  for (const double range : {0.6, 1.0, 1.5, 2.0}) {
    Scene s = OnTheTron();
    s.blocks = {Ahead(s, range, 0.1, 0.12, 0.22)};
    const ShapeResult result = Look(s);
    ASSERT_EQ(result.finds.size(), 1U) << range << ": " << Told(result);
    const ShapeFind& f = result.finds[0];
    // A quarter pixel of disparity at half size.
    const double off = 0.02 + 0.02 * range * range;
    EXPECT_NEAR(f.range, range, off) << Told(result);
    EXPECT_NEAR(f.radius, 0.06, 0.02) << Told(result);
    EXPECT_NEAR(f.spot.x, s.blocks[0].near + f.radius, off) << range;
    // Its middle lies behind its front as seen from the camera.
    EXPECT_NEAR(f.spot.y, s.mount.y + 0.1 * (range + f.radius) / range, 0.02) << range;
    EXPECT_NEAR(f.height, 0.22, 0.025) << range;
    EXPECT_GT(f.spot.cov_xx, 0.0);
    EXPECT_GE(3.0 * std::sqrt(f.spot.cov_xx), std::abs(f.spot.x - f.radius - s.blocks[0].near)) << range;
    EXPECT_FALSE(f.cut_bottom) << range;
    // Its box in the left eye.
    Point2 upper_left, lower_right;
    ASSERT_TRUE(s.Project({s.blocks[0].near, s.blocks[0].left, s.ground_z + 0.22}, upper_left));
    ASSERT_TRUE(s.Project({s.blocks[0].near, s.blocks[0].right, s.ground_z}, lower_right));
    EXPECT_NEAR(f.box.x1, upper_left.x, 12.0) << range;
    EXPECT_NEAR(f.box.y1, upper_left.y, 12.0) << range;
    EXPECT_NEAR(f.box.x2, lower_right.x, 12.0) << range;
    EXPECT_NEAR(f.box.y2, lower_right.y, 12.0) << range;
  }
}

// At the left edge the left eye sees more of a near thing than the right one: what has no match there is not told
// farther off.
TEST(ShapeFinder, TellsAThingAtTheEdgeOnlyWhereItStands) {
  int found = 0;
  for (const double range : {0.36, 0.63}) {
    for (const double left : {-0.3, -0.2, 0.2, 0.3}) {
      Scene s = OnTheTron();
      s.cell = 0.01;
      s.blocks = {Ahead(s, range, left, 0.25, 0.8)};
      const ShapeResult result = Look(s);
      for (const ShapeFind& f : result.finds) {
        found++;
        const double front = f.range * (f.spot.x - s.mount.x) / std::hypot(f.spot.x - s.mount.x, f.spot.y - s.mount.y);
        EXPECT_NEAR(front, range, 0.05 * range) << left << " " << Told(result);
      }
    }
  }
  // The right eye does not see the nearest one farthest to the left.
  EXPECT_GE(found, 7);
}

TEST(ShapeFinder, CountsFromTheHeightAskedForOn) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 1.0, 0.0, 0.2, 0.11)};
  ShapeResult result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  ShapeParams params;
  params.min_height = 0.08;
  result = Look(s, params);
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].height, 0.11, 0.015);
}

TEST(ShapeFinder, ASlopeIsGround) {
  // Up 15 degrees or down 9 from 0.7 m ahead of the camera on.
  for (const double slope : {0.27, -0.16}) {
    Scene s = OnTheTron();
    s.slope = slope;
    s.slope_from = s.mount.x + 0.7;
    ShapeResult result = Look(s);
    EXPECT_TRUE(result.finds.empty()) << slope << ": " << Told(result);
    s.blocks = {Ahead(s, 1.3, 0.1, 0.12, 0.25)};
    result = Look(s);
    ASSERT_EQ(result.finds.size(), 1U) << slope << ": " << Told(result);
    EXPECT_NEAR(result.finds[0].range, 1.3, 0.06) << slope;
    EXPECT_NEAR(result.finds[0].height, 0.25, 0.04) << slope;
  }
}

TEST(ShapeFinder, ALowThingStaysLowOnASlopeAcross) {
  for (const double roll : {-14.0, 14.0}) {
    Scene s = OnTheTron();
    const Mount level = s.mount;
    s.mount.roll += roll * kDeg;
    s.blocks = {Ahead(s, 0.9, 0.0, 0.3, 0.13)};
    ShapeResult result = Look(s, {}, level);
    EXPECT_TRUE(result.finds.empty()) << roll << ": " << Told(result);
    s.blocks = {Ahead(s, 0.9, 0.0, 0.3, 0.3)};
    result = Look(s, {}, level);
    ASSERT_EQ(result.finds.size(), 1U) << roll << ": " << Told(result);
    EXPECT_NEAR(result.finds[0].range, 0.9, 0.06) << roll << ": " << Told(result);
  }
}

TEST(ShapeFinder, ANoddingMowerSeesNoThing) {
  for (const double nod : {-3.0, 3.0}) {
    Scene s = OnTheTron();
    const Mount level = s.mount;
    s.mount.pitch += nod * kDeg;
    s.mount.roll += 0.5 * nod * kDeg;
    ShapeResult result = Look(s, {}, level);
    EXPECT_TRUE(result.finds.empty()) << nod << ": " << Told(result);
    EXPECT_GT(result.range, 1.0) << nod << ": " << Told(result);
    s = OnTheTron();
    s.grass = {0.02, 0.08};
    s.mount.roll += nod * kDeg;
    result = Look(s, {}, level);
    EXPECT_TRUE(result.finds.empty()) << nod << ": " << Told(result);
    EXPECT_GT(result.range, 1.0) << nod << ": " << Told(result);
  }
}

TEST(ShapeFinder, GrassIsGround) {
  Scene s = OnTheTron();
  s.grass = {0.03, 0.09};
  ShapeResult result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  EXPECT_GT(result.range, 1.5);
  s.blocks = {Ahead(s, 1.2, -0.1, 0.15, 0.3)};
  result = Look(s);
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 1.2, 0.06);
  EXPECT_NEAR(result.finds[0].spot.y, s.mount.y - 0.1, 0.03);
}

TEST(ShapeFinder, HoldsWithNoiseAndUnequalEyes) {
  // Noise of a dark evening (4 grey steps for a pixel, twice that for the sum of four), the right eye a tenth brighter.
  std::mt19937 random(7);
  std::normal_distribution<double> noise(0.0, 8.0);
  Scene s = OnTheTron();
  const auto look = [&] {
    HalfPair half = Eyes(s);
    for (uint16_t& v : half.left) v = static_cast<uint16_t>(std::clamp(v + noise(random), 0.0, 1020.0));
    for (uint16_t& v : half.right) v = static_cast<uint16_t>(std::clamp(1.1 * v + noise(random), 0.0, 1020.0));
    return LookAt(s, half, {}, s.mount);
  };
  for (int i = 0; i < 3; i++) {
    const ShapeResult result = look();
    EXPECT_TRUE(result.finds.empty()) << Told(result);
    EXPECT_GT(result.range, 1.8) << Told(result);
  }
  s.blocks = {Ahead(s, 1.4, 0.0, 0.12, 0.22)};
  const ShapeResult result = look();
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 1.4, 0.07);
}

TEST(ShapeFinder, NoiseAloneIsNoGroundAndNoThing) {
  const Scene s = OnTheTron();
  std::mt19937 random(11);
  for (const double sigma : {4.0, 8.0, 24.0}) {
    std::normal_distribution<double> noise(400.0, sigma);
    for (int i = 0; i < 4; i++) {
      HalfPair half;
      half.width = 320;
      half.height = 240;
      for (auto* eye : {&half.left, &half.right}) {
        eye->resize(320 * 240);
        for (uint16_t& v : *eye) v = static_cast<uint16_t>(std::clamp(noise(random), 0.0, 1020.0));
      }
      const ShapeResult result = LookAt(s, half, {}, s.mount);
      EXPECT_TRUE(result.finds.empty()) << sigma << ": " << Told(result);
      EXPECT_DOUBLE_EQ(result.range, 0.0) << sigma;
    }
  }
}

TEST(ShapeFinder, AWallComesInPiecesTheNearestFirst) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 1.2, 0.0, 3.0, 0.8)};
  const ShapeResult result = Look(s);
  ASSERT_GE(result.finds.size(), 4U) << Told(result);
  double left = -1e9, right = 1e9, before = 0.0;
  for (const ShapeFind& f : result.finds) {
    EXPECT_LE(f.radius, 0.5 * ShapeParams{}.piece + 0.01) << Told(result);
    EXPECT_TRUE(std::isnan(f.height)) << Told(result);
    EXPECT_NEAR(f.spot.x - s.mount.x, 1.2 + f.radius, 0.08) << Told(result);
    EXPECT_GE(f.range, before);
    before = f.range;
    left = std::max(left, f.spot.y + f.radius);
    right = std::min(right, f.spot.y - f.radius);
  }
  // Across the whole way of the mower.
  EXPECT_GT(left, 0.6) << Told(result);
  EXPECT_LT(right, -0.6) << Told(result);
  ShapeParams few;
  few.max_finds = 2;
  EXPECT_EQ(Look(s, few).finds.size(), 2U);
}

TEST(ShapeFinder, PassesBelowWhatHangsHighEnough) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 1.0, 0.0, 1.0, 0.8, 0.55)};
  ShapeResult result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  s.blocks = {Ahead(s, 1.0, 0.0, 0.3, 0.32, 0.2)};
  result = Look(s);
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 1.0, 0.05);
}

TEST(ShapeFinder, AFlyInFrontOfTheLensIsNoThing) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 0.45, 0.0, 0.01, 0.26, 0.25)};
  EXPECT_TRUE(Look(s).finds.empty());
  ShapeParams any;
  any.min_area = 0.0;
  EXPECT_EQ(Look(s, any).finds.size(), 1U);
}

TEST(ShapeFinder, AWireOrTheTopOfAWallFarAwayIsNothingNearby) {
  for (const double bottom : {0.3, -1.0}) {
    Scene s = OnTheTron();
    Block far = Ahead(s, 3.5, 0.0, 3.0, 0.315, bottom);
    far.plain = true;
    far.rise = 0.1;
    s.blocks = {far};
    const HalfPair half = Eyes(s);
    // The calibration has the right eye an eighth of a row of the level images too high.
    std::get<FisheyeLens>(s.calibration.right).cy -= 0.25;
    const ShapeResult result = LookAt(s, half, {}, s.mount);
    EXPECT_TRUE(result.finds.empty()) << bottom << ": " << Told(result);
    ShapeParams any;
    any.max_slip = 1000.0;
    EXPECT_FALSE(LookAt(s, half, any, s.mount).finds.empty()) << bottom;
  }
}

TEST(ShapeFinder, FindsABeamThatLeans) {
  Scene s = OnTheTron();
  Block beam = Ahead(s, 1.2, 0.0, 0.8, 0.05);
  beam.plain = true;
  beam.rise = 0.45;
  s.blocks = {beam};
  // Along all of it, not only at its upright ends.
  ShapeParams many;
  many.min_points = 300;
  const ShapeResult result = Look(s, many);
  ASSERT_FALSE(result.finds.empty());
  EXPECT_NEAR(result.finds[0].range, 1.2, 0.08) << Told(result);
}

TEST(ShapeFinder, FindsALevelStickRightAhead) {
  Scene s = OnTheTron();
  Block stick = Ahead(s, 0.45, 0.0, 0.35, 0.26, 0.24);
  stick.plain = true;
  stick.rise = 0.05;
  s.blocks = {stick};
  // Along all of it: its ends alone are too small to count.
  ShapeParams many;
  many.min_points = 150;
  const ShapeResult result = Look(s, many);
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 0.45, 0.04) << Told(result);
}

TEST(ShapeFinder, AFewPointsFarAwayAreNoThing) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 2.0, 0.0, 0.08, 0.19)};
  const ShapeResult result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  ShapeParams any;
  any.min_points = 1;
  EXPECT_EQ(Look(s, any).finds.size(), 1U);
}

TEST(ShapeFinder, WhatItCannotSeeItDoesNotCallFree) {
  // Nothing to match at all.
  Scene s = OnTheTron();
  s.cell = 100.0;
  ShapeResult result = Look(s);
  EXPECT_DOUBLE_EQ(result.range, 0.0) << Told(result);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  // However few points are asked for, no point at all is no ground.
  ShapeParams any;
  any.min_seen = 0.0;
  EXPECT_DOUBLE_EQ(Look(s, any).range, 0.0);
  // Rows too few to be judged together, right before the end of the range, are judged as well.
  ShapeParams few;
  few.range_max = 0.42;
  EXPECT_GT(Look(OnTheTron(), few).range, 0.41);
  few.min_ground = 1.01;
  EXPECT_DOUBLE_EQ(Look(OnTheTron(), few).range, 0.0);
  // A wall nearer than any disparity searched matches only by chance.
  const std::pair<double, double> walls[] = {{0.1, 0.02}, {0.15, 0.04}, {0.2, 0.01}, {0.25, 0.02}, {0.3, 0.04}};
  for (const auto& [near, cell] : walls) {
    s = OnTheTron();
    s.cell = cell;
    s.blocks = {Ahead(s, near, 0.0, 2.0, 0.8)};
    result = Look(s);
    EXPECT_LT(result.range, 0.5) << near << " " << cell << " " << Told(result);
    EXPECT_FALSE(result.finds.empty()) << near << " " << cell;
  }
}

TEST(ShapeFinder, TheGroundEndsAtWhatHidesIt) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 1.0, 0.0, 3.0, 0.8)};
  ShapeResult result = Look(s);
  EXPECT_GT(result.range, 0.7) << Told(result);
  EXPECT_LT(result.range, 1.1) << Told(result);
  // Too low to be told, but the ground right behind it is not seen.
  s.blocks = {Ahead(s, 0.8, 0.0, 1.0, 0.12)};
  result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  EXPECT_GT(result.range, 0.6) << Told(result);
  EXPECT_LT(result.range, 1.4) << Told(result);
  // A plain thing is found by its edges; what lies between them has no depth.
  for (const double left : {-0.2, 0.0, 0.2}) {
    s.blocks = {Ahead(s, 0.7, left, 0.3, 0.8)};
    s.blocks[0].plain = true;
    result = Look(s);
    ASSERT_EQ(result.finds.size(), 2U) << left << " " << Told(result);
    EXPECT_NEAR(std::abs(result.finds[0].spot.y - result.finds[1].spot.y), 0.3, 0.05) << left << " " << Told(result);
    EXPECT_LT(result.range, 1.3) << left << " " << Told(result);
  }
  // Across a third of the way: the ground beside it goes on, that of the third does not.
  for (const double range : {1.0, 1.5, 2.1}) {
    s.blocks = {Ahead(s, range, 0.32, 0.6, 0.8)};
    s.blocks[0].plain = true;
    result = Look(s);
    EXPECT_GT(result.range, 0.6 * range) << range << " " << Told(result);
    EXPECT_LT(result.range, 1.1 * range) << range << " " << Told(result);
  }
  // A trouser leg nearer than any disparity searched.
  s.blocks = {Ahead(s, 0.28, 0.0, 0.25, 0.8)};
  s.blocks[0].plain = true;
  result = Look(s);
  EXPECT_LT(result.range, 0.5) << Told(result);
}

TEST(ShapeFinder, SeesAThingThatHidesTheGroundRightAhead) {
  Scene s = OnTheTron();
  s.blocks = {Ahead(s, 0.38, 0.0, 0.3, 0.6)};
  const ShapeResult result = Look(s);
  ASSERT_FALSE(result.finds.empty()) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 0.38, 0.03) << Told(result);
  EXPECT_TRUE(result.finds[0].cut_bottom);
}

TEST(ShapeFinder, TakesNoThingForTheGroundWhereItSeesNone) {
  Scene s = OnTheTron();
  // So near that only its upper part has a depth: the lower one is plain and hides the ground.
  s.blocks = {Ahead(s, 0.36, 0.0, 1.2, 0.22), Ahead(s, 0.36, 0.0, 1.2, 0.4, 0.22)};
  s.blocks[0].plain = true;
  const ShapeResult result = Look(s);
  ASSERT_FALSE(result.finds.empty()) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 0.36, 0.03) << Told(result);
  EXPECT_DOUBLE_EQ(result.range, 0.0) << Told(result);
}

TEST(ShapeFinder, WorksWithTheCalibrationOfTheFactory) {
  test::TempDir tmp;
  Scene s = OnTheTron();
  std::string error;
  ASSERT_TRUE(ReadFactoryCalibration(tmp.Write("f.bin", test::FactoryBlock()), s.calibration, error)) << error;
  ShapeResult result = Look(s);
  EXPECT_TRUE(result.finds.empty()) << Told(result);
  EXPECT_GT(result.range, 1.8);
  s.blocks = {Ahead(s, 1.0, 0.3, 0.12, 0.22)};
  result = Look(s);
  ASSERT_EQ(result.finds.size(), 1U) << Told(result);
  EXPECT_NEAR(result.finds[0].range, 1.044, 0.05);
  EXPECT_NEAR(result.finds[0].spot.y, s.mount.y + 0.32, 0.03);
}

TEST(ShapeFinder, RefusesWhatDoesNotSeeTheGround) {
  const Scene s = OnTheTron();
  ShapeFinder finder;
  std::string error;
  Mount up = s.mount;
  up.pitch = -50.0 * kDeg;
  EXPECT_FALSE(finder.Prepare(s.calibration, up, kWheelRadius, {}, error));
  EXPECT_FALSE(error.empty());
  for (const double height : {0.0, 0.45, std::nan("")}) {
    ShapeParams params;
    params.min_height = height;
    error.clear();
    EXPECT_FALSE(finder.Prepare(s.calibration, s.mount, kWheelRadius, params, error)) << height;
    EXPECT_FALSE(error.empty());
  }
  // A pair of another size than the calibration is no picture of this camera.
  ASSERT_TRUE(finder.Prepare(s.calibration, s.mount, kWheelRadius, {}, error)) << error;
  HalfPair half;
  half.width = 160;
  half.height = 120;
  half.left.assign(160 * 120, 400);
  half.right = half.left;
  const ShapeResult result = finder.Find(half);
  EXPECT_DOUBLE_EQ(result.range, 0.0);
  EXPECT_TRUE(result.finds.empty());
}

TEST(ShapeWorker, NobodyWaitsForTheFrameInWork) {
  using namespace std::chrono_literals;
  const Scene s = OnTheTron();
  const std::vector<uint8_t> frame(static_cast<size_t>(2560) * 480, 90);
  const StereoPair pair = PairOf(frame.data(), 640, 480, 2560);
  std::atomic<int> started{0};
  std::atomic<int> let_go{0};
  ShapeWorker worker([&](const HalfPair& half) {
    const int own = ++started;
    while (let_go < own) std::this_thread::sleep_for(1ms);
    ShapeResult result;
    result.run_s = own;
    result.range = half.left.at(0);
    return result;
  });
  const auto wait = [&worker](double taken) {
    std::optional<ShapeResult> result;
    for (int i = 0; i < 3000 && !result; i++) {
      result = worker.Take(taken);
      if (!result) std::this_thread::sleep_for(1ms);
    }
    return result;
  };
  EXPECT_FALSE(worker.Take(1.0));
  worker.Offer(pair, 1.0);
  while (started < 1) std::this_thread::sleep_for(1ms);
  // In work: no result, and the next frame is left out at once.
  EXPECT_FALSE(worker.Take(1.0));
  worker.Offer(pair, 1.2);
  let_go = 1;
  for (int i = 0; i < 50; i++) {
    EXPECT_FALSE(worker.Take(1.2));
    std::this_thread::sleep_for(1ms);
  }
  std::optional<ShapeResult> result = wait(1.0);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result->run_s, 1.0);
  EXPECT_DOUBLE_EQ(result->range, 4 * 90);
  // Told once, and never for another frame.
  EXPECT_FALSE(worker.Take(1.0));
  EXPECT_FALSE(worker.Take(1.2));
  worker.Offer(pair, 1.4);
  let_go = 2;
  while (started < 2) std::this_thread::sleep_for(1ms);
  EXPECT_FALSE(worker.Take(1.2));
  result = wait(1.4);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result->run_s, 2.0);
  // Ends with a frame in work.
  worker.Offer(pair, 1.6);
  let_go = 3;
}

}  // namespace
}  // namespace tron_vision
