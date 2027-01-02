#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <string>
#include <thread>
#include <memory>
#include <variant>
#include <vector>

#include "stereo_scene.h"
#include "test_util.h"
#include "tron_vision/frame_convert.h"
#include "tron_vision/jpeg_luma.h"
#include "tron_vision/model_check.h"
#include "tron_vision/obstacle_core.h"
#include "tron_vision/obstacle_sight.h"
#include "tron_vision/stereo_depth.h"
#include "tron_vision/stereo_lens.h"

namespace tron_vision {
namespace {

using namespace std::chrono_literals;
using test::Block;
using test::Scene;

constexpr char kCalibration[] =
    "# fisheye, 16.11.\n"
    "size 640 480\n"
    "left 446.43 447.85 318.99 232.69 -0.0336 -0.3081 0.6034 -0.3920\n"
    "right 445.88 448.23 314.35 231.34 -0.0666 -0.1297 0.2200 -0.1225\n"
    "rotation 0.99996 0.00309 0.00856 -0.00312 0.99999 0.00287 -0.00855 -0.00290 0.99996\n"
    "translation -0.06033 0.00015 0.00325\n";

// The depth along the view of the left eye at a pixel, where its ray meets the face of the block.
double DepthAt(const Scene& s, const Block& b, const Point2& pixel) {
  Point2 ray;
  EXPECT_TRUE(ToRay(s.calibration.left, pixel, ray));
  const test::V3 d = test::CameraToBase(s.mount, {ray.x, ray.y, 1.0});
  return (b.near - s.mount.x) / d.x;
}

// The box of the face of a block in the left image.
PixelBox BoxOf(const Scene& s, const Block& b) {
  PixelBox box{1e9, 1e9, -1e9, -1e9};
  for (const double y : {b.right, b.left}) {
    for (const double z : {s.ground_z, s.ground_z + b.height}) {
      Point2 p;
      EXPECT_TRUE(s.Project({b.near, y, z}, p));
      box.x1 = std::min(box.x1, p.x);
      box.y1 = std::min(box.y1, p.y);
      box.x2 = std::max(box.x2, p.x);
      box.y2 = std::max(box.y2, p.y);
    }
  }
  return box;
}

TEST(FisheyeLens, PixelAndRayRoundTrip) {
  const StereoCalibration c = test::TronCalibration();
  for (double y = 0.0; y < 480.0; y += 40.0) {
    for (double x = 0.0; x < 640.0; x += 40.0) {
      Point2 ray;
      // The calibration of 16.11. holds up to about 350 px from the center; the corners lie beyond.
      if (std::hypot(x - Center(c.left).x, y - Center(c.left).y) > 350.0) continue;
      ASSERT_TRUE(ToRay(c.left, {x, y}, ray)) << x << " " << y;
      const Point2 back = ToPixel(c.left, ray);
      EXPECT_NEAR(back.x, x, 1e-6);
      EXPECT_NEAR(back.y, y, 1e-6);
    }
  }
  Point2 ray;
  ASSERT_TRUE(ToRay(c.left, Center(c.left), ray));
  EXPECT_NEAR(ray.x, 0.0, 1e-12);
  EXPECT_NEAR(ray.y, 0.0, 1e-12);
}

TEST(FisheyeLens, EdgeOfTheImageIsAboutFortyThreeDegrees) {
  const StereoCalibration c = test::TronCalibration();
  Point2 left;
  Point2 right;
  ASSERT_TRUE(ToRay(c.left, {0.0, Center(c.left).y}, left));
  ASSERT_TRUE(ToRay(c.left, {639.0, Center(c.left).y}, right));
  // 86 degrees across (K0 16.11.).
  const double across = (std::atan(-left.x) + std::atan(right.x)) * 180.0 / M_PI;
  EXPECT_NEAR(across, 86.0, 2.0);
}

TEST(FisheyeLens, FoldingDistortionIsRefused) {
  FisheyeLens lens{400.0, 400.0, 320.0, 240.0, -0.5, 0.0, 0.0, 0.0};
  Point2 ray;
  // theta (1 - 0.5 theta^2) peaks at 0.38 below theta 0.82: farther out has no ray.
  EXPECT_FALSE(ToRay(lens, {320.0 + 400.0 * 0.6, 240.0}, ray));
  EXPECT_TRUE(ToRay(lens, {320.0 + 400.0 * 0.2, 240.0}, ray));
}

TEST(StereoCalibration, ReadsTheFile) {
  test::TempDir tmp;
  StereoCalibration c;
  std::string error;
  ASSERT_TRUE(ReadStereoCalibration(tmp.Write("c.txt", kCalibration), c, error)) << error;
  EXPECT_EQ(c.width, 640U);
  EXPECT_DOUBLE_EQ(FocalX(c.left), 446.43);
  ASSERT_TRUE(std::holds_alternative<FisheyeLens>(c.right));
  EXPECT_DOUBLE_EQ(std::get<FisheyeLens>(c.right).k4, -0.1225);
  EXPECT_DOUBLE_EQ(c.rotation[8], 0.99996);
  EXPECT_DOUBLE_EQ(c.translation[0], -0.06033);
  EXPECT_NEAR(DisparityAtOneMeter(c), 446.43 * 0.06042, 0.05);
}

TEST(StereoCalibration, RefusesWhatDoesNotFit) {
  test::TempDir tmp;
  const std::string good = kCalibration;
  const auto replaced = [&good](const std::string& from, const std::string& to) {
    std::string text = good;
    text.replace(text.find(from), from.size(), to);
    return text;
  };
  const std::vector<std::pair<std::string, std::string>> cases = {
      {"missing line", replaced("size 640 480\n", "")},
      {"repeated line", good + "size 640 480\n"},
      {"unknown name", good + "skew 0\n"},
      {"too few numbers", replaced("translation -0.06033 0.00015 0.00325", "translation -0.06 0.0")},
      {"word for a number", replaced("translation -0.06033", "translation x")},
      {"no rotation", replaced("rotation 0.99996", "rotation 0.5")},
      {"right eye on the left", replaced("translation -0.06033", "translation 0.06033")},
      {"center outside", replaced("left 446.43 447.85 318.99", "left 446.43 447.85 700.0")},
      {"lens folds back", replaced("-0.0336 -0.3081 0.6034 -0.3920", "-0.9 0.0 0.0 0.0")},
  };
  for (const auto& [name, text] : cases) {
    StereoCalibration c;
    std::string error;
    EXPECT_FALSE(ReadStereoCalibration(tmp.Write("c.txt", text), c, error)) << name;
    EXPECT_FALSE(error.empty()) << name;
  }
  StereoCalibration c;
  std::string error;
  EXPECT_FALSE(ReadStereoCalibration(tmp.Path() + "/none.txt", c, error));
  EXPECT_NE(error.find("missing"), std::string::npos);
}

TEST(StereoCalibration, ReadsAPlumbBobFile) {
  test::TempDir tmp;
  const std::string text =
      "model plumb_bob\n"
      "size 640 480\n"
      "left 449.03 448.66 322.0 237.28 -0.4111 0.2053 0.000114 -0.000392 -0.05597\n"
      "right 445.20 444.99 320.0 236.23 -0.4134 0.2099 0.000061 -0.000194 -0.05898\n"
      "rotation 1 0 0 0 1 0 0 0 1\n"
      "translation -0.06008 0.00032 0.00029\n";
  StereoCalibration c;
  std::string error;
  ASSERT_TRUE(ReadStereoCalibration(tmp.Write("c.txt", text), c, error)) << error;
  ASSERT_TRUE(std::holds_alternative<LensModel>(c.left));
  const LensModel& left = std::get<LensModel>(c.left);
  EXPECT_DOUBLE_EQ(left.p2, -0.000392);
  EXPECT_DOUBLE_EQ(left.k3, -0.05597);
  // Eight numbers are a fisheye eye, not a plumb_bob one; a model named twice or unknown is refused.
  const std::string eight = "left 449.03 448.66 322.0 237.28 -0.4111 0.2053 0.000114 -0.000392\n";
  const std::string short_left = text.substr(0, text.find("left")) + eight + text.substr(text.find("right"));
  EXPECT_FALSE(ReadStereoCalibration(tmp.Write("c.txt", short_left), c, error));
  EXPECT_NE(error.find("left needs 9"), std::string::npos) << error;
  EXPECT_FALSE(ReadStereoCalibration(tmp.Write("c.txt", text + "model fisheye\n"), c, error));
  EXPECT_FALSE(ReadStereoCalibration(tmp.Write("c.txt", "model pinhole\n" + text.substr(16)), c, error));
  // A fisheye file may name its model.
  EXPECT_TRUE(ReadStereoCalibration(tmp.Write("c.txt", "model fisheye\n" + std::string(kCalibration)), c, error))
      << error;
}

TEST(FactoryCalibration, ReadsTheBlockOfTheStereoModule) {
  test::TempDir tmp;
  StereoCalibration c;
  std::string error;
  ASSERT_TRUE(ReadFactoryCalibration(tmp.Write("f.bin", test::FactoryBlock()), c, error)) << error;
  EXPECT_EQ(c.width, 640U);
  EXPECT_EQ(c.height, 480U);
  ASSERT_TRUE(std::holds_alternative<LensModel>(c.left));
  const LensModel& left = std::get<LensModel>(c.left);
  EXPECT_NEAR(left.fx, 449.03, 1e-3);
  EXPECT_NEAR(left.cy, 237.28, 1e-3);
  // k3 comes before p1 and p2 in the block.
  EXPECT_NEAR(left.k3, -0.05597, 1e-6);
  EXPECT_NEAR(left.p1, 0.000114, 1e-8);
  EXPECT_NEAR(left.p2, -0.000392, 1e-8);
  EXPECT_NEAR(std::get<LensModel>(c.right).fx, 445.20, 1e-3);
  // Millimetres to metres; the rotation of a small vector is about 1 + its cross product.
  EXPECT_NEAR(c.translation[0], -0.060075, 1e-7);
  EXPECT_NEAR(c.translation[2], 0.000287, 1e-8);
  EXPECT_NEAR(c.rotation[0], 1.0, 1e-5);
  EXPECT_NEAR(c.rotation[1], 0.002346, 1e-5);
  EXPECT_NEAR(c.rotation[2], 0.002635, 1e-5);
  EXPECT_NEAR(c.rotation[3], -0.002346, 1e-5);
  EXPECT_NEAR(c.rotation[5], 0.001237, 1e-5);
  EXPECT_NEAR(c.rotation[7], -0.001237, 1e-5);
  EXPECT_NEAR(DisparityAtOneMeter(c), 449.03 * 0.060077, 0.01);
}

TEST(FactoryCalibration, RefusesWhatIsNoCalibration) {
  test::TempDir tmp;
  StereoCalibration c;
  std::string error;
  EXPECT_FALSE(ReadFactoryCalibration(tmp.Path() + "/none.bin", c, error));
  EXPECT_NE(error.find("missing"), std::string::npos);
  EXPECT_FALSE(ReadFactoryCalibration(tmp.Write("f.bin", test::FactoryBlock(0x12345678)), c, error));
  EXPECT_NE(error.find("no calibration block"), std::string::npos);
  EXPECT_FALSE(ReadFactoryCalibration(tmp.Write("f.bin", test::FactoryBlock().substr(0, 0xa0)), c, error));
  EXPECT_NE(error.find("no calibration block"), std::string::npos);
  EXPECT_FALSE(ReadFactoryCalibration(tmp.Write("f.bin", std::string(256, '\xff')), c, error));
  const auto changed = [](size_t at, float value) {
    std::string b = test::FactoryBlock();
    std::memcpy(&b[at], &value, 4);
    return b;
  };
  const std::vector<std::pair<std::string, std::string>> cases = {
      // The pair of the other size where the 640 x 480 one should be.
      {"center of another size", changed(0x54, 541.6f)},
      {"focal length of another size", changed(0x70, 1100.0f)},
      {"no number", changed(0x4c, std::nanf(""))},
      {"turned eyes", changed(0x98, 0.3f)},
      {"right eye on the left", changed(0xa0, 60.0f)},
      {"lens folds back", changed(0x5c, -2.0f)},
  };
  for (const auto& [name, block] : cases) {
    error.clear();
    EXPECT_FALSE(ReadFactoryCalibration(tmp.Write("f.bin", block), c, error)) << name;
    EXPECT_FALSE(error.empty()) << name;
  }
}

TEST(FactoryCalibration, EveryPixelUpToTheFoldHasItsRay) {
  test::TempDir tmp;
  StereoCalibration c;
  std::string error;
  ASSERT_TRUE(ReadFactoryCalibration(tmp.Write("f.bin", test::FactoryBlock()), c, error)) << error;
  // The model of the vendor folds back about 360 px from the center; up to 350 px each pixel goes there and back.
  for (const EyeLens* lens : {&c.left, &c.right}) {
    const Point2 center = Center(*lens);
    for (double y = 0.0; y < 480.0; y += 10.0) {
      for (double x = 0.0; x < 640.0; x += 10.0) {
        if (std::hypot(x - center.x, y - center.y) > 350.0) continue;
        Point2 ray;
        ASSERT_TRUE(ToRay(*lens, {x, y}, ray)) << x << " " << y;
        const Point2 back = ToPixel(*lens, ray);
        EXPECT_NEAR(back.x, x, 1e-6);
        EXPECT_NEAR(back.y, y, 1e-6);
      }
    }
    Point2 ray;
    EXPECT_FALSE(ToRay(*lens, {0.0, 0.0}, ray));
  }
}

TEST(StereoCalibration, RightPixelMovesByTheDisparity) {
  const StereoCalibration c = test::TronCalibration();
  Point2 ray;
  ASSERT_TRUE(ToRay(c.left, {320.0, 240.0}, ray));
  for (const double depth : {0.5, 1.0, 2.0, 3.0}) {
    Point2 right;
    ASSERT_TRUE(ToRightPixel(c, ray, depth, right));
    EXPECT_NEAR(320.0 - right.x, DisparityAtOneMeter(c) / depth, 1.5) << depth;
  }
}

TEST(StereoDepth, MatchFindsTheDepthOfATexturedFace) {
  Scene s;
  for (const double near : {1.0, 1.6, 2.5}) {
    s.blocks = {{near, near + 0.3, -0.2, 0.2, 0.5}};
    const std::vector<uint8_t> frame = s.Render();
    const StereoPair pair = PairOf(frame.data(), 640, 480, 2560);
    const PixelBox box = BoxOf(s, s.blocks[0]);
    int found = 0;
    int close = 0;
    for (const double fx : {0.2, 0.35, 0.5, 0.65, 0.8}) {
      for (const double fy : {0.2, 0.4, 0.6, 0.8}) {
        const Point2 p{box.x1 + fx * (box.x2 - box.x1), box.y1 + fy * (box.y2 - box.y1)};
        double depth = 0.0;
        if (!MatchPoint(s.calibration, pair, p, MatchParams{}, depth)) continue;
        found++;
        const double expected = DepthAt(s, s.blocks[0], {std::round(p.x), std::round(p.y)});
        // Twice the noise of a quarter pixel of disparity the calibration showed.
        if (std::abs(depth - expected) < 0.5 * expected * expected / DisparityAtOneMeter(s.calibration) + 0.002) {
          close++;
        }
      }
    }
    // Single points may match wrong; the box takes their median.
    EXPECT_GE(found, 16) << near;
    EXPECT_GE(close, found * 8 / 10) << near;
  }
}

TEST(StereoDepth, NoMatchWithoutTextureOrOutOfRange) {
  Scene s;
  s.cell = 100.0;
  const std::vector<uint8_t> flat = s.Render();
  double depth = 0.0;
  EXPECT_FALSE(MatchPoint(s.calibration, PairOf(flat.data(), 640, 480, 2560), {320.0, 400.0}, MatchParams{}, depth));
  // Farther than the range: the face at 4 m.
  Scene far;
  far.blocks = {{4.0, 4.3, -1.0, 1.0, 1.5}};
  const std::vector<uint8_t> frame = far.Render();
  const PixelBox box = BoxOf(far, far.blocks[0]);
  EXPECT_FALSE(MatchPoint(far.calibration, PairOf(frame.data(), 640, 480, 2560),
                          {0.5 * (box.x1 + box.x2), 0.5 * (box.y1 + box.y2)}, MatchParams{}, depth));
  // Near the edge of the image the patch does not fit.
  EXPECT_FALSE(
      MatchPoint(far.calibration, PairOf(frame.data(), 640, 480, 2560), {1.0, 240.0}, MatchParams{}, depth));
}

TEST(StereoDepth, FewMatchesJustLeftOfTheRightImage) {
  // A near face across the whole view, coarsely textured. Towards the left edge of the left eye its points leave the
  // right image. Just beyond that edge the last step the right image shows fits best and the true one lies nearer:
  // taken as a match it gave most of these points a depth.
  Scene s;
  s.cell = 0.03;
  s.blocks = {{1.07, 1.4, -1.5, 1.5, 0.8}};
  const std::vector<uint8_t> frame = s.Render();
  const StereoPair pair = PairOf(frame.data(), 640, 480, 2560);
  const MatchParams params;
  int beyond = 0;
  int taken = 0;
  for (int v = 140; v <= 300; v += 4) {
    for (int u = 6; u <= 90; u++) {
      const Point2 pixel{static_cast<double>(u), static_cast<double>(v)};
      Point2 ray;
      Point2 right;
      ASSERT_TRUE(ToRay(s.calibration.left, pixel, ray));
      ASSERT_TRUE(ToRightPixel(s.calibration, ray, DepthAt(s, s.blocks[0], pixel), right));
      // The patch around the right point ends up to a pixel and a half left of the image.
      if (right.x >= params.half_patch || right.x < params.half_patch - 1.5) continue;
      beyond++;
      double depth = 0.0;
      if (MatchPoint(s.calibration, pair, pixel, params, depth)) taken++;
    }
  }
  EXPECT_GE(beyond, 50);
  EXPECT_LT(5 * taken, beyond);
}

TEST(StereoDepth, NoMatchWithoutAStepToCompareWith) {
  Scene s;
  s.blocks = {{3.36, 3.7, -1.0, 1.0, 1.5}};
  const std::vector<uint8_t> frame = s.Render();
  const StereoPair pair = PairOf(frame.data(), 640, 480, 2560);
  const PixelBox box = BoxOf(s, s.blocks[0]);
  // Three steps of disparity: the middle one has no step more than two away.
  MatchParams narrow;
  narrow.min_depth = 2.5;
  narrow.max_depth = 3.0;
  int taken = 0;
  for (const double fx : {0.2, 0.35, 0.5, 0.65, 0.8}) {
    for (const double fy : {0.2, 0.4, 0.6, 0.8}) {
      const Point2 p{box.x1 + fx * (box.x2 - box.x1), box.y1 + fy * (box.y2 - box.y1)};
      double depth = 0.0;
      if (MatchPoint(s.calibration, pair, p, narrow, depth)) taken++;
    }
  }
  EXPECT_EQ(taken, 0);
}

TEST(StereoDepth, BoxDepthIsTheMedianOfItsLowerPart) {
  Scene s;
  s.blocks = {{1.4, 1.7, -0.15, 0.15, 0.4}};
  const std::vector<uint8_t> frame = s.Render();
  const PixelBox box = BoxOf(s, s.blocks[0]);
  const BoxDepth d = DepthOfBox(s.calibration, PairOf(frame.data(), 640, 480, 2560), box, MatchParams{},
                                BoxDepthParams{});
  ASSERT_TRUE(d.ok);
  EXPECT_EQ(d.points, 32);
  EXPECT_GE(d.matched, 16);
  EXPECT_NEAR(d.depth, DepthAt(s, s.blocks[0], d.pixel), 0.02);
  // A box with nothing to match.
  Scene flat;
  flat.cell = 100.0;
  const std::vector<uint8_t> plain = flat.Render();
  EXPECT_FALSE(DepthOfBox(flat.calibration, PairOf(plain.data(), 640, 480, 2560), box, MatchParams{},
                          BoxDepthParams{})
                   .ok);
}

TEST(StereoDepth, GroundFillsTheLowerHalf) {
  Scene s;
  const std::vector<uint8_t> frame = s.Render();
  EXPECT_GT(MatchedShare(s.calibration, PairOf(frame.data(), 640, 480, 2560), MatchParams{}), 0.6);
  std::vector<uint8_t> gray(frame.size(), 128);
  EXPECT_EQ(MatchedShare(s.calibration, PairOf(gray.data(), 640, 480, 2560), MatchParams{}), 0.0);
}

// A frame of both eyes, each of one luma, the lower half of the left one optionally another.
std::vector<uint8_t> Flat(uint8_t left, uint8_t right, int low_left = -1) {
  std::vector<uint8_t> f(4 * 640 * 480, 128);
  for (int y = 0; y < 480; y++) {
    for (int x = 0; x < 640; x++) {
      f[y * 2560 + 2 * x] = (low_left >= 0 && y >= 240) ? static_cast<uint8_t>(low_left) : left;
      f[y * 2560 + 1280 + 2 * x] = right;
    }
  }
  return f;
}

SightSample Sample(const std::vector<uint8_t>& frame, double taken) {
  SightSample s = MeasureSight(PairOf(frame.data(), 640, 480, 2560), 245);
  s.taken = taken;
  return s;
}

TEST(Sight, MeasuresLumaBrightAndEdges) {
  Scene scene;
  const std::vector<uint8_t> textured = scene.Render();
  const SightSample t = Sample(textured, 0.0);
  EXPECT_GT(t.edges_left, 5.0);
  EXPECT_NEAR(t.edges_left / t.edges_right, 1.0, 0.2);
  const SightSample half = Sample(Flat(100, 100, 250), 0.0);
  EXPECT_NEAR(half.luma_low, 250.0, 0.5);
  EXPECT_NEAR(half.bright_low, 1.0, 1e-9);
  EXPECT_NEAR(half.bright_all, 0.5, 0.02);
  EXPECT_EQ(half.edges_right, 0.0);
  EXPECT_NE(Sample(Flat(100, 100), 0.0).field, Sample(Flat(101, 100), 0.0).field);
}

TEST(Sight, NoFrameAndStillFramesGiveNoSignal) {
  SightCheck check{SightLimits{}};
  std::string detail;
  EXPECT_EQ(check.Reason(0.0, detail), SightReason::kNoSignal);
  Scene scene;
  const std::vector<uint8_t> frame = scene.Render();
  check.Frame(1.0);
  check.Add(Sample(frame, 1.0));
  EXPECT_EQ(check.Reason(1.4, detail), SightReason::kNone) << detail;
  EXPECT_EQ(check.Reason(1.6, detail), SightReason::kNoSignal);
  for (int i = 1; i < 5; i++) {
    check.Frame(1.0 + 0.2 * i);
    check.Add(Sample(frame, 1.0 + 0.2 * i));
    EXPECT_EQ(check.Reason(1.0 + 0.2 * i, detail), i < 4 ? SightReason::kNone : SightReason::kNoSignal) << i;
  }
  EXPECT_NE(detail.find("alike"), std::string::npos);
  check.Reset();
  EXPECT_EQ(check.Reason(2.0, detail), SightReason::kNoSignal);
  EXPECT_EQ(detail, "no frame yet");
}

// Fed with a frame every 0.2 s from `from` to `to`; the reason at the end.
SightReason Feed(SightCheck& check, const std::vector<uint8_t>& frame, double from, double to, bool max_gain = true,
                 double matched = -1.0) {
  // A different field each time, so the frames do not stand still.
  std::vector<uint8_t> f = frame;
  int n = 0;
  for (double t = from; t <= to + 1e-9; t += 0.2) {
    f[(360 * 2560) + 2 * 320] = static_cast<uint8_t>(f[(360 * 2560) + 2 * 320] ^ (++n & 1));
    check.Frame(t);
    SightSample s = Sample(f, t);
    s.at_max_gain = max_gain;
    s.matched = matched;
    check.Add(s);
  }
  std::string detail;
  return check.Reason(to, detail);
}

// Past its start: one good sample at 0.
SightCheck Running(const SightLimits& limits = SightLimits{}) {
  SightCheck check{limits};
  check.Add(Sample(Scene().Render(), 0.0));
  return check;
}

TEST(Sight, TooDarkAfterTwoSecondsAtHighestGainAfterTenAtAnyGain) {
  SightCheck check = Running();
  EXPECT_EQ(Feed(check, Flat(30, 30), 0.0, 1.8), SightReason::kNone);
  EXPECT_EQ(Feed(check, Flat(30, 30), 2.0, 2.2), SightReason::kTooDark);
  // Back only from 45.
  EXPECT_EQ(Feed(check, Flat(40, 40), 2.4, 4.0), SightReason::kTooDark);
  EXPECT_EQ(Feed(check, Flat(46, 46), 4.2, 4.2), SightReason::kNone);
  SightCheck low_gain = Running();
  EXPECT_EQ(Feed(low_gain, Flat(30, 30), 0.0, 9.8, false), SightReason::kNone);
  EXPECT_EQ(Feed(low_gain, Flat(30, 30), 10.0, 10.0, false), SightReason::kTooDark);
}

TEST(Sight, TooBrightAfterOneSecondBackBelowTenPercent) {
  SightCheck check = Running();
  EXPECT_EQ(Feed(check, Flat(100, 100, 250), 0.0, 0.8), SightReason::kNone);
  EXPECT_EQ(Feed(check, Flat(100, 100, 250), 1.0, 1.0), SightReason::kTooBright);
  EXPECT_EQ(Feed(check, Flat(100, 100), 1.2, 1.2), SightReason::kNone);
}

// Both eyes of a scene alike, brighter until the mean luma of the left one is at least `mean`, cut off at white.
std::vector<uint8_t> BurntOut(double mean) {
  const std::vector<uint8_t> scene = Scene().Render();
  std::vector<uint8_t> frame = scene;
  for (double by = 1.0; Sample(frame, 0.0).luma_left < mean && by < 100.0; by *= 1.02) {
    for (size_t i = 0; i < frame.size(); i += 2) {
      frame[i] = static_cast<uint8_t>(std::lround(std::min(252.0, by * scene[i])));
    }
  }
  return frame;
}

TEST(Sight, ABurntOutPairIsTooBright) {
  for (const double mean : {200.0, 220.0, 240.0}) {
    const std::vector<uint8_t> frame = BurntOut(mean);
    const SightSample s = Sample(frame, 0.0);
    ASSERT_NEAR(s.luma_left, mean, 5.0);
    SightCheck check = Running();
    EXPECT_EQ(Feed(check, frame, 0.0, 0.8, false), SightReason::kNone) << mean;
    EXPECT_EQ(Feed(check, frame, 1.0, 1.0, false), SightReason::kTooBright)
        << mean << ": low " << s.bright_low << ", all " << s.bright_all;
  }
}

TEST(Sight, CoveredByLumaEdgesOrMissingDepth) {
  SightCheck dark_eye = Running();
  EXPECT_EQ(Feed(dark_eye, Flat(120, 60), 0.0, 1.8), SightReason::kNone);
  EXPECT_EQ(Feed(dark_eye, Flat(120, 60), 2.0, 2.0), SightReason::kCovered);
  EXPECT_EQ(Feed(dark_eye, Flat(120, 110), 2.2, 2.2), SightReason::kNone);

  Scene scene;
  std::vector<uint8_t> blurred = scene.Render();
  // A film over the right eye: its picture gone, its mean luma kept.
  const double mean = Sample(blurred, 0.0).luma_right;
  for (int y = 0; y < 480; y++) {
    for (int x = 0; x < 640; x++) blurred[y * 2560 + 1280 + 2 * x] = static_cast<uint8_t>(std::lround(mean));
  }
  SightCheck edges{SightLimits{}};
  EXPECT_EQ(Feed(edges, blurred, 0.0, 2.2), SightReason::kCovered);

  SightCheck depth{SightLimits{}};
  const std::vector<uint8_t> good = scene.Render();
  EXPECT_EQ(Feed(depth, good, 0.0, 3.0, true, 0.8), SightReason::kNone);
  EXPECT_EQ(Feed(depth, good, 3.2, 5.4, true, 0.1), SightReason::kCovered);
  // Standing, the depth is not asked: covered holds until a measured depth tells otherwise.
  EXPECT_EQ(Feed(depth, good, 5.6, 8.0, true, -1.0), SightReason::kCovered);
  EXPECT_EQ(Feed(depth, good, 8.2, 8.2, true, 0.8), SightReason::kNone);
}

// Both eyes alike and flat, as one camera with a hand over it: covered by too few edges where the limit is set.
TEST(Sight, CoveredByTooFewEdges) {
  SightLimits limits;
  limits.min_edges = 3.0;
  SightCheck check = Running(limits);
  EXPECT_EQ(Feed(check, Flat(60, 60), 0.0, 1.8), SightReason::kNone);
  EXPECT_EQ(Feed(check, Flat(60, 60), 2.0, 2.2), SightReason::kCovered);
  Scene scene;
  EXPECT_EQ(Feed(check, scene.Render(), 2.4, 2.4), SightReason::kNone);
  SightCheck without{SightLimits{}};
  EXPECT_EQ(Feed(without, Flat(60, 60), 0.0, 4.0), SightReason::kNone);
}

// A camera that starts again does not see better: what was found holds until a sample shows otherwise.
TEST(Sight, AResetKeepsWhatWasFound) {
  SightCheck check{SightLimits{}};
  EXPECT_EQ(Feed(check, Flat(30, 30), 0.0, 2.2), SightReason::kTooDark);
  check.Reset();
  EXPECT_EQ(Feed(check, Flat(30, 30), 3.0, 3.0), SightReason::kTooDark);
  EXPECT_EQ(Feed(check, Flat(46, 46), 3.2, 3.2), SightReason::kNone);
  EXPECT_EQ(Feed(check, Flat(120, 60), 3.4, 5.6), SightReason::kCovered);
  check.Reset();
  EXPECT_EQ(Feed(check, Flat(120, 60), 6.0, 6.0), SightReason::kCovered);
}

// What the first frames after a start show counts at once, by the same limits and until a good one.
TEST(Sight, ABadPictureAtTheStartHasNoSightAtOnce) {
  const std::vector<uint8_t> good = Scene().Render();
  const struct {
    std::vector<uint8_t> frame;
    double matched;
    SightReason reason;
  } cases[] = {{Flat(30, 30), -1.0, SightReason::kTooDark},
               {Flat(100, 100, 250), -1.0, SightReason::kTooBright},
               {Flat(120, 60), -1.0, SightReason::kCovered},
               {good, 0.1, SightReason::kCovered}};
  for (const auto& c : cases) {
    SightCheck check{SightLimits{}};
    EXPECT_EQ(Feed(check, c.frame, 0.0, 0.0, false, c.matched), c.reason);
    // Good again without the margin of a reason that held its time.
    EXPECT_EQ(Feed(check, Flat(40, 40), 0.2, 0.2), SightReason::kNone) << SightReasonName(c.reason);
    // From then on the hold times count, until the next start.
    EXPECT_EQ(Feed(check, c.frame, 0.4, 0.8, false, c.matched), SightReason::kNone) << SightReasonName(c.reason);
    check.Reset();
    EXPECT_EQ(Feed(check, c.frame, 1.0, 1.0, false, c.matched), c.reason);
  }
}

TEST(ConvertYuyv, PadsTheEyeIntoTheUprightInput) {
  std::vector<uint8_t> frame = Flat(180, 60);
  const Placement p = PlaceFrame(640, 480, Fit::kPad, kModelWidth, kModelHeight);
  EXPECT_EQ(p.dst_w, 480U);
  EXPECT_EQ(p.dst_h, 360U);
  EXPECT_EQ(p.dst_y, 140U);
  std::vector<uint8_t> rgb;
  ConvertYuyv(frame.data(), 640, 480, 2560, p, false, kModelWidth, kModelHeight, rgb);
  ASSERT_EQ(rgb.size(), static_cast<size_t>(kModelWidth) * kModelHeight * 3);
  const auto at = [&rgb](int x, int y, int c) { return rgb[(static_cast<size_t>(y) * kModelWidth + x) * 3 + c]; };
  // Luma 180 with neutral chroma: (180 - 16) * 298 / 256.
  EXPECT_EQ(at(240, 320, 0), 191);
  EXPECT_EQ(at(240, 320, 1), 191);
  EXPECT_EQ(at(240, 320, 2), 191);
  // Only the left eye, and the bars above and below gray.
  EXPECT_EQ(at(470, 320, 0), 191);
  EXPECT_EQ(at(240, 10, 0), at(240, 630, 0));
  EXPECT_NE(at(240, 10, 0), 191);
}

TEST(YuyvJpeg, EncodesTheLeftEye) {
  Scene scene;
  const std::vector<uint8_t> frame = scene.Render();
  YuyvJpeg jpeg;
  std::vector<uint8_t> out;
  std::string error;
  ASSERT_TRUE(jpeg.Encode(frame.data(), 640, 480, 2560, 80, out, error)) << error;
  EXPECT_LT(out.size(), 200U * 1024);
  JpegLuma luma;
  GrayView view;
  ASSERT_TRUE(luma.Decode(out.data(), out.size(), 640, 480, view, error)) << error;
  EXPECT_NEAR(view.data[400 * view.stride + 320], frame[400 * 2560 + 640], 30);
  EXPECT_FALSE(jpeg.Encode(frame.data(), 639, 480, 2560, 80, out, error));
}

// The model input of an eye pixel: upright, the eye scaled by 3/4 into 480 x 360, 140 lines below the top;
// landscape, the eye as it is.
Point2 ModelPixel(double x, double y, bool landscape = false) {
  return landscape ? Point2{x, y} : Point2{0.75 * x, 0.75 * y + 140.0};
}

// A hit line for the stand-in runtime at stride 8 that gives about this box of the left eye.
std::string HitFor(const PixelBox& box, int cls, double score = 0.9, bool landscape = false) {
  const Point2 a = ModelPixel(box.x1, box.y1, landscape);
  const Point2 b = ModelPixel(box.x2, box.y2, landscape);
  const int col = static_cast<int>(std::floor(0.5 * (a.x + b.x) / 8.0));
  const int row = static_cast<int>(std::floor(0.5 * (a.y + b.y) / 8.0));
  const auto side = [](double v) { return std::to_string(std::clamp(std::lround(v), 0L, 15L)); };
  return "hit " + std::to_string(cls) + " " + std::to_string(score) + " 8 " + std::to_string(col) + " " +
         std::to_string(row) + " " + side(col + 0.5 - a.x / 8.0) + " " + side(row + 0.5 - a.y / 8.0) + " " +
         side(b.x / 8.0 - col - 0.5) + " " + side(b.y / 8.0 - row - 0.5) + "\n";
}

struct CoreRig {
  explicit CoreRig(const std::string& hits = "") {
    config.library_path = FAKE_NPU_LIB;
    config.model_path = tmp.Write("m.rknn", "classes 5\n" + hits);
    config.labels_path = tmp.Write("labels.txt", "person\ndog\ncat\nmanhole\nstone\n");
    config.calibration_path = tmp.Write("c.txt", kCalibration);
    config.have_mount = true;
    config.mount = scene.mount;
    config.kinds.person = {"person"};
    config.kinds.animal = {"dog", "cat"};
    config.kinds.ignore = {"manhole"};
    camera.state = StereoState::kReady;
    camera.capturing = true;
  }
  ObstacleCore& Core() {
    if (!core) core = std::make_unique<ObstacleCore>(config, [this] { return clock; });
    return *core;
  }
  // One frame of the scene to the core, then the reports until one with sight or `wait_s` of real time.
  // `stamp_offset` (s) shifts the frame time of the driver against the clock.
  bool Analyse(ObstacleReport& report, bool moving = false, double wait_s = 3.0, double stamp_offset = 0.0) {
    if (frame.empty()) frame = scene.Render();
    // A camera never gives two frames alike.
    frame[360 * 2560 + 2 * 330] ^= 1;
    const auto stamp = static_cast<int64_t>((clock + stamp_offset) * 1e6);
    CapturedFrame f{0, frame.data(), frame.size(), 2560, ++sequence, stamp, -1};
    Core().OnFrame(f, clock, {moving, true});
    std::this_thread::sleep_for(pause);
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_s);
    while (std::chrono::steady_clock::now() < until) {
      clock += 0.0005;
      if (Core().Poll(clock, camera, report) && report.reason == SightReason::kNone) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  test::TempDir tmp;
  Scene scene;
  ObstacleConfig config;
  StereoStatus camera;
  double clock = 50.0;
  uint32_t sequence = 0;
  // Real time from a frame to the first look for its report.
  std::chrono::milliseconds pause{0};
  std::vector<uint8_t> frame;
  std::unique_ptr<ObstacleCore> core;
};

TEST(ObstacleCore, NotSetUpSaysWhatIsMissing) {
  CoreRig no_mount;
  no_mount.config.have_mount = false;
  EXPECT_FALSE(no_mount.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(no_mount.Core().Poll(1.0, no_mount.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "no mount");

  CoreRig no_calibration;
  no_calibration.config.calibration_path = no_calibration.tmp.Path() + "/none.txt";
  EXPECT_FALSE(no_calibration.Core().Load());
  ASSERT_TRUE(no_calibration.Core().Poll(1.0, no_calibration.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_NE(report.detail.find("calibration"), std::string::npos);

  CoreRig no_factory;
  no_factory.config.calibration_path = no_factory.tmp.Path() + "/none.txt";
  no_factory.config.factory_calibration_path = no_factory.tmp.Path() + "/none.bin";
  EXPECT_FALSE(no_factory.Core().Load());
  ASSERT_TRUE(no_factory.Core().Poll(1.0, no_factory.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_NE(report.detail.find("none.txt missing, factory calibration: "), std::string::npos) << report.detail;
  EXPECT_NE(report.detail.find("none.bin missing"), std::string::npos) << report.detail;

  CoreRig wrong_factory;
  wrong_factory.config.calibration_path = wrong_factory.tmp.Path() + "/none.txt";
  wrong_factory.config.factory_calibration_path = wrong_factory.tmp.Write("f.bin", test::FactoryBlock(0));
  EXPECT_FALSE(wrong_factory.Core().Load());
  ASSERT_TRUE(wrong_factory.Core().Poll(1.0, wrong_factory.camera, report));
  EXPECT_NE(report.detail.find("no calibration block"), std::string::npos) << report.detail;

  // A file of the owner that does not read is never passed over for the block.
  CoreRig broken_file;
  broken_file.config.calibration_path = broken_file.tmp.Write("c.txt", "size 640 480\n");
  broken_file.config.factory_calibration_path = broken_file.tmp.Write("f.bin", test::FactoryBlock());
  EXPECT_FALSE(broken_file.Core().Load());
  ASSERT_TRUE(broken_file.Core().Poll(1.0, broken_file.camera, report));
  EXPECT_NE(report.detail.find("c.txt"), std::string::npos) << report.detail;

  CoreRig no_model;
  no_model.config.model_path = no_model.tmp.Path() + "/none.rknn";
  EXPECT_FALSE(no_model.Core().Load());
  ASSERT_TRUE(no_model.Core().Poll(1.0, no_model.camera, report));
  EXPECT_NE(report.detail.find("model"), std::string::npos);

  CoreRig from_platform;
  from_platform.config.not_set_up = "no wheel_radius";
  EXPECT_FALSE(from_platform.Core().Load());

  // Looking at the sky the camera sees no ground.
  CoreRig up;
  up.config.mount.pitch = -0.8;
  EXPECT_FALSE(up.Core().Load());

  // Class lists that do not fit the model: a person could count as an object.
  CoreRig wrong_class;
  wrong_class.config.kinds.animal = {"dog", "hedgehog"};
  EXPECT_FALSE(wrong_class.Core().Load());
  ASSERT_TRUE(wrong_class.Core().Poll(1.0, wrong_class.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_NE(report.detail.find("hedgehog"), std::string::npos);

  CoreRig misspelt_person;
  misspelt_person.config.kinds.person = {"Person"};
  EXPECT_FALSE(misspelt_person.Core().Load());

  CoreRig no_person;
  no_person.config.kinds.person.clear();
  EXPECT_FALSE(no_person.Core().Load());
  ASSERT_TRUE(no_person.Core().Poll(1.0, no_person.camera, report));
  EXPECT_NE(report.detail.find("kind_person"), std::string::npos);

  CoreRig person_height;
  person_height.config.known_height = {{"person", 1.7}};
  EXPECT_FALSE(person_height.Core().Load());

  CoreRig unknown_height;
  unknown_height.config.known_height = {{"brick", 0.1}};
  EXPECT_FALSE(unknown_height.Core().Load());
}

TEST(ObstacleCore, KindsFromThePlatformLists) {
  CoreRig rig;
  EXPECT_EQ(rig.Core().KindOf("person"), ObstacleKind::kPerson);
  EXPECT_EQ(rig.Core().KindOf("cat"), ObstacleKind::kAnimal);
  EXPECT_EQ(rig.Core().KindOf("manhole"), ObstacleKind::kIgnore);
  EXPECT_EQ(rig.Core().KindOf("stone"), ObstacleKind::kObject);
  EXPECT_EQ(rig.Core().KindOf("anything else"), ObstacleKind::kObject);
}

TEST(ObstacleCore, FindsAThingOnTheGroundWithItsSpread) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig rig(HitFor(BoxOf(scene, block), 0));
  rig.scene = scene;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_DOUBLE_EQ(report.taken, 50.0);
  ASSERT_EQ(report.obstacles.size(), 1U);
  const FoundObstacle& o = report.obstacles[0];
  EXPECT_EQ(o.kind, ObstacleKind::kPerson);
  EXPECT_EQ(o.class_name, "person");
  EXPECT_NEAR(o.score, 0.9, 0.01);
  EXPECT_EQ(o.from, PositionFrom::kBoth);
  // The face at 1.5 m, its footprint 0.15 behind; the box of the model is a few pixels off.
  EXPECT_GT(o.spot.x, 1.35);
  EXPECT_LT(o.spot.x, 1.8);
  EXPECT_NEAR(o.spot.y, 0.0, 0.08);
  EXPECT_GT(o.spot.cov_xx, 0.0);
  EXPECT_GT(o.spot.cov_yy, 0.0);
  EXPECT_LT(std::sqrt(o.spot.cov_xx), 0.3);
  EXPECT_FALSE(o.cut_bottom);
  // The view: ahead, about 86 degrees, from the lower edge of the image on.
  EXPECT_GT(report.view.angle_left, 0.6);
  EXPECT_LT(report.view.angle_right, -0.6);
  EXPECT_GT(report.view.range_min, 0.1);
  EXPECT_DOUBLE_EQ(report.view.range_max, 3.0);
  EXPECT_EQ(rig.Core().Status().analyses, 1U);
  EXPECT_NE(rig.Core().Status().last.find("person 0.9"), std::string::npos);
}

// An own YOLOX model takes the left eye as it is, 640 x 480 without bars; the box maps back one to one.
TEST(ObstacleCore, FindsAThingWithALandscapeYoloxModel) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig rig("yolox\ninput 480 640 3\n" + HitFor(BoxOf(scene, block), 1, 0.8, true));
  rig.scene = scene;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_EQ(report.obstacles.size(), 1U);
  const FoundObstacle& o = report.obstacles[0];
  EXPECT_EQ(o.class_name, "dog");
  EXPECT_NEAR(o.score, 0.8, 0.01);
  EXPECT_GT(o.spot.x, 1.35);
  EXPECT_LT(o.spot.x, 1.8);
  // Placed upright with bars, the same model pixels would land 140 lines lower and a third wider.
  EXPECT_NEAR(o.spot.y, 0.0, 0.08);
}

// Leaves out the hits of a class of the stand-in model while it lives; the model has to be loaded.
class HiddenClass {
 public:
  explicit HiddenClass(int cls) {
    Set(cls);
  }
  ~HiddenClass() {
    Set(-1);
  }
  HiddenClass(const HiddenClass&) = delete;
  HiddenClass& operator=(const HiddenClass&) = delete;
  static void Set(int cls) {
    const auto hide = test::Hook<void (*)(int)>("fake_hide_class");
    ASSERT_NE(hide, nullptr);
    hide(cls);
  }
};

// The own model beside the vendor's on a scene with one block, both on the stand-in runtime.
struct ShadowRig {
  explicit ShadowRig(const std::string& own_model) : ShadowRig(own_model, HitFor(BoxOf(Stage(), kBlock), 0)) {}
  ShadowRig(const std::string& own_model, const std::string& vendor_model) : rig(vendor_model) {
    rig.scene = Stage();
    ShadowConfig& own = rig.config.shadow;
    own.model_path = rig.tmp.Write("own.rknn", "yolox\nclasses 3\ninput 480 640 3\n" + own_model);
    own.labels_path = rig.tmp.Write("own.txt", "person\nbird\nball\n");
    own.kinds.person = {"person"};
    own.kinds.animal = {"bird"};
    own.photos.dir = photos.Path();
    own.photos.max_bytes = 1 << 20;
  }
  static Scene Stage() {
    Scene scene;
    scene.blocks = {kBlock};
    return scene;
  }
  // Frames until `until` holds for the lines so far, at most 30; every report is the vendor's person.
  std::vector<std::string> Run(const std::function<bool(const std::vector<std::string>&)>& until) {
    std::vector<std::string> lines;
    for (int i = 0; i < 30 && !until(lines); ++i) {
      ObstacleReport report;
      EXPECT_TRUE(rig.Analyse(report));
      EXPECT_EQ(report.obstacles.size(), 1U);
      if (!report.obstacles.empty()) {
        EXPECT_EQ(report.obstacles[0].class_name, "person");
      }
      for (std::string& line : rig.Core().TakeShadowLines()) lines.push_back(std::move(line));
      rig.clock += 0.25;
    }
    return lines;
  }

  // The own model counts; frames until it runs, then the report of one more.
  ObstacleReport Both() {
    rig.config.shadow.counts = true;
    EXPECT_TRUE(rig.Core().Load());
    for (int i = 0; i < 30 && !HasLine(rig.Core().TakeShadowLines(), "beside the obstacles"); ++i) Next();
    return Next();
  }
  ObstacleReport Next() {
    ObstacleReport report;
    rig.clock += 0.25;
    EXPECT_TRUE(rig.Analyse(report));
    return report;
  }
  // A frame to the core and no look for its report.
  void Frame() {
    rig.frame[360 * 2560 + 2 * 330] ^= 1;
    const CapturedFrame f{0, rig.frame.data(), rig.frame.size(), 2560, ++rig.sequence,
                          static_cast<int64_t>(rig.clock * 1e6), -1};
    rig.Core().OnFrame(f, rig.clock, {false, true});
  }
  static bool HasLine(const std::vector<std::string>& lines, const std::string& part) {
    return std::any_of(lines.begin(), lines.end(),
                       [&part](const auto& l) { return l.find(part) != std::string::npos; });
  }
  // A hit of the own model on the block, its box moved by dx and cut to `share` of its height from the top.
  static std::string OwnHit(int cls, double score = 0.7, double dx = 0.0, double share = 1.0) {
    PixelBox box = BoxOf(Stage(), kBlock);
    box.x1 += dx;
    box.x2 += dx;
    box.y2 = box.y1 + share * (box.y2 - box.y1);
    return HitFor(box, cls, score, true);
  }

  static constexpr Block kBlock{1.5, 1.8, -0.15, 0.15, 0.4};
  test::TempDir photos;
  CoreRig rig;
};

bool HasLine(const std::vector<std::string>& lines, const std::string& part) {
  return ShadowRig::HasLine(lines, part);
}

// Where only one model sees a kind: a line and a photo with both findings; the reports stay the vendor's.
TEST(ObstacleCore, TheOwnModelBesideTellsWhereTheModelsDiffer) {
  ShadowRig s(HitFor(BoxOf(ShadowRig::Stage(), ShadowRig::kBlock), 2, 0.7, true));
  ASSERT_TRUE(s.rig.Core().Load());
  const auto lines = s.Run([](const auto& l) { return HasLine(l, "differently"); });
  ASSERT_TRUE(HasLine(lines, "own.rknn beside the obstacles, 3 classes, input 640x480")) << lines.size();
  EXPECT_TRUE(HasLine(lines, "Own model sees person, object differently: vendor person 0.")) << lines.back();
  EXPECT_TRUE(HasLine(lines, ", own ball 0.7")) << lines.back();
  std::vector<std::string> texts;
  for (const auto& entry : std::filesystem::directory_iterator(s.photos.Path())) {
    if (entry.path().extension() != ".txt") continue;
    std::ifstream in(entry.path());
    texts.emplace_back(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  ASSERT_EQ(texts.size(), 1U);
  EXPECT_EQ(texts[0].rfind("vendor: person 0.", 0), 0U) << texts[0];
  EXPECT_NE(texts[0].find("own: ball 0.7"), std::string::npos) << texts[0];
}

// An own model that cannot open, fails or hangs turns itself off; the obstacles go on as before.
TEST(ObstacleCore, AnOwnModelInTroubleLeavesTheObstaclesAlone) {
  for (const std::string trouble : {"fail_init\n", "fail_run\n", "run_ms 3000\n"}) {
    ShadowRig s(trouble);
    s.rig.config.shadow.hang_s = 0.3;
    ASSERT_TRUE(s.rig.Core().Load()) << trouble;
    const auto lines = s.Run([](const auto& l) { return HasLine(l, "Own model off: "); });
    EXPECT_TRUE(HasLine(lines, "Own model off: ")) << trouble;
    EXPECT_FALSE(HasLine(lines, "differently")) << trouble;
  }
}

// A person or an animal only the own model sees is an obstacle where it counts, and only there; its objects never are.
TEST(BothModels, ThePersonsAndAnimalsOfTheOwnOneCount) {
  for (const int cls : {0, 1, 2}) {
    ShadowRig s(ShadowRig::OwnHit(cls), "");
    const ObstacleReport report = s.Both();
    EXPECT_EQ(report.person, cls == 0);
    if (cls == 2) {
      EXPECT_TRUE(report.obstacles.empty());
      continue;
    }
    ASSERT_EQ(report.obstacles.size(), 1U) << cls;
    const FoundObstacle& o = report.obstacles[0];
    EXPECT_EQ(o.kind, cls == 0 ? ObstacleKind::kPerson : ObstacleKind::kAnimal);
    EXPECT_EQ(o.class_name, cls == 0 ? "person" : "bird");
    EXPECT_NEAR(o.score, 0.7, 0.01);
    EXPECT_EQ(o.from, PositionFrom::kBoth);
    EXPECT_GT(o.spot.x, 1.35);
    EXPECT_LT(o.spot.x, 1.8);
    EXPECT_NE(s.rig.Core().Status().last.find("own " + o.class_name + " 0.7"), std::string::npos);
  }
  // The own result is there before the first look for the report.
  ShadowRig only_tells(ShadowRig::OwnHit(0), "");
  only_tells.rig.pause = 50ms;
  ASSERT_TRUE(only_tells.rig.Core().Load());
  bool told = false;
  for (int i = 0; i < 30 && !told; ++i) {
    const ObstacleReport report = only_tells.Next();
    EXPECT_TRUE(report.obstacles.empty());
    EXPECT_FALSE(report.person);
    told = HasLine(only_tells.rig.Core().TakeShadowLines(), "sees person differently");
  }
  EXPECT_TRUE(told);
}

// One person both see is one obstacle with the higher score of the two; another one beside them is a second.
TEST(BothModels, OnePersonOfBothIsOneObstacle) {
  for (const double score : {0.6, 0.98}) {
    ShadowRig s(ShadowRig::OwnHit(0, score));
    const ObstacleReport report = s.Both();
    ASSERT_EQ(report.obstacles.size(), 1U) << score;
    EXPECT_NEAR(report.obstacles[0].score, std::max(score, 0.9), 0.01);
    EXPECT_TRUE(report.unplaced.empty());
  }
  ShadowRig apart(ShadowRig::OwnHit(0, 0.6, 150.0));
  EXPECT_EQ(apart.Both().obstacles.size(), 2U);
  // The animal of the one is not the person of the other.
  ShadowRig other(ShadowRig::OwnHit(1, 0.6));
  EXPECT_EQ(other.Both().obstacles.size(), 2U);
}

// Of two places for one thing the nearer counts, whichever model it is from.
TEST(BothModels, TheNearerPlaceOfTheTwoCounts) {
  FoundObstacle main;
  main.kind = ObstacleKind::kPerson;
  main.class_name = "person";
  main.score = 0.4;
  main.spot.x = 1.5;
  main.radius = 0.3;
  main.box = {100, 100, 200, 300};
  FoundObstacle second = main;
  second.score = 0.6;
  second.spot.x = 1.2;
  second.radius = 0.1;
  second.box = {120, 200, 180, 300};
  for (const bool swapped : {false, true}) {
    std::vector<FoundObstacle> obstacles{swapped ? second : main};
    ASSERT_TRUE(ObstacleCore::SameThing(swapped ? main : second, 1, obstacles));
    ASSERT_EQ(obstacles.size(), 1U);
    EXPECT_DOUBLE_EQ(obstacles[0].spot.x, 1.2);
    EXPECT_DOUBLE_EQ(obstacles[0].score, 0.6);
    EXPECT_DOUBLE_EQ(obstacles[0].radius, 0.3);
  }
  std::vector<FoundObstacle> obstacles{main};
  // One behind the other in the same box are two.
  second.spot.x = 1.0;
  EXPECT_FALSE(ObstacleCore::SameThing(second, 1, obstacles));
  EXPECT_DOUBLE_EQ(obstacles[0].spot.x, 1.5);
  // Only the obstacles of the main model are asked.
  second.spot.x = 1.5;
  EXPECT_FALSE(ObstacleCore::SameThing(second, 0, obstacles));
}

// The report waits for an own model that takes a little longer, not for one that hangs. What that one saw last is not
// seen free meanwhile, until it is off and the vendor's goes on alone.
TEST(BothModels, TheReportWaitsForTheOwnOneOnlyShortly) {
  ShadowRig slower("run_ms 40\n" + ShadowRig::OwnHit(0), "");
  slower.rig.config.shadow.wait_s = 1.0;
  slower.rig.config.late_s = 2.0;
  EXPECT_EQ(slower.Both().obstacles.size(), 1U);
  EXPECT_EQ(slower.Next().obstacles.size(), 1U);

  // The first run is quick, the second hangs.
  ShadowRig s("run_ms 3000\nslow_every 2\n" + ShadowRig::OwnHit(0), "");
  s.rig.config.shadow.hang_s = 0.7;
  s.rig.config.shadow.wait_s = 0.05;
  s.rig.config.late_s = 2.0;
  ObstacleReport report = s.Both();
  for (int i = 0; i < 3 && !report.obstacles.empty(); ++i) report = s.Next();
  ASSERT_TRUE(report.obstacles.empty());
  EXPECT_LT(s.rig.clock - report.taken, 0.2);
  ASSERT_EQ(report.unplaced.size(), 1U);
  EXPECT_EQ(report.unplaced[0].kind, ObstacleKind::kPerson);
  EXPECT_GT(report.unplaced[0].angle_left, 0.0);
  EXPECT_LT(report.unplaced[0].angle_right, 0.0);
  // No photo either that could show it.
  EXPECT_TRUE(report.person);
  EXPECT_TRUE(s.rig.Core().Status().second_off.empty());
  for (int i = 0; i < 6 && s.rig.Core().Status().second_off.empty(); ++i) report = s.Next();
  EXPECT_NE(s.rig.Core().Status().second_off.find("no result after"), std::string::npos);
  report = s.Next();
  EXPECT_TRUE(report.unplaced.empty());
  EXPECT_FALSE(report.person);
}

// Too far to be told once, too far to be told again by a frame the own model has not looked at.
TEST(BothModels, APersonTooFarIsNotToldAfterwardsEither) {
  Scene scene;
  Point2 foot;
  ASSERT_TRUE(scene.Project({scene.mount.x + 6.0, 0.0, scene.ground_z}, foot));
  const PixelBox far{foot.x - 15.0, foot.y - 60.0, foot.x + 15.0, foot.y};
  ShadowRig s("run_ms 3000\nslow_every 2\n" + HitFor(far, 0, 0.7, true), "");
  s.rig.scene = scene;
  s.rig.config.shadow.hang_s = 0.7;
  s.rig.config.shadow.wait_s = 0.05;
  s.rig.config.late_s = 2.0;
  ObstacleReport report = s.Both();
  for (int i = 0; i < 3 && !report.person; ++i) report = s.Next();
  int told = 0;
  while (s.rig.Core().Status().second_off.empty() && told < 10) {
    EXPECT_TRUE(report.person);
    EXPECT_TRUE(report.obstacles.empty());
    EXPECT_TRUE(report.unplaced.empty());
    ++told;
    report = s.Next();
  }
  // The one it saw it in and at least one it was not ready for.
  EXPECT_GE(told, 2);
  EXPECT_LT(told, 10);
}

// Gone in a frame the own model has looked at: the next one it is not ready for tells nothing of it.
TEST(BothModels, APersonGoneIsNotToldAfterwards) {
  ShadowRig s("run_ms 3000\nslow_every 4\n" + ShadowRig::OwnHit(0), "");
  s.rig.config.shadow.hang_s = 0.7;
  s.rig.config.shadow.wait_s = 0.05;
  s.rig.config.late_s = 2.0;
  ObstacleReport report = s.Both();
  for (int i = 0; i < 3 && !report.person; ++i) report = s.Next();
  ASSERT_TRUE(report.person);
  const HiddenClass gone(0);
  report = s.Next();
  int told = 0;
  while (s.rig.Core().Status().second_off.empty() && told < 10) {
    EXPECT_FALSE(report.person);
    EXPECT_TRUE(report.unplaced.empty());
    ++told;
    report = s.Next();
  }
  EXPECT_GE(told, 2);
  EXPECT_LT(told, 10);
}

// However long the wait may last, the camera never counts as without sight for it.
TEST(BothModels, TheWaitNeverTakesTheSight) {
  ShadowRig s("run_ms 3000\nslow_every 2\n" + ShadowRig::OwnHit(0));
  s.rig.config.shadow.wait_s = 5.0;
  s.Both();
  int reports = 0;
  // Frames as the camera gives them, for 1.2 s of the clock; the own model hangs at the first it gets.
  for (int i = 0; i < 40; ++i) {
    s.Frame();
    std::this_thread::sleep_for(20ms);
    s.rig.clock += 0.03;
    ObstacleReport report;
    if (!s.rig.Core().Poll(s.rig.clock, s.rig.camera, report)) continue;
    ASSERT_EQ(report.reason, SightReason::kNone) << report.detail;
    EXPECT_EQ(report.obstacles.size(), 1U);
    ++reports;
  }
  EXPECT_GE(reports, 3);
}

// A frame that comes while the report waits for the own model is not taken: the report is about its own frame.
TEST(BothModels, AFrameMeanwhileDoesNotTakeThePlaceOfTheOneWaitedFor) {
  ShadowRig s("run_ms 300\n" + ShadowRig::OwnHit(0), "");
  s.rig.config.shadow.wait_s = 5.0;
  s.rig.config.late_s = 5.0;
  ASSERT_EQ(s.Both().obstacles.size(), 1U);
  s.rig.clock += 0.25;
  const double taken = s.rig.clock;
  s.Frame();
  std::this_thread::sleep_for(150ms);
  ObstacleReport report;
  EXPECT_FALSE(s.rig.Core().Poll(s.rig.clock, s.rig.camera, report));
  s.rig.clock += 0.25;
  s.Frame();
  bool told = false;
  for (int i = 0; i < 300 && !told; ++i) {
    std::this_thread::sleep_for(10ms);
    told = s.rig.Core().Poll(s.rig.clock, s.rig.camera, report);
  }
  ASSERT_TRUE(told);
  EXPECT_NEAR(report.taken, taken, 1e-5);
  EXPECT_EQ(report.obstacles.size(), 1U);
}

// The camera as it sits on the first Tron, with the shapes on and a thing on the ground.
struct ShapeRig : CoreRig {
  explicit ShapeRig(const std::string& hits = "") : CoreRig(hits) {
    scene = Stage();
    static const std::vector<uint8_t> drawn = scene.Render();
    frame = drawn;
    config.mount = scene.mount;
    config.find_shapes = true;
  }
  static Scene Stage() {
    Scene s;
    s.mount = {0.4726, 0.0307, 0.1394, 0.00087, 0.02862, 0.00436};
    s.cell = 0.02;
    s.scales = true;
    s.blocks = {kThing};
    return s;
  }
  // The thing seen by the model.
  static std::string Hit(int cls) {
    return HitFor(BoxOf(Stage(), kThing), cls);
  }
  // The next report with the ground checked, however long this machine takes for the shapes.
  bool Look(ObstacleReport& report) {
    static std::chrono::milliseconds enough = 25ms;
    for (; enough < 20s; enough *= 2) {
      pause = enough;
      if (!Analyse(report)) return false;
      if (report.shape_range > 0.0) return true;
      clock += 0.25;
    }
    return false;
  }

  static constexpr Block kThing{1.5, 1.8, -0.1, 0.1, 0.25};
};

TEST(ShapeReport, WhatStandsOutWithoutANameIsTold) {
  ShapeRig rig;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Look(report));
  EXPECT_TRUE(report.obstacles.empty());
  ASSERT_EQ(report.shapes.size(), 1U);
  EXPECT_NEAR(report.shapes[0].range, 1.5 - rig.scene.mount.x, 0.05);
  EXPECT_NEAR(report.shapes[0].height, 0.25, 0.03);
  EXPECT_GT(report.shape_range, 1.0);
  EXPECT_LE(report.shape_range, rig.config.shape.range_max);
  EXPECT_EQ(rig.Core().Status().shape.rfind("1, the nearest at 1.0 m, ground to ", 0), 0U) << rig.Core().Status().shape;

  // Off, the ground counts as not checked.
  ShapeRig off;
  off.config.find_shapes = false;
  ASSERT_TRUE(off.Core().Load());
  ASSERT_TRUE(off.Analyse(report));
  EXPECT_TRUE(report.shapes.empty());
  EXPECT_DOUBLE_EQ(report.shape_range, 0.0);
  EXPECT_TRUE(off.Core().Status().shape.empty());
}

TEST(ShapeReport, WhatHasANameIsNotToldAsAShapeToo) {
  // A stone, and a manhole, which the platform ignores.
  for (const int cls : {4, 3}) {
    ShapeRig rig(ShapeRig::Hit(cls));
    ASSERT_TRUE(rig.Core().Load());
    ObstacleReport report;
    ASSERT_TRUE(rig.Look(report));
    EXPECT_EQ(report.obstacles.size(), cls == 4 ? 1U : 0U);
    EXPECT_TRUE(report.shapes.empty()) << cls;
    EXPECT_GT(report.shape_range, 1.0);
  }
  // A box over a small part of it names another thing.
  const Scene scene = ShapeRig::Stage();
  PixelBox part = BoxOf(scene, ShapeRig::kThing);
  part.x2 = part.x1 + 0.3 * (part.x2 - part.x1);
  ShapeRig beside(HitFor(part, 4));
  ASSERT_TRUE(beside.Core().Load());
  ObstacleReport both;
  ASSERT_TRUE(beside.Look(both));
  EXPECT_EQ(both.obstacles.size(), 1U);
  EXPECT_EQ(both.shapes.size(), 1U);
  // Something in front of a person, most of it inside the box of the person.
  const Block person{2.6, 2.9, -0.3, 0.3, 0.7};
  const Block toy{1.5, 1.6, 0.06, 0.14, 0.4};
  ShapeRig rig(HitFor(BoxOf(scene, person), 0));
  rig.scene.blocks = {person, toy};
  rig.frame = rig.scene.Render();
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Look(report));
  ASSERT_EQ(report.obstacles.size(), 1U);
  EXPECT_GT(report.obstacles[0].spot.x, 2.3);
  ASSERT_EQ(report.shapes.size(), 1U);
  EXPECT_NEAR(report.shapes[0].range, 1.5 - rig.scene.mount.x, 0.05);
}

// The model is faster than the shapes: its report goes out without them, as not checked.
TEST(ShapeReport, DoesNotWaitForTheShapes) {
  ShapeRig rig(ShapeRig::Hit(0));
  ASSERT_TRUE(rig.Core().Load());
  uint64_t late = 0;
  for (int i = 0; i < 5; i++) {
    ObstacleReport report;
    ASSERT_TRUE(rig.Analyse(report));
    ASSERT_EQ(report.obstacles.size(), 1U);
    if (rig.Core().Status().late > late) {
      EXPECT_DOUBLE_EQ(report.shape_range, 0.0);
      EXPECT_TRUE(report.shapes.empty());
    } else {
      EXPECT_GT(report.shape_range, 0.0);
    }
    late = rig.Core().Status().late;
    rig.clock += 0.25;
  }
}

TEST(ShapeReport, WithoutTheShapesTheObstaclesGoOn) {
  ShapeRig rig(ShapeRig::Hit(0));
  // Nearer than the lower edge of the image.
  rig.config.shape.range_max = 0.2;
  ASSERT_TRUE(rig.Core().Load());
  EXPECT_EQ(rig.Core().Status().shape.rfind("off: ", 0), 0U) << rig.Core().Status().shape;
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_EQ(report.obstacles.size(), 1U);
  EXPECT_DOUBLE_EQ(report.shape_range, 0.0);
}

TEST(ObstacleCore, TheFileOfTheOwnerGoesBeforeTheFactoryBlock) {
  CoreRig rig;
  rig.config.factory_calibration_path = rig.tmp.Write("f.bin", test::FactoryBlock());
  ASSERT_TRUE(rig.Core().Load());
  EXPECT_EQ(rig.Core().Status().calibration, rig.config.calibration_path);
}

TEST(ObstacleCore, FindsAThingWithTheFactoryCalibration) {
  Scene scene;
  test::TempDir blocks;
  const std::string factory = blocks.Write("f.bin", test::FactoryBlock());
  std::string error;
  ASSERT_TRUE(ReadFactoryCalibration(factory, scene.calibration, error)) << error;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig rig(HitFor(BoxOf(scene, block), 0));
  rig.scene = scene;
  rig.config.calibration_path = rig.tmp.Path() + "/none.txt";
  rig.config.factory_calibration_path = factory;
  ASSERT_TRUE(rig.Core().Load());
  EXPECT_EQ(rig.Core().Status().calibration, "factory " + factory);
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_EQ(report.obstacles.size(), 1U);
  const FoundObstacle& o = report.obstacles[0];
  EXPECT_EQ(o.from, PositionFrom::kBoth);
  EXPECT_GT(o.spot.x, 1.35);
  EXPECT_LT(o.spot.x, 1.8);
  EXPECT_NEAR(o.spot.y, 0.0, 0.08);
}

TEST(ObstacleCore, IgnoredClassesAreLeftOut) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.1};
  scene.blocks = {block};
  CoreRig rig(HitFor(BoxOf(scene, block), 3));
  rig.scene = scene;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  EXPECT_EQ(rig.Core().Status().last, "none");
}

// The size probe moves an object far out with a spread that still holds the depth of the stereo; the point under the
// box stays in charge, so the thing ends up no farther than where it stands.
TEST(ObstacleCore, TheSizeProbeLeavesTheGroundInCharge) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig sized(HitFor(BoxOf(scene, block), 4));
  sized.scene = scene;
  // A stone of 1.7 m whose box is only 0.4 m high would be far away by its size.
  sized.config.known_height = {{"stone", 1.7}};
  ASSERT_TRUE(sized.Core().Load());
  ObstacleReport with_size;
  ASSERT_TRUE(sized.Analyse(with_size));
  ASSERT_EQ(with_size.obstacles.size(), 1U);
  EXPECT_LT(with_size.obstacles[0].spot.x, block.near + 0.5 * (block.left - block.right) + 0.08);
  EXPECT_GT(with_size.obstacles[0].spot.x, block.near - 0.1);
}

// A person the model sees above the horizon, on a sky without texture: neither the ground nor stereo places it. It is
// no obstacle, but it is told with its directions, so that a track there is not seen free.
TEST(ObstacleCore, APersonWithoutAPlaceIsToldByItsDirections) {
  CoreRig rig(HitFor({250.0, 20.0, 330.0, 90.0}, 0));
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  ASSERT_EQ(report.unplaced.size(), 1U);
  const UnplacedSight& u = report.unplaced[0];
  EXPECT_EQ(u.kind, ObstacleKind::kPerson);
  // The box from 69 px left to 11 px right of the middle of the image.
  EXPECT_GT(u.angle_left, 0.08);
  EXPECT_LT(u.angle_left, 0.30);
  EXPECT_LT(u.angle_right, 0.0);
  EXPECT_GT(u.angle_right, -0.12);
  EXPECT_GE(report.view.angle_left, u.angle_left);
  EXPECT_LE(report.view.angle_right, u.angle_right);
  EXPECT_EQ(rig.Core().Status().unplaced, 1U);
  EXPECT_NE(rig.Core().Status().last.find("person 0.90 without a place"), std::string::npos);
}

TEST(ObstacleCore, AnAnimalWithoutAPlaceIsToldAnObjectIsNot) {
  CoreRig rig(HitFor({250.0, 20.0, 330.0, 90.0}, 1) + HitFor({450.0, 20.0, 530.0, 90.0}, 4));
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  ASSERT_EQ(report.unplaced.size(), 1U);
  EXPECT_EQ(report.unplaced[0].kind, ObstacleKind::kAnimal);
  EXPECT_EQ(rig.Core().Status().unplaced, 1U);
}

TEST(ObstacleCore, ObjectScoresRiseFromCarefulToRelaxed) {
  constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
  ObstacleConfig config;
  std::string error;
  EXPECT_TRUE(CheckObjectScores(config, error));
  config.object_score = {0.15, kNone, 0.45};
  EXPECT_TRUE(CheckObjectScores(config, error));
  config.object_score = {0.3, kNone, kNone};
  EXPECT_FALSE(CheckObjectScores(config, error));
  EXPECT_EQ(error, "object_score.normal must be above that of careful");
  config.object_score = {kNone, 0.3, 0.3};
  EXPECT_FALSE(CheckObjectScores(config, error));
  EXPECT_EQ(error, "object_score.relaxed must be above that of normal");
  config.object_score = {kNone, kNone, 1.0};
  EXPECT_FALSE(CheckObjectScores(config, error));
  EXPECT_EQ(error, "object_score.relaxed must lie between 0 and 1");
  config.object_score = {0.0, kNone, kNone};
  EXPECT_FALSE(CheckObjectScores(config, error));

  CoreRig rig;
  rig.config.object_score = {0.3, kNone, kNone};
  EXPECT_FALSE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Core().Poll(1.0, rig.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "object_score.normal must be above that of careful");
}

// The level moves the score an object needs; a person needs score_threshold at every level.
TEST(ObstacleCore, TheSensitivityMovesTheScoreOfObjectsOnly) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  const auto found = [&](int cls, double score, const std::string& level) {
    CoreRig rig(HitFor(BoxOf(scene, block), cls, score));
    rig.scene = scene;
    rig.config.object_score = {0.18, std::numeric_limits<double>::quiet_NaN(), 0.4};
    EXPECT_TRUE(rig.Core().Load());
    rig.Core().SetSensitivity(level);
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_TRUE(report.unplaced.empty());
    return report.obstacles.size();
  };
  EXPECT_EQ(found(4, 0.3, "careful"), 1U);
  EXPECT_EQ(found(4, 0.3, "normal"), 1U);
  EXPECT_EQ(found(4, 0.3, "relaxed"), 0U);
  EXPECT_EQ(found(4, 0.22, "careful"), 1U);
  EXPECT_EQ(found(4, 0.22, "normal"), 0U);
  // Unknown names are normal.
  EXPECT_EQ(found(4, 0.22, "very careful"), 0U);
  EXPECT_EQ(found(0, 0.22, "careful"), 0U);
  EXPECT_EQ(found(1, 0.22, "careful"), 0U);
  EXPECT_EQ(found(0, 0.3, "relaxed"), 1U);
  EXPECT_EQ(found(1, 0.3, "relaxed"), 1U);
}

TEST(ObstacleCore, ALevelWithoutAScoreIsNormal) {
  CoreRig rig;
  rig.config.object_score[static_cast<size_t>(Sensitivity::kCareful)] = 0.2;
  EXPECT_EQ(rig.Core().SetSensitivity("careful"), Sensitivity::kCareful);
  EXPECT_EQ(rig.Core().SetSensitivity("relaxed"), Sensitivity::kNormal);
  EXPECT_EQ(rig.Core().SetSensitivity(""), Sensitivity::kNormal);
  EXPECT_EQ(rig.Core().SetSensitivity("Careful"), Sensitivity::kNormal);
}

// Beyond range_max it is no obstacle and keeps no track; the report says that there is one, for the photos.
TEST(ObstacleCore, APersonTooFarIsNotTold) {
  Scene scene;
  Point2 foot;
  ASSERT_TRUE(scene.Project({scene.mount.x + 6.0, 0.0, scene.ground_z}, foot));
  CoreRig rig(HitFor({foot.x - 30.0, foot.y - 100.0, foot.x + 30.0, foot.y}, 0));
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  EXPECT_TRUE(report.unplaced.empty());
  EXPECT_EQ(rig.Core().Status().unplaced, 0U);
  EXPECT_TRUE(report.person);
}

// On ground that is not flat, or with its feet in the grass, the lower edge puts a person that stands near beyond the
// range, and without texture stereo gives no depth: told by its directions where its box is as large as that of a
// small child 2 m away.
TEST(ObstacleCore, APersonTheGroundPutsTooFarIsToldWhereItMayStandNear) {
  Scene level;
  level.mount.pitch = 0.03;
  Point2 foot;
  ASSERT_TRUE(level.Project({level.mount.x + 3.5, 0.0, level.ground_z}, foot));
  const auto told = [&](double height, int cls) {
    CoreRig rig(HitFor({foot.x - 20.0, foot.y - height, foot.x + 20.0, foot.y}, cls));
    rig.scene = level;
    rig.config.mount = level.mount;
    EXPECT_TRUE(rig.Core().Load());
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_TRUE(report.obstacles.empty());
    return report.unplaced;
  };
  // Half the height of the image.
  const std::vector<UnplacedSight> person = told(240.0, 0);
  ASSERT_EQ(person.size(), 1U);
  EXPECT_EQ(person[0].kind, ObstacleKind::kPerson);
  EXPECT_TRUE(told(120.0, 0).empty());
  // An animal is smaller, an object is never told.
  const std::vector<UnplacedSight> animal = told(80.0, 1);
  ASSERT_EQ(animal.size(), 1U);
  EXPECT_EQ(animal[0].kind, ObstacleKind::kAnimal);
  EXPECT_TRUE(told(35.0, 1).empty());
  EXPECT_TRUE(told(240.0, 4).empty());
}

// Within the range as well: a person the ground alone puts beyond 2 m keeps that place and is told by its directions
// too, where its box is large enough to stand nearer.
TEST(ObstacleCore, APersonThatMayStandNearerIsToldBothWays) {
  Scene level;
  level.mount.pitch = 0.03;
  const auto seen = [&](const PixelBox& box, PositionFrom from) {
    CoreRig rig(HitFor(box, 0));
    rig.scene = level;
    rig.config.mount = level.mount;
    EXPECT_TRUE(rig.Core().Load());
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_EQ(report.obstacles.size(), 1U);
    if (!report.obstacles.empty()) {
      EXPECT_EQ(report.obstacles[0].from, from);
    }
    EXPECT_EQ(rig.Core().Status().unplaced, report.unplaced.size());
    return report.unplaced.size();
  };
  const auto high = [&](double range, float height) {
    Point2 foot;
    EXPECT_TRUE(level.Project({level.mount.x + range, 0.0, level.ground_z}, foot));
    const auto x = static_cast<float>(foot.x);
    const auto y = static_cast<float>(foot.y);
    return PixelBox{x - 20.0F, y - height, x + 20.0F, y};
  };
  EXPECT_EQ(seen(high(2.6, 240.0F), PositionFrom::kGround), 1U);
  EXPECT_EQ(seen(high(2.6, 120.0F), PositionFrom::kGround), 0U);
  EXPECT_EQ(seen(high(1.8, 240.0F), PositionFrom::kGround), 0U);
  // With the depth of stereo the place is sure.
  const Block block{level.mount.x + 2.6, level.mount.x + 2.9, -0.3, 0.3, 1.2};
  level.blocks = {block};
  EXPECT_EQ(seen(BoxOf(level, block), PositionFrom::kBoth), 0U);
}

// A lens whose model folds back in the corners of the image, in both eyes.
const FisheyeLens kFolding{446.43, 447.85, 318.99, 232.69, -0.2315, 0.0, 0.0, 0.0};
constexpr char kFoldingCalibration[] =
    "size 640 480\nleft 446.43 447.85 318.99 232.69 -0.2315 0 0 0\n"
    "right 446.43 447.85 318.99 232.69 -0.2315 0 0 0\n"
    "rotation 0.99996 0.00309 0.00856 -0.00312 0.99999 0.00287 -0.00855 -0.00290 0.99996\n"
    "translation -0.06033 0.00015 0.00325\n";

// No ray for the top of a person beyond the range: nobody knows how high it is, so it is told.
TEST(ObstacleCore, APersonWhoseTopHasNoRayMayStandNear) {
  Scene level;
  level.mount.pitch = 0.03;
  level.calibration.left = level.calibration.right = kFolding;
  Point2 foot;
  ASSERT_TRUE(level.Project({level.mount.x + 2.5, 2.4, level.ground_z}, foot));
  Point2 ray;
  ASSERT_FALSE(ToRay(kFolding, {foot.x, 20.0}, ray));
  CoreRig rig(HitFor({foot.x - 14.0, 20.0, foot.x + 14.0, foot.y}, 0));
  rig.scene = level;
  rig.config.mount = level.mount;
  rig.config.calibration_path = rig.tmp.Write("folding.txt", kFoldingCalibration);
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  EXPECT_EQ(report.unplaced.size(), 1U);
}

// The lower left corner of the box has no ray, the middle of its lower edge has one, and that is enough for the place
// on the ground.
TEST(ObstacleCore, TheGroundPlacesABoxWhoseCornerHasNoRay) {
  Point2 ray;
  ASSERT_FALSE(ToRay(kFolding, {5.0, 440.0}, ray));
  ASSERT_TRUE(ToRay(kFolding, {120.0, 440.0}, ray));
  CoreRig rig(HitFor({5.0, 300.0, 235.0, 440.0}, 0));
  rig.scene.calibration.left = kFolding;
  rig.scene.calibration.right = kFolding;
  rig.config.calibration_path = rig.tmp.Write("folding.txt", kFoldingCalibration);
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_EQ(report.obstacles.size(), 1U);
  EXPECT_NE(report.obstacles[0].from, PositionFrom::kStereo);
  EXPECT_GT(report.obstacles[0].radius, 0.0);
  EXPECT_TRUE(report.unplaced.empty());
}

// A result of a frame the driver stamped long ago gives no sight; a stamp ahead counts from the submission.
TEST(ObstacleCore, ResultsOfOldFramesAreDropped) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig rig(HitFor(BoxOf(scene, block), 0));
  rig.scene = scene;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  rig.clock += 0.3;
  EXPECT_FALSE(rig.Analyse(report, false, 0.5, -2.0));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  rig.clock += 0.3;
  EXPECT_TRUE(rig.Analyse(report, false, 3.0, 5.0));
  EXPECT_EQ(report.obstacles.size(), 1U);
}

TEST(ObstacleCore, PhotosOnlyWhenWantedAndAtMostOnceASecond) {
  Scene scene;
  const Block block{1.5, 1.8, -0.15, 0.15, 0.4};
  scene.blocks = {block};
  CoreRig rig(HitFor(BoxOf(scene, block), 1));
  rig.scene = scene;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.photo.jpeg.empty());
  rig.Core().SetPhotosWanted(true);
  rig.Core().SetPhotosPeople(true);
  rig.clock += 0.3;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_FALSE(report.photo.jpeg.empty());
  EXPECT_LE(report.photo.jpeg.size(), 100U * 1024);
  EXPECT_EQ(report.photo.width, 640U);
  EXPECT_EQ(report.photo.height, 480U);
  EXPECT_EQ(report.photo.taken, report.taken);
  rig.clock += 0.3;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.photo.jpeg.empty());
  rig.clock += 1.0;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_FALSE(report.photo.jpeg.empty());
  // Nothing found, no photo.
  CoreRig empty;
  ASSERT_TRUE(empty.Core().Load());
  empty.Core().SetPhotosWanted(true);
  empty.Core().SetPhotosPeople(true);
  ASSERT_TRUE(empty.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  EXPECT_TRUE(report.photo.jpeg.empty());
}

// A thing on the ground (stone) and a person somewhere else in the picture, both seen by the model.
struct PeopleRig {
  explicit PeopleRig(const PixelBox& person) : rig(HitFor(BoxOf(StoneScene(), kBlock), 4) + HitFor(person, 0)) {
    rig.scene = StoneScene();
  }
  static Scene StoneScene() {
    Scene scene;
    scene.blocks = {kBlock};
    return scene;
  }
  // One frame a quarter second after the last; the frame time of a report with a photo and of its photo.
  void Step(bool person, std::vector<double>& persons, std::vector<std::pair<double, double>>& photos) {
    HiddenClass::Set(person ? -1 : 0);
    rig.clock += 0.25;
    ObstacleReport report;
    ASSERT_TRUE(rig.Analyse(report));
    ASSERT_FALSE(report.obstacles.empty());
    if (person) {
      persons.push_back(report.taken);
      seen = report;
    }
    if (!report.photo.jpeg.empty()) photos.emplace_back(report.taken, report.photo.taken);
  }

  static constexpr Block kBlock{1.5, 1.8, -0.15, 0.15, 0.4};
  CoreRig rig;
  // The last report of a frame with the person.
  ObstacleReport seen;
};

// High up beside the thing (no place), beyond the range (too far) and on the thing itself (placed).
std::vector<PixelBox> PersonBoxes() {
  const Scene scene = PeopleRig::StoneScene();
  Point2 far;
  EXPECT_TRUE(scene.Project({scene.mount.x + 6.0, 1.5, scene.ground_z}, far));
  return {{450.0, 20.0, 530.0, 90.0},
          {far.x - 30.0, far.y - 100.0, far.x + 30.0, far.y},
          BoxOf(scene, PeopleRig::kBlock)};
}

// Without photos of persons a photo waits a second after its frame and keeps the time of that frame.
TEST(ObstacleCore, WithoutPersonsAPhotoWaitsASecond) {
  PeopleRig people(PersonBoxes()[0]);
  ASSERT_TRUE(people.rig.Core().Load());
  HiddenClass hidden(0);
  people.rig.Core().SetPhotosWanted(true);
  const double start = people.rig.clock;
  std::vector<double> persons;
  std::vector<std::pair<double, double>> photos;
  for (int i = 0; i < 24; i++) ASSERT_NO_FATAL_FAILURE(people.Step(false, persons, photos));
  // The start counts as without sight.
  ASSERT_GE(photos.size(), 2U);
  EXPECT_GT(photos[0].second, start + 1.0);
  for (const auto& [taken, photo] : photos) {
    EXPECT_GE(taken - photo, 1.0);
    EXPECT_LT(taken - photo, 1.3);
  }
  EXPECT_GE(photos[1].second - photos[0].second, 1.0);
}

// A person a second before or after the frame of a photo, with or without a place: the photo never goes.
TEST(ObstacleCore, NoPhotoWithinASecondOfAPerson) {
  const std::vector<PixelBox> boxes = PersonBoxes();
  for (size_t b = 0; b < boxes.size(); b++) {
    const PixelBox& box = boxes[b];
    SCOPED_TRACE(::testing::Message() << "person box " << b);
    PeopleRig people(box);
    ASSERT_TRUE(people.rig.Core().Load());
    HiddenClass hidden(0);
    people.rig.Core().SetPhotosWanted(true);
    std::vector<double> persons;
    std::vector<std::pair<double, double>> photos;
    // A person in frame 7 comes after the first photo (frame 5) and in frame 18 after another; each holds off the
    // photos of the frames for a second after it.
    for (int i = 0; i < 28; i++) ASSERT_NO_FATAL_FAILURE(people.Step(i == 7 || i == 18, persons, photos));
    ASSERT_EQ(persons.size(), 2U);
    const auto placed = std::count_if(people.seen.obstacles.begin(), people.seen.obstacles.end(),
                                      [](const FoundObstacle& o) { return o.kind == ObstacleKind::kPerson; });
    EXPECT_EQ(people.seen.unplaced.size(), b == 0 ? 1U : 0U);
    EXPECT_EQ(placed, b == 2 ? 1 : 0);
    ASSERT_GE(photos.size(), 2U);
    for (const auto& [taken, photo] : photos) {
      for (const double person : persons) EXPECT_GT(std::abs(photo - person), 1.0) << photo - person;
    }
    // Without them the frame after the start window would have gone.
    EXPECT_GT(photos[0].second, persons[0] + 1.0);
  }
}

// The camera without sight: the photo held is dropped, the next one comes a second after the sight came back.
TEST(ObstacleCore, NoPhotoAroundALossOfSight) {
  PeopleRig people(PersonBoxes()[0]);
  ASSERT_TRUE(people.rig.Core().Load());
  HiddenClass hidden(0);
  people.rig.Core().SetPhotosWanted(true);
  std::vector<double> persons;
  std::vector<std::pair<double, double>> photos;
  for (int i = 0; i < 7; i++) ASSERT_NO_FATAL_FAILURE(people.Step(false, persons, photos));
  ASSERT_TRUE(photos.empty());
  people.rig.camera.capturing = false;
  people.rig.clock += 0.25;
  ObstacleReport report;
  ASSERT_TRUE(people.rig.Core().Poll(people.rig.clock, people.rig.camera, report));
  ASSERT_NE(report.reason, SightReason::kNone);
  const double blind = people.rig.clock;
  people.rig.camera.capturing = true;
  for (int i = 0; i < 20; i++) ASSERT_NO_FATAL_FAILURE(people.Step(false, persons, photos));
  ASSERT_FALSE(photos.empty());
  for (const auto& [taken, photo] : photos) EXPECT_GT(photo - blind, 1.0);
}

// With photos of persons wanted, a photo of a person goes at once as before.
TEST(ObstacleCore, WithPhotosOfPersonsAPhotoGoesAtOnce) {
  PeopleRig people(PersonBoxes()[0]);
  ASSERT_TRUE(people.rig.Core().Load());
  people.rig.Core().SetPhotosWanted(true);
  people.rig.Core().SetPhotosPeople(true);
  ObstacleReport report;
  ASSERT_TRUE(people.rig.Analyse(report));
  ASSERT_FALSE(report.photo.jpeg.empty());
  EXPECT_EQ(report.photo.taken, report.taken);
  EXPECT_EQ(report.unplaced.size(), 1U);
}

// A shape may be a person the model did not see.
TEST(ShapeReport, AShapeAloneGivesAPhotoOnlyWithPhotosOfPersons) {
  for (const bool people : {false, true}) {
    ShapeRig rig(ShapeRig::Hit(4));
    rig.config.late_s = 5.0;
    ASSERT_TRUE(rig.Core().Load());
    rig.Core().SetPhotosWanted(true);
    rig.Core().SetPhotosPeople(people);
    HiddenClass hidden(4);
    int photos = 0;
    // Without photos of persons one goes a second after its frame, and none is taken in the first second.
    for (int i = 0; i < 3; i++) {
      ObstacleReport report;
      ASSERT_TRUE(rig.Look(report));
      EXPECT_EQ(report.shapes.size(), 1U);
      photos += report.photo.jpeg.empty() ? 0 : 1;
      rig.clock += 1.1;
    }
    EXPECT_EQ(photos > 0, people);
    // In the same time a thing with a name gets one either way.
    HiddenClass::Set(-1);
    photos = 0;
    for (int i = 0; i < 3; i++) {
      ObstacleReport report;
      ASSERT_TRUE(rig.Analyse(report));
      EXPECT_EQ(report.obstacles.size(), 1U);
      photos += report.photo.jpeg.empty() ? 0 : 1;
      rig.clock += 1.1;
    }
    EXPECT_GT(photos, 0);
  }
}

TEST(ObstacleCore, AtTheFixedRate) {
  CoreRig rig;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  const double first = rig.clock;
  // Frames come at 24 per second: the next analysis starts 0.2 s after the last one.
  int analysed = 0;
  for (int i = 0; i < 24; i++) {
    rig.clock = first + i / 24.0;
    if (rig.Analyse(report, false, 0.15)) analysed++;
  }
  EXPECT_GE(analysed, 4);
  EXPECT_LE(analysed, 6);
}

TEST(ObstacleCore, WithoutSightAReportPerPeriodWithTheReason) {
  CoreRig rig;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  const std::vector<std::pair<StereoState, SightReason>> cases = {
      {StereoState::kPausedHot, SightReason::kTooHot},
      {StereoState::kStandby, SightReason::kStandby},
      {StereoState::kLocked, SightReason::kLockedAfterCrash},
      {StereoState::kSelftest, SightReason::kSelfTest},
      {StereoState::kWaitingIdle, SightReason::kSelfTest},
      {StereoState::kWaitingSetup, SightReason::kNotSetUp},
      {StereoState::kPausedBlade, SightReason::kNoSignal},
      {StereoState::kStalled, SightReason::kNoSignal},
  };
  rig.camera.capturing = false;
  double now = 10.0;
  for (const auto& [state, reason] : cases) {
    rig.camera.state = state;
    rig.camera.detail = "why";
    now += 0.25;
    ASSERT_TRUE(rig.Core().Poll(now, rig.camera, report)) << StateName(state);
    EXPECT_EQ(report.reason, reason) << StateName(state);
    EXPECT_EQ(report.detail, "why");
    EXPECT_DOUBLE_EQ(report.taken, now);
    // Not again before the period is over.
    EXPECT_FALSE(rig.Core().Poll(now + 0.1, rig.camera, report));
  }
  // Running, but no analysis yet.
  rig.camera.capturing = true;
  ASSERT_TRUE(rig.Core().Poll(now + 0.25, rig.camera, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
}

TEST(ObstacleCore, ADarkPictureHasNoSight) {
  CoreRig rig;
  rig.frame = Flat(20, 20);
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  // From the first frame on, and each a little different in the check field, so it does not stand still.
  for (int i = 0; i < 15; i++) {
    rig.frame[360 * 2560 + 2 * 320] = static_cast<uint8_t>(20 + (i & 1));
    rig.clock += 0.2;
    EXPECT_FALSE(rig.Analyse(report, false, 0.1)) << i;
    EXPECT_EQ(report.reason, SightReason::kTooDark) << i;
  }
}

TEST(ObstacleCore, AResultOfAnEarlierStartIsDropped) {
  CoreRig rig("run_ms 100\n");
  ASSERT_TRUE(rig.Core().Load());
  rig.frame = rig.scene.Render();
  CapturedFrame f{0, rig.frame.data(), rig.frame.size(), 2560, 1, 50000000, -1};
  rig.Core().OnFrame(f, rig.clock, {});
  rig.Core().OnStop();
  ObstacleReport report;
  const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
  while (std::chrono::steady_clock::now() < until) {
    if (rig.Core().Poll(rig.clock, rig.camera, report)) {
      EXPECT_NE(report.reason, SightReason::kNone);
    }
    std::this_thread::sleep_for(5ms);
  }
}

// Slow runs count only in a row: a quick one between them starts the count anew.
TEST(ObstacleCore, SlowRunsBetweenQuickOnesDoNotEndTheProcess) {
  CoreRig rig("run_ms 60\nslow_every 2\n");
  rig.config.slow_run_s = 0.03;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  for (int i = 0; i < 10; i++) {
    EXPECT_TRUE(rig.Analyse(report)) << i;
    rig.clock += 0.2;
  }
  EXPECT_EQ(rig.Core().Status().exit_code, kExitNone);
}

TEST(ObstacleCore, SlowRunsInARowEndTheProcess) {
  CoreRig rig("run_ms 60\n");
  rig.config.slow_run_s = 0.03;
  ASSERT_TRUE(rig.Core().Load());
  ObstacleReport report;
  for (int i = 0; i < 4; i++) {
    rig.Analyse(report, false, 0.3);
    rig.clock += 0.2;
  }
  EXPECT_EQ(rig.Core().Status().exit_code, kExitSlowNpu);
  EXPECT_EQ(rig.Core().Status().last, "inference over 0.0 s 3 times in a row");
}

TEST(ObstacleCore, AHangingModelEndsTheProcess) {
  CoreRig rig("run_ms 1200\n");
  rig.config.hang_s = 0.5;
  ASSERT_TRUE(rig.Core().Load());
  rig.frame = rig.scene.Render();
  CapturedFrame f{0, rig.frame.data(), rig.frame.size(), 2560, 1, 50000000, -1};
  rig.Core().OnFrame(f, rig.clock, {});
  ObstacleReport report;
  rig.Core().Poll(rig.clock + 0.1, rig.camera, report);
  EXPECT_FALSE(rig.Core().Poll(rig.clock + 0.6, rig.camera, report));
  EXPECT_EQ(rig.Core().Status().exit_code, kExitSlowNpu);
}

}  // namespace
}  // namespace tron_vision
