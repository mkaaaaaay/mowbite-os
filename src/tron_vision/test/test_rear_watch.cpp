#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "dock_jpeg.h"
#include "test_util.h"
#include "tron_vision/rear_watch.h"

namespace tron_vision {
namespace {

using namespace std::chrono_literals;
using test::RearScene;
using test::Scene;
using test::scene_detail::ToImage;
using test::scene_detail::Vec3;

constexpr double kWheelRadius = 0.1125;
constexpr double kTwoPi = 2.0 * M_PI;

double Turn(double angle) {
  angle = std::fmod(angle, kTwoPi);
  return angle < 0.0 ? angle + kTwoPi : angle;
}

// Frames of the empty rear scene with sensor noise, each a little different, as the camera sends them; the ground
// has a texture of this share of its luma in blocks of 16 px, none for a lens that is covered.
struct Frames {
  explicit Frames(double background = 110.0, double texture = 0.3) {
    Scene s = RearScene();
    s.background = background;
    s.noise = 3.0;
    for (uint32_t seed = 1; seed <= 3; seed++) {
      s.seed = seed;
      test::SceneImage image = test::Render(s);
      for (uint32_t y = 0; y < image.height; y++) {
        for (uint32_t x = 0; x < image.width; x++) {
          const uint32_t block = (x / 16) * 7919U + (y / 16) * 104729U;
          const double step = texture * background * (static_cast<double>(block % 11) / 5.0 - 1.0);
          uint8_t& px = image.px[static_cast<size_t>(y) * image.width + x];
          px = static_cast<uint8_t>(std::clamp(std::lround(px + step), 0L, 255L));
        }
      }
      jpegs.push_back(test::EncodeJpeg(image));
    }
  }
  std::vector<std::vector<uint8_t>> jpegs;
};

const Frames& Bright() {
  static const Frames frames;
  return frames;
}

const Frames& Dark() {
  static const Frames frames(8.0);
  return frames;
}

// The box a thing standing on the ground behind the camera of the scene gives: from its footprint (x, y in base_link,
// half its width) up to its height.
PixelBox BoxOf(double x, double y, double half_width, double height) {
  const Scene s = RearScene();
  const double ground = -kWheelRadius;
  Point2 left;
  Point2 right;
  Point2 top;
  EXPECT_TRUE(ToImage(s, Vec3{x, y - half_width, ground}, left));
  EXPECT_TRUE(ToImage(s, Vec3{x, y + half_width, ground}, right));
  EXPECT_TRUE(ToImage(s, Vec3{x, y, ground + height}, top));
  return {static_cast<float>(std::min(left.x, right.x)), static_cast<float>(top.y),
          static_cast<float>(std::max(left.x, right.x)), static_cast<float>(std::max(left.y, right.y))};
}

// The model input of a camera pixel with fit pad: the image decoded at a quarter, 185 lines below the top.
Point2 ModelPixel(double x, double y) {
  return {x / 4.0, y / 4.0 + 185.0};
}

// A hit line for the stand-in runtime at stride 8 that gives about this box of the camera image.
std::string HitFor(const PixelBox& box, int cls, double score = 0.9) {
  const Point2 a = ModelPixel(box.x1, box.y1);
  const Point2 b = ModelPixel(box.x2, box.y2);
  const int col = static_cast<int>(std::floor(0.5 * (a.x + b.x) / 8.0));
  const int row = static_cast<int>(std::floor(0.5 * (a.y + b.y) / 8.0));
  const auto side = [](double v) { return std::to_string(std::clamp(std::lround(v), 0L, 15L)); };
  return "hit " + std::to_string(cls) + " " + std::to_string(score) + " 8 " + std::to_string(col) + " " +
         std::to_string(row) + " " + side(col + 0.5 - a.x / 8.0) + " " + side(row + 0.5 - a.y / 8.0) + " " +
         side(b.x / 8.0 - col - 0.5) + " " + side(b.y / 8.0 - row - 0.5) + "\n";
}

struct WatchRig {
  explicit WatchRig(const std::string& hits = "") {
    const Scene s = RearScene();
    config.library_path = FAKE_NPU_LIB;
    config.model_path = tmp.Write("m.rknn", "classes 5\n" + hits);
    config.labels_path = tmp.Write("labels.txt", "person\ndog\ncat\ndock\nstone\n");
    config.kinds.person = {"person"};
    config.kinds.animal = {"dog", "cat"};
    config.kinds.ignore = {"dock"};
    config.request_hold_s = 3.0;
    config.lens = s.lens;
    config.mount = s.mount;
    config.wheel_radius = kWheelRadius;
  }
  RearWatch& Watch() {
    if (!watch) watch = std::make_unique<RearWatch>(config, [this] { return request_at; });
    return *watch;
  }
  // One frame to the watch as the loop gives it, then the reports until one with sight or `wait_s` of real time.
  bool Analyse(ObstacleReport& report, const Frames& frames = Bright(), double wait_s = 3.0) {
    const std::vector<uint8_t>& jpeg = frames.jpegs[sequence % frames.jpegs.size()];
    CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, ++sequence, static_cast<int64_t>((clock - 0.03) * 1e6), -1};
    Watch().OnFrame(f, clock);
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_s);
    while (std::chrono::steady_clock::now() < until) {
      clock += 0.0005;
      if (Watch().Poll(clock, report) && report.reason == SightReason::kNone) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  test::TempDir tmp;
  RearWatchConfig config;
  double clock = 50.0;
  double request_at = 49.5;
  uint32_t sequence = 0;
  std::unique_ptr<RearWatch> watch;
};

TEST(RearWatch, TheViewLiesBehindAcrossPlusMinusPi) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  const mowbite_obstacles::View& view = rig.Watch().View();
  // About 70 degrees around straight back; the right edge of the view is on the left of the mower.
  EXPECT_GT(view.angle_right, 2.2);
  EXPECT_LT(view.angle_left, -2.2);
  const double span = Turn(view.angle_left - view.angle_right);
  EXPECT_GT(span, 0.9);
  EXPECT_LT(span, 1.6);
  EXPECT_NEAR(view.x, -0.2, 1e-9);
  EXPECT_GT(view.range_min, 0.4);
  EXPECT_LT(view.range_min, 1.5);
  EXPECT_DOUBLE_EQ(view.range_max, 3.0);
}

TEST(RearWatch, WithCropTheViewIsTheMiddleOfTheImage) {
  WatchRig whole;
  ASSERT_TRUE(whole.Watch().Load());
  WatchRig rig;
  rig.config.fit = Fit::kCrop;
  ASSERT_TRUE(rig.Watch().Load());
  const mowbite_obstacles::View& all = whole.Watch().View();
  const mowbite_obstacles::View& view = rig.Watch().View();
  // The middle 810 of 1920 columns at fx 1540: about 2 atan(405 / 1540), inside the view of the whole image.
  const double span = Turn(view.angle_left - view.angle_right);
  EXPECT_NEAR(span, 0.52, 0.06);
  EXPECT_LT(span, 0.6 * Turn(all.angle_left - all.angle_right));
  const double right = Turn(view.angle_right - all.angle_right);
  const double left = Turn(view.angle_left - all.angle_right);
  EXPECT_GT(right, 0.2);
  EXPECT_LT(left, Turn(all.angle_left - all.angle_right) - 0.2);
  EXPECT_LT(right, left);
}

TEST(RearWatch, NotSetUpAlsoUnaskedAtTheRate) {
  WatchRig rig;
  rig.config.not_set_up = "no lens";
  EXPECT_FALSE(rig.Watch().Load());
  EXPECT_FALSE(rig.Watch().Wanted(50.0));
  ObstacleReport report;
  rig.request_at = -1.0;
  ASSERT_TRUE(rig.Watch().Poll(49.0, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "no lens");
  EXPECT_EQ(report.taken, 49.0);
  EXPECT_FALSE(rig.Watch().Poll(49.2, report));
  EXPECT_TRUE(rig.Watch().Poll(49.25, report));
  rig.request_at = 50.0;
  ASSERT_TRUE(rig.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "no lens");
  EXPECT_FALSE(rig.Watch().Poll(50.2, report));
  EXPECT_TRUE(rig.Watch().Poll(50.25, report));
  // The request holds three seconds from its arrival; the reports go on after it.
  EXPECT_TRUE(rig.Watch().Poll(52.9, report));
  EXPECT_TRUE(rig.Watch().Poll(53.0, report));
  EXPECT_FALSE(rig.Watch().Poll(53.2, report));
  EXPECT_TRUE(rig.Watch().Poll(53.25, report));
}

// Any other reason is told only while asked: a model on its way or failed is no missing setup.
TEST(RearWatch, OtherReasonsOnlyWhileAsked) {
  WatchRig rig;
  rig.config.kinds.animal = {"dog", "hedgehog"};
  EXPECT_FALSE(rig.Watch().Load());
  rig.request_at = -1.0;
  ObstacleReport report;
  for (double now = 50.0; now < 55.0; now += 0.1) EXPECT_FALSE(rig.Watch().Poll(now, report)) << now;
  WatchRig ready;
  ASSERT_TRUE(ready.Watch().Load());
  ready.request_at = -1.0;
  for (double now = 50.0; now < 55.0; now += 0.1) EXPECT_FALSE(ready.Watch().Poll(now, report)) << now;
}

TEST(RearWatch, WhatIsMissingOfTheModel) {
  WatchRig missing;
  missing.config.model_path = missing.tmp.Path() + "/none.rknn";
  EXPECT_FALSE(missing.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(missing.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "model: " + missing.config.model_path + " missing");

  WatchRig above;
  // Looking up: the lowest ray of the image misses the ground.
  above.config.mount.pitch = -0.6;
  EXPECT_FALSE(above.Watch().Load());
  ASSERT_TRUE(above.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNotSetUp);
  EXPECT_EQ(report.detail, "with this mount the camera does not see the ground behind");
}

// The OS drives backwards without waiting where the watch is NOT_SET_UP: a model or class list that is there never
// counts as that.
TEST(RearWatch, AModelThatDoesNotFitIsNoMissingOne) {
  WatchRig landscape("input 480 640 3\n");
  EXPECT_FALSE(landscape.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(landscape.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "model: the rear watch takes a portrait input [1,640,480,3]");

  WatchRig wrong_class;
  wrong_class.config.kinds.animal = {"dog", "hedgehog"};
  EXPECT_FALSE(wrong_class.Watch().Load());
  ASSERT_TRUE(wrong_class.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "model: class hedgehog is not in " + wrong_class.config.labels_path);

  // Something is at the path, but the disk does not give it.
  WatchRig unreadable;
  unreadable.config.labels_path = unreadable.tmp.Path() + "/loop";
  std::filesystem::create_symlink(unreadable.config.labels_path, unreadable.config.labels_path);
  EXPECT_FALSE(unreadable.Watch().Load());
  ASSERT_TRUE(unreadable.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal) << report.detail;
}

TEST(RearWatch, OnlyAskedAndSetUpWantsTheCamera) {
  WatchRig rig;
  EXPECT_FALSE(rig.Watch().Wanted(50.0));
  ASSERT_TRUE(rig.Watch().Load());
  EXPECT_TRUE(rig.Watch().Wanted(50.0));
  rig.request_at = -1.0;
  EXPECT_FALSE(rig.Watch().Wanted(50.0));
}

TEST(RearWatch, APersonBehindOnTheGround) {
  const PixelBox box = BoxOf(-1.5, 0.2, 0.2, 0.5);
  WatchRig rig(HitFor(box, 0));
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_NEAR(report.taken, 49.97, 1e-6);
  ASSERT_EQ(report.obstacles.size(), 1U);
  const FoundObstacle& o = report.obstacles[0];
  EXPECT_EQ(o.kind, ObstacleKind::kPerson);
  EXPECT_EQ(o.class_name, "person");
  EXPECT_NEAR(o.score, 0.9, 0.01);
  EXPECT_EQ(o.from, PositionFrom::kGround);
  // The footprint one radius beyond the point under the lower edge; the box of the model is a few pixels off.
  EXPECT_NEAR(o.spot.x, -1.7, 0.2);
  EXPECT_NEAR(o.spot.y, 0.2, 0.08);
  EXPECT_NEAR(o.radius, 0.2, 0.08);
  EXPECT_NEAR(o.height, 0.5, 0.15);
  EXPECT_GT(o.spot.cov_xx, 0.0);
  EXPECT_FALSE(o.cut_bottom);
  EXPECT_TRUE(report.unplaced.empty());
  EXPECT_EQ(rig.Watch().Status().analyses, 1U);
  EXPECT_NE(rig.Watch().Status().last.find("person 0.9"), std::string::npos);
}

TEST(RearWatch, TheSameThingWithTheMiddleCropped) {
  const PixelBox box = BoxOf(-1.2, -0.05, 0.15, 0.4);
  // With crop the middle 810 x 1080 of the image is decoded at 5/8 and scaled into the 480 x 640 input.
  const double scale = 480.0 / (810.0 * 5.0 / 8.0);
  const auto to_model = [scale](double x, double y) {
    return Point2{(x * 5.0 / 8.0 - 555.0 * 5.0 / 8.0) * scale, y * 5.0 / 8.0 * scale};
  };
  const Point2 a = to_model(box.x1, box.y1);
  const Point2 b = to_model(box.x2, box.y2);
  const int col = static_cast<int>(std::floor(0.5 * (a.x + b.x) / 16.0));
  const int row = static_cast<int>(std::floor(0.5 * (a.y + b.y) / 16.0));
  const auto side = [](double v) { return std::to_string(std::clamp(std::lround(v), 0L, 15L)); };
  const std::string hit = "hit 4 0.8 16 " + std::to_string(col) + " " + std::to_string(row) + " " +
                          side(col + 0.5 - a.x / 16.0) + " " + side(row + 0.5 - a.y / 16.0) + " " +
                          side(b.x / 16.0 - col - 0.5) + " " + side(b.y / 16.0 - row - 0.5) + "\n";
  WatchRig rig(hit);
  rig.config.fit = Fit::kCrop;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_EQ(report.obstacles.size(), 1U);
  EXPECT_EQ(report.obstacles[0].kind, ObstacleKind::kObject);
  EXPECT_NEAR(report.obstacles[0].spot.x, -1.35, 0.2);
  EXPECT_NEAR(report.obstacles[0].spot.y, -0.05, 0.08);
}

TEST(RearWatch, IgnoredClassesAndThingsTooFarAreLeftOut) {
  const PixelBox dock = BoxOf(-1.3, 0.0, 0.2, 0.3);
  const PixelBox far = BoxOf(-4.5, 0.0, 0.3, 0.3);
  WatchRig rig(HitFor(dock, 3) + HitFor(far, 4));
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  EXPECT_TRUE(report.unplaced.empty());
  EXPECT_EQ(rig.Watch().Status().last, "none");
}

TEST(RearWatch, APersonAboveTheHorizonIsToldByItsDirections) {
  // A box whose lower edge lies above the horizon: no place on the ground, but directions within the view.
  const PixelBox box{1200.0F, 120.0F, 1400.0F, 380.0F};
  WatchRig rig(HitFor(box, 0) + HitFor({300.0F, 120.0F, 420.0F, 380.0F}, 4));
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  ASSERT_EQ(report.unplaced.size(), 1U);
  const UnplacedSight& u = report.unplaced[0];
  EXPECT_EQ(u.kind, ObstacleKind::kPerson);
  const mowbite_obstacles::View& view = report.view;
  const double span = Turn(view.angle_left - view.angle_right);
  const double from = Turn(u.angle_right - view.angle_right);
  const double width = Turn(u.angle_left - u.angle_right);
  EXPECT_LE(from + width, span + 1e-9);
  EXPECT_GT(width, 0.05);
  EXPECT_LT(width, 0.3);
  // Right in the image is left of the mower, where the view begins counter-clockwise.
  EXPECT_LT(from, 0.5 * span);
  EXPECT_EQ(rig.Watch().Status().unplaced, 1U);
}

// On ground that is not flat the lower edge puts a person that stands near beyond the range: told by its directions
// where its box is as large as that of a small child 2 m away, or ends at the top of the image.
TEST(RearWatch, APersonTheGroundPutsTooFarIsToldWhereItMayStandNear) {
  const auto told = [](double range, double height, int cls) {
    Point2 foot;
    EXPECT_TRUE(ToImage(RearScene(), Vec3{-0.2 - range, 0.0, -kWheelRadius}, foot));
    WatchRig rig(HitFor({foot.x - 60.0, foot.y - height, foot.x + 60.0, foot.y}, cls));
    EXPECT_TRUE(rig.Watch().Load());
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_TRUE(report.obstacles.empty());
    return report.unplaced;
  };
  // Half the height of the image and more.
  const std::vector<UnplacedSight> person = told(3.5, 570.0, 0);
  ASSERT_EQ(person.size(), 1U);
  EXPECT_EQ(person[0].kind, ObstacleKind::kPerson);
  EXPECT_TRUE(told(3.5, 400.0, 0).empty());
  // The image cuts it at the top, or may: nobody knows how high it is.
  EXPECT_EQ(told(11.0, 520.0, 0).size(), 1U);
  EXPECT_EQ(told(11.0, 330.0, 0).size(), 1U);
  EXPECT_TRUE(told(11.0, 290.0, 0).empty());
  // An animal is smaller, an object is never told.
  const std::vector<UnplacedSight> animal = told(3.5, 240.0, 1);
  ASSERT_EQ(animal.size(), 1U);
  EXPECT_EQ(animal[0].kind, ObstacleKind::kAnimal);
  EXPECT_TRUE(told(3.5, 130.0, 1).empty());
  EXPECT_TRUE(told(3.5, 570.0, 4).empty());
}

// The camera of the Tron sees 0.8 m of what stands 2 m behind it. An adult there with its feet in the grass, put at 4.6
// m, shows less than 0.7 m of itself, and the model puts the upper edge of the box some lines below that of the image.
TEST(RearWatch, OnTheTronABoxNearTheTopOfTheImageMayStandNear) {
  const auto told = [](double pitch, float top, float bottom) {
    WatchRig rig(HitFor({900.0F, top, 1060.0F, bottom}, 0));
    rig.config.mount = {-0.105, 0.0, 0.074, M_PI, pitch, 0.017};
    EXPECT_TRUE(rig.Watch().Load());
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_TRUE(report.obstacles.empty());
    return report.unplaced.size();
  };
  EXPECT_EQ(told(0.038, -20.0F, 524.0F), 1U);
  EXPECT_EQ(told(0.038, 12.0F, 524.0F), 1U);
  EXPECT_EQ(told(0.038, 44.0F, 524.0F), 1U);
  EXPECT_EQ(told(0.038, 108.0F, 524.0F), 0U);
  // Looking further down the image ends below the head of a small child 2 m behind: only its edge counts.
  EXPECT_EQ(told(0.12, -20.0F, 428.0F), 1U);
  EXPECT_EQ(told(0.12, 12.0F, 428.0F), 0U);
}

// Within the range as well: a person the ground puts beyond 2 m keeps that place and is told by its directions too,
// where its box is large enough to stand nearer.
TEST(RearWatch, APersonThatMayStandNearerIsToldBothWays) {
  const auto seen = [](double range, double height, int cls) {
    Point2 foot;
    EXPECT_TRUE(ToImage(RearScene(), Vec3{-0.2 - range, 0.0, -kWheelRadius}, foot));
    WatchRig rig(HitFor({foot.x - 60.0, foot.y - height, foot.x + 60.0, foot.y}, cls));
    EXPECT_TRUE(rig.Watch().Load());
    ObstacleReport report;
    EXPECT_TRUE(rig.Analyse(report));
    EXPECT_EQ(report.obstacles.size(), 1U);
    EXPECT_EQ(rig.Watch().Status().unplaced, report.unplaced.size());
    return report.unplaced.size();
  };
  EXPECT_EQ(seen(2.5, 560.0, 0), 1U);
  EXPECT_EQ(seen(2.5, 240.0, 0), 0U);
  EXPECT_EQ(seen(1.7, 560.0, 0), 0U);
  EXPECT_EQ(seen(2.5, 560.0, 4), 0U);
}

TEST(RearWatch, EveryAnalysisReportsAlsoEmptyAtTheRate) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_TRUE(report.obstacles.empty());
  // The next frame within the period is not analysed.
  const std::vector<uint8_t>& jpeg = Bright().jpegs[0];
  CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, 99, static_cast<int64_t>(rig.clock * 1e6), -1};
  rig.Watch().OnFrame(f, rig.clock);
  std::this_thread::sleep_for(200ms);
  EXPECT_FALSE(rig.Watch().Poll(rig.clock + 0.001, report));
  rig.clock = 50.3;
  ASSERT_TRUE(rig.Analyse(report));
  EXPECT_EQ(rig.Watch().Status().analyses, 2U);
}

TEST(RearWatch, WithoutFramesTheReasonOfTheCamera) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Watch().Poll(50.0, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "camera not open");
  rig.Watch().OnCameraDown(DockReason::kTooHot, "SoC too hot");
  ASSERT_TRUE(rig.Watch().Poll(50.3, report));
  EXPECT_EQ(report.reason, SightReason::kTooHot);
  rig.Watch().OnCameraDown(DockReason::kLockedAfterCrash, "kernel crash");
  ASSERT_TRUE(rig.Watch().Poll(50.6, report));
  EXPECT_EQ(report.reason, SightReason::kLockedAfterCrash);
  // Frames come, no analysis yet.
  const std::vector<uint8_t>& jpeg = Bright().jpegs[0];
  CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, 1, 50900000, -1};
  rig.request_at = -1.0;
  rig.Watch().OnFrame(f, 50.9);
  rig.request_at = 50.9;
  ASSERT_TRUE(rig.Watch().Poll(50.9, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "no analysis yet");
}

TEST(RearWatch, LateAnalysesMeanNoSight) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  ASSERT_TRUE(rig.Analyse(report));
  ASSERT_TRUE(rig.Watch().Poll(rig.clock + 0.7, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
}

TEST(RearWatch, ADarkPictureHasNoSight) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  // Dark for two seconds of analyses.
  for (int i = 0; i < 12; i++) {
    rig.clock = 50.0 + 0.25 * i;
    rig.request_at = rig.clock;
    rig.Analyse(report, Dark(), 0.5);
  }
  // The last report of the last analysis.
  EXPECT_EQ(report.reason, SightReason::kTooDark) << report.detail;
}

TEST(RearWatch, ACoveredLensHasNoSight) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  const Frames covered(60.0, 0.0);
  ObstacleReport report;
  for (int i = 0; i < 12; i++) {
    rig.clock = 50.0 + 0.25 * i;
    rig.request_at = rig.clock;
    rig.Analyse(report, covered, 0.5);
  }
  EXPECT_EQ(report.reason, SightReason::kCovered) << report.detail;
  // A new request does not see better.
  rig.request_at = -1.0;
  ObstacleReport none;
  EXPECT_FALSE(rig.Watch().Poll(rig.clock + 5.0, none));
  rig.clock += 6.0;
  rig.request_at = rig.clock;
  rig.Analyse(report, covered, 0.5);
  EXPECT_EQ(report.reason, SightReason::kCovered) << report.detail;
}

TEST(RearWatch, StillFramesHaveNoSight) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  Frames one;
  one.jpegs.resize(1);
  ObstacleReport report;
  for (int i = 0; i < 8; i++) {
    rig.clock = 50.0 + 0.25 * i;
    rig.request_at = rig.clock;
    rig.Analyse(report, one, 0.5);
  }
  rig.clock += 0.3;
  ASSERT_TRUE(rig.Watch().Poll(rig.clock, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
}

TEST(RearWatch, ABrokenImageGivesNoReport) {
  WatchRig rig;
  ASSERT_TRUE(rig.Watch().Load());
  Frames broken;
  broken.jpegs = {std::vector<uint8_t>(Bright().jpegs[0].begin(), Bright().jpegs[0].begin() + 2000)};
  ObstacleReport report;
  EXPECT_FALSE(rig.Analyse(report, broken, 0.5));
  EXPECT_EQ(rig.Watch().Status().last.rfind("broken image", 0), 0U) << rig.Watch().Status().last;
  EXPECT_TRUE(rig.Watch().Wanted(rig.clock));
}

TEST(RearWatch, AResultAfterTheRequestEndedIsDropped) {
  WatchRig rig("run_ms 100\n");
  ASSERT_TRUE(rig.Watch().Load());
  const std::vector<uint8_t>& jpeg = Bright().jpegs[0];
  CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, 1, 50000000, -1};
  rig.Watch().OnFrame(f, 50.0);
  ObstacleReport report;
  rig.Watch().Poll(50.0, report);
  // The request runs out while the model runs; a new one comes.
  rig.request_at = -1.0;
  EXPECT_FALSE(rig.Watch().Poll(50.01, report));
  std::this_thread::sleep_for(300ms);
  rig.request_at = 50.02;
  ASSERT_TRUE(rig.Watch().Poll(50.02, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(rig.Watch().Status().analyses, 0U);
}

// The request ends while the model runs and the next one comes long after: the run has ended since, it does not hang.
TEST(RearWatch, ARunThatOutlastsItsRequestDoesNotHang) {
  WatchRig rig("run_ms 100\n");
  ASSERT_TRUE(rig.Watch().Load());
  const std::vector<uint8_t>& jpeg = Bright().jpegs[0];
  CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, 1, 50000000, -1};
  rig.Watch().OnFrame(f, 50.0);
  ObstacleReport report;
  rig.request_at = -1.0;
  EXPECT_FALSE(rig.Watch().Poll(50.01, report));
  std::this_thread::sleep_for(1s);
  rig.clock = rig.request_at = 50.0 + rig.config.hang_s + 1.0;
  rig.Watch().Poll(rig.clock, report);
  EXPECT_TRUE(rig.Watch().Ready()) << report.detail;
  EXPECT_TRUE(rig.Analyse(report)) << report.detail;
}

TEST(RearWatch, AHangingModelStopsTheWatchNotTheProcess) {
  WatchRig rig("run_ms 1200\n");
  rig.config.hang_s = 0.5;
  ASSERT_TRUE(rig.Watch().Load());
  const std::vector<uint8_t>& jpeg = Bright().jpegs[0];
  CapturedFrame f{0, jpeg.data(), jpeg.size(), 0, 1, 50000000, -1};
  rig.Watch().OnFrame(f, 50.0);
  ObstacleReport report;
  rig.Watch().Poll(50.1, report);
  ASSERT_TRUE(rig.Watch().Poll(50.6, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "inference has not ended after 0.5 s");
  EXPECT_EQ(rig.Watch().Status().exit_code, kExitNone);
  EXPECT_FALSE(rig.Watch().Wanted(50.6));
  ASSERT_TRUE(rig.Watch().Poll(51.0, report));
  EXPECT_EQ(report.detail, "inference has not ended after 0.5 s");
}

// A run that fails stops the watch; it loads the model anew and looks again.
TEST(RearWatch, AFailedRunLoadsTheModelAnew) {
  WatchRig rig("fail_run\n");
  rig.config.reload_wait_s = 2.0;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  bool stopped = false;
  for (int i = 0; i < 30 && !stopped; i++) {
    rig.request_at = rig.clock;
    EXPECT_FALSE(rig.Analyse(report, Bright(), 0.3));
    stopped = report.reason == SightReason::kNoSignal && report.detail.rfind("inference: ", 0) == 0;
  }
  ASSERT_TRUE(stopped) << report.detail;
  EXPECT_FALSE(rig.Watch().Ready());
  rig.tmp.Write("m.rknn", "classes 5\n");
  rig.clock += 2.0;
  bool seen = false;
  for (int i = 0; i < 20 && !seen; i++) {
    rig.request_at = rig.clock;
    seen = rig.Analyse(report, Bright(), 0.3);
  }
  EXPECT_TRUE(seen);
  EXPECT_TRUE(rig.Watch().Ready());
}

TEST(RearWatch, AModelThatKeepsFailingIsLeftAfterItsTries) {
  WatchRig rig("fail_run\n");
  rig.config.reload_wait_s = 0.05;
  rig.config.max_reloads = 2;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  int loads = 1;
  bool ready = true;
  for (int i = 0; i < 40; i++) {
    rig.request_at = rig.clock;
    EXPECT_FALSE(rig.Analyse(report, Bright(), 0.1));
    if (rig.Watch().Ready() && !ready) loads++;
    ready = rig.Watch().Ready();
  }
  EXPECT_EQ(loads, 3);
  EXPECT_FALSE(rig.Watch().Ready());
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(rig.Watch().Status().exit_code, kExitNone);
}

// Slow runs count only in a row: a quick one between them starts the count anew.
TEST(RearWatch, SlowRunsBetweenQuickOnesDoNotStopTheWatch) {
  WatchRig rig("run_ms 60\nslow_every 2\n");
  rig.config.slow_run_s = 0.03;
  rig.config.rate = 10.0;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  for (int i = 0; i < 10; i++) {
    rig.request_at = rig.clock;
    EXPECT_TRUE(rig.Analyse(report)) << i;
    rig.clock += 0.2;
  }
  EXPECT_TRUE(rig.Watch().Ready());
}

TEST(RearWatch, SlowRunsInARowStopTheWatch) {
  WatchRig rig("run_ms 60\n");
  rig.config.slow_run_s = 0.03;
  rig.config.rate = 10.0;
  rig.config.max_reloads = 0;
  ASSERT_TRUE(rig.Watch().Load());
  ObstacleReport report;
  for (int i = 0; i < 6; i++) {
    rig.request_at = rig.clock;
    rig.Analyse(report, Bright(), 0.3);
    rig.clock += 0.2;
  }
  EXPECT_FALSE(rig.Watch().Ready());
  EXPECT_EQ(report.detail, "inference over 0.0 s 3 times in a row");
}

// A model that does not open at the start of the process is tried again, without sight until then.
TEST(RearWatch, AModelThatDoesNotOpenAtFirstIsTriedAgain) {
  WatchRig rig("fail_init\n");
  rig.config.reload_wait_s = 2.0;
  EXPECT_FALSE(rig.Watch().Load());
  ObstacleReport report;
  rig.clock = 1.0;
  rig.request_at = 1.0;
  ASSERT_TRUE(rig.Watch().Poll(rig.clock, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail.rfind("model: ", 0), 0U) << report.detail;
  rig.tmp.Write("m.rknn", "classes 5\n");
  rig.clock = 2.0;
  bool seen = false;
  for (int i = 0; i < 20 && !seen; i++) {
    rig.request_at = rig.clock;
    seen = rig.Analyse(report, Bright(), 0.3);
  }
  EXPECT_TRUE(seen) << report.detail;
}

// One that takes long is waited for, however long; the caller never waits.
TEST(RearWatch, AModelThatOpensLateIsTakenOver) {
  WatchRig rig("init_ms 400\n");
  const auto before = std::chrono::steady_clock::now();
  rig.Watch().StartLoad();
  EXPECT_LT(std::chrono::steady_clock::now() - before, 200ms);
  ObstacleReport report;
  ASSERT_TRUE(rig.Watch().Poll(rig.clock, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  EXPECT_EQ(report.detail, "model not open yet");
  rig.clock += 60.0;
  rig.request_at = rig.clock;
  ASSERT_TRUE(rig.Watch().Poll(rig.clock, report));
  EXPECT_EQ(report.reason, SightReason::kNoSignal);
  for (const auto until = std::chrono::steady_clock::now() + 5s;
       !rig.Watch().Ready() && std::chrono::steady_clock::now() < until; std::this_thread::sleep_for(1ms)) {
    rig.Watch().Poll(rig.clock, report);
  }
  EXPECT_TRUE(rig.Watch().Ready());
  EXPECT_TRUE(rig.Analyse(report));
}

// What was there at the start and is gone when the model is loaded anew is no missing setup either.
TEST(RearWatch, WhatGoesMissingLaterIsTriedAgain) {
  WatchRig rig("fail_run\n");
  rig.config.reload_wait_s = 0.5;
  ASSERT_TRUE(rig.Watch().Load());
  std::filesystem::remove(rig.config.model_path);
  ObstacleReport report;
  bool gone = false;
  for (int i = 0; i < 40 && !gone; i++) {
    rig.clock += 0.1;
    rig.request_at = rig.clock;
    EXPECT_FALSE(rig.Analyse(report, Bright(), 0.1));
    EXPECT_EQ(report.reason, SightReason::kNoSignal) << report.detail;
    gone = report.detail == "model: " + rig.config.model_path + " missing";
  }
  ASSERT_TRUE(gone) << report.detail;
  rig.tmp.Write("m.rknn", "classes 5\n");
  bool seen = false;
  for (int i = 0; i < 20 && !seen; i++) {
    rig.clock += 0.1;
    rig.request_at = rig.clock;
    seen = rig.Analyse(report, Bright(), 0.3);
  }
  EXPECT_TRUE(seen) << report.detail;
}

TEST(RearWatch, ReasonsOfTheCameraAsThoseOfTheObstacles) {
  EXPECT_EQ(SightOf(DockReason::kTooHot), SightReason::kTooHot);
  EXPECT_EQ(SightOf(DockReason::kLockedAfterCrash), SightReason::kLockedAfterCrash);
  // The marker lacks a part of its setup, not the watch.
  EXPECT_EQ(SightOf(DockReason::kNotSetUp), SightReason::kNoSignal);
  EXPECT_EQ(SightOf(DockReason::kNoSignal), SightReason::kNoSignal);
  EXPECT_EQ(SightOf(DockReason::kNone), SightReason::kNoSignal);
}

TEST(ConvertRgb, PadsTheWideImageIntoTheUprightInput) {
  // 8 x 4, the left half red, the right half blue.
  std::vector<uint8_t> rgb(8 * 4 * 3, 0);
  for (int y = 0; y < 4; y++) {
    for (int x = 0; x < 8; x++) {
      rgb[(y * 8 + x) * 3 + (x < 4 ? 0 : 2)] = 200;
    }
  }
  const Placement p = PlaceFrame(8, 4, Fit::kPad, 8, 8);
  std::vector<uint8_t> out;
  ConvertRgb(rgb.data(), 8, 4, p, false, 8, 8, out);
  ASSERT_EQ(out.size(), 8U * 8U * 3U);
  // Rows 2 to 5 hold the image, the rest the pad gray.
  EXPECT_EQ(out[0], 114);
  EXPECT_EQ(out[(2 * 8 + 0) * 3 + 0], 200);
  EXPECT_EQ(out[(2 * 8 + 0) * 3 + 2], 0);
  EXPECT_EQ(out[(5 * 8 + 7) * 3 + 2], 200);
  ConvertRgb(rgb.data(), 8, 4, p, true, 8, 8, out);
  EXPECT_EQ(out[(2 * 8 + 0) * 3 + 2], 200);
}

}  // namespace
}  // namespace tron_vision
