#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "tron_vision/jpeg_luma.h"
#include "tron_vision/shot_ring.h"

namespace tron_vision {
namespace {

// Both eyes side by side, 64 x 48 each; the left one gray `left`, the right one black.
struct Pair {
  explicit Pair(uint8_t left) : data(kStride * kHeight, 0) {
    for (uint32_t y = 0; y < kHeight; ++y) {
      for (uint32_t x = 0; x < 2 * kWidth; x += 2) {
        data[y * kStride + x] = left;
        data[y * kStride + x + 1] = 128;
      }
    }
  }
  CapturedFrame At(double taken) const {
    return {0, data.data(), data.size(), kStride, 0, static_cast<int64_t>(taken * 1e6), -1};
  }
  static constexpr uint32_t kWidth = 64;
  static constexpr uint32_t kHeight = 48;
  static constexpr uint32_t kStride = 4 * kWidth;
  std::vector<uint8_t> data;
};

// The gray of the middle of a shot.
int GrayOf(const Shot& shot) {
  JpegLuma luma;
  GrayView view;
  std::string error;
  EXPECT_TRUE(luma.Decode(shot.jpeg.data(), shot.jpeg.size(), shot.width, shot.height, view, error)) << error;
  return view.data == nullptr ? -1 : view.data[24 * view.stride + 32];
}

TEST(ShotRing, TheNewestFrameAtOrBeforeTheMoment) {
  ShotRing ring(Pair::kWidth, Pair::kHeight);
  const Pair dark(40);
  const Pair bright(200);
  ring.Add(dark.At(10.0));
  ring.Add(bright.At(10.2));
  ring.Add(dark.At(10.4));
  Shot shot;
  std::string error;
  ASSERT_EQ(ring.Take(10.3, 1.0, shot, error), ShotResult::kOk) << error;
  EXPECT_DOUBLE_EQ(shot.taken, 10.2);
  EXPECT_EQ(shot.width, Pair::kWidth);
  EXPECT_EQ(shot.height, Pair::kHeight);
  EXPECT_NEAR(GrayOf(shot), 200, 8);
  ASSERT_EQ(ring.Take(10.4, 1.0, shot, error), ShotResult::kOk);
  EXPECT_DOUBLE_EQ(shot.taken, 10.4);
  // None before the first, none older than the age allows.
  EXPECT_EQ(ring.Take(9.9, 1.0, shot, error), ShotResult::kNoFrame);
  EXPECT_EQ(ring.Take(11.5, 1.0, shot, error), ShotResult::kNoFrame);
}

TEST(ShotRing, AtMostOneFramePerGapAndOnlyTheLastSeconds) {
  ShotRing ring(Pair::kWidth, Pair::kHeight, 1.5, 0.1);
  const Pair frame(90);
  // 30 frames a second over 3 s.
  for (int i = 0; i <= 90; ++i) ring.Add(frame.At(20.0 + i / 30.0));
  Shot shot;
  std::string error;
  ASSERT_EQ(ring.Take(23.0, 1.0, shot, error), ShotResult::kOk);
  EXPECT_NEAR(shot.taken, 23.0, 0.15);
  // Up to 1.5 s back the ring still has one, beyond no more.
  ASSERT_EQ(ring.Take(21.7, 0.2, shot, error), ShotResult::kOk);
  EXPECT_GE(shot.taken, 21.5);
  EXPECT_EQ(ring.Take(21.4, 1.0, shot, error), ShotResult::kNoFrame);
}

TEST(ShotRing, AStoppedCameraIsOff) {
  ShotRing ring(Pair::kWidth, Pair::kHeight);
  Shot shot;
  std::string error;
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kOff);
  const Pair frame(90);
  ring.Add(frame.At(5.0));
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kOk);
  ring.Clear();
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kOff);
  // After a new start only its own frames count.
  ring.Add(frame.At(7.0));
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kNoFrame);
}

TEST(ShotRing, AFrameOfAnotherSizeIsLeftOut) {
  ShotRing ring(Pair::kWidth, Pair::kHeight);
  const Pair frame(90);
  CapturedFrame narrow = frame.At(5.0);
  narrow.stride = 2 * Pair::kWidth;
  ring.Add(narrow);
  Shot shot;
  std::string error;
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kOff);
}

TEST(ShotRing, TheJpegStaysWithinItsSize) {
  ShotRing ring(Pair::kWidth, Pair::kHeight, 1.5, 0.1, 200);
  const Pair frame(90);
  ring.Add(frame.At(5.0));
  Shot shot;
  std::string error;
  EXPECT_EQ(ring.Take(5.0, 1.0, shot, error), ShotResult::kFailed);
  EXPECT_TRUE(shot.jpeg.empty());
  EXPECT_NE(error.find("over 0 KB"), std::string::npos) << error;
}

}  // namespace
}  // namespace tron_vision
