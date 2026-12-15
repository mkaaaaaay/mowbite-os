#ifndef TRON_VISION_SHOT_RING_H
#define TRON_VISION_SHOT_RING_H

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "tron_vision/jpeg_luma.h"
#include "tron_vision/stereo_loop.h"
#include "tron_vision/v4l2_camera.h"

namespace tron_vision {

// A still image of the ring as JPEG, its frame taken at `taken` on the monotonic clock of the driver.
struct Shot {
  double taken = 0.0;
  uint32_t width = 0;
  uint32_t height = 0;
  std::vector<uint8_t> jpeg;
};

enum class ShotResult { kOk, kOff, kNoFrame, kFailed };

// The last frames of the left eye for hw/camera_shot: at most one per min_gap_s, those within keep_s of the newest,
// as YUYV in slots made once. Frames come from the loop thread, shots are made on any other; JPEG only on request,
// outside the lock, within max_bytes.
class ShotRing {
 public:
  ShotRing(uint32_t eye_width, uint32_t eye_height, double keep_s = 1.5, double min_gap_s = 0.1,
           size_t max_bytes = 100 * 1024);

  // The left eye of a frame of both side by side.
  void Add(const CapturedFrame& frame);
  // The camera stopped: its frames are gone.
  void Clear();
  // The newest frame taken at or before `before` and at most max_age_s earlier, as JPEG.
  ShotResult Take(double before, double max_age_s, Shot& shot, std::string& error);

 private:
  struct Slot {
    double taken = -1.0;
    std::vector<uint8_t> yuyv;
  };

  uint32_t width_;
  uint32_t height_;
  double keep_s_;
  double min_gap_s_;
  size_t max_bytes_;
  std::mutex mutex_;
  std::vector<Slot> slots_;
  size_t next_ = 0;
  double newest_ = -1.0;
  bool running_ = false;
  // Used only by Take, one caller at a time.
  std::mutex take_mutex_;
  std::vector<uint8_t> picked_;
  YuyvJpeg jpeg_;
};

// Gives each frame of the stereo loop to the ring, then to the obstacles.
class ShotTee : public FrameSink {
 public:
  ShotTee(ShotRing& ring, FrameSink& next) : ring_(ring), next_(next) {}
  void OnFrame(const CapturedFrame& frame, double now, const FrameContext& context) override {
    ring_.Add(frame);
    next_.OnFrame(frame, now, context);
  }
  void OnStop() override {
    ring_.Clear();
    next_.OnStop();
  }

 private:
  ShotRing& ring_;
  FrameSink& next_;
};

}  // namespace tron_vision

#endif  // TRON_VISION_SHOT_RING_H
