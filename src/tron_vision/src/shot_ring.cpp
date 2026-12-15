#include "tron_vision/shot_ring.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace tron_vision {

namespace {

constexpr int kFirstQuality = 85;
constexpr int kLowestQuality = 30;
constexpr int kQualityStep = 15;

}  // namespace

ShotRing::ShotRing(uint32_t eye_width, uint32_t eye_height, double keep_s, double min_gap_s, size_t max_bytes)
    : width_(eye_width),
      height_(eye_height),
      keep_s_(keep_s),
      min_gap_s_(min_gap_s),
      max_bytes_(max_bytes),
      slots_(static_cast<size_t>(std::ceil(keep_s / min_gap_s)) + 1) {}

void ShotRing::Add(const CapturedFrame& frame) {
  const size_t eye_line = size_t{2} * width_;
  if (frame.data == nullptr || frame.stride < 2 * eye_line || frame.bytes < size_t{frame.stride} * height_) return;
  const double taken = static_cast<double>(frame.timestamp_us) / 1e6;
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_ && taken >= newest_ && taken - newest_ < min_gap_s_) return;
  Slot& slot = slots_[next_];
  next_ = (next_ + 1) % slots_.size();
  slot.yuyv.resize(eye_line * height_);
  for (uint32_t y = 0; y < height_; ++y) {
    std::copy_n(frame.data + size_t{y} * frame.stride, eye_line, slot.yuyv.data() + y * eye_line);
  }
  slot.taken = taken;
  newest_ = taken;
  running_ = true;
}

void ShotRing::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = false;
  for (Slot& slot : slots_) slot.taken = -1.0;
}

ShotResult ShotRing::Take(double before, double max_age_s, Shot& shot, std::string& error) {
  std::lock_guard<std::mutex> take(take_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) return ShotResult::kOff;
    const Slot* best = nullptr;
    for (const Slot& slot : slots_) {
      if (slot.taken < 0.0 || slot.taken > before || slot.taken < before - max_age_s ||
          slot.taken < newest_ - keep_s_) {
        continue;
      }
      if (best == nullptr || slot.taken > best->taken) best = &slot;
    }
    if (best == nullptr) return ShotResult::kNoFrame;
    picked_ = best->yuyv;
    shot.taken = best->taken;
  }
  shot.width = width_;
  shot.height = height_;
  for (int quality = kFirstQuality; quality >= kLowestQuality; quality -= kQualityStep) {
    if (!jpeg_.Encode(picked_.data(), width_, height_, 2 * width_, quality, shot.jpeg, error)) {
      return ShotResult::kFailed;
    }
    if (shot.jpeg.size() <= max_bytes_) return ShotResult::kOk;
  }
  shot.jpeg.clear();
  error = "over " + std::to_string(max_bytes_ / 1024) + " KB at the lowest quality";
  return ShotResult::kFailed;
}

}  // namespace tron_vision
