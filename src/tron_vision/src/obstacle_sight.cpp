#include "tron_vision/obstacle_sight.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace tron_vision {

namespace {

constexpr int kStep = 4;
// The check field: this many pixels wide and lines high, every pixel.
constexpr int kFieldWidth = 128;
constexpr int kFieldHeight = 32;

// Extra arguments the format does not name are left alone.
std::string Text(const char* format, double a, double b = 0.0) {
  char buf[96];
  std::snprintf(buf, sizeof(buf), format, a, b);
  return buf;
}

double Ratio(double small, double large) {
  return large > 0.0 ? small / large : 1.0;
}

}  // namespace

const char* SightReasonName(SightReason reason) {
  switch (reason) {
    case SightReason::kNone: return "";
    case SightReason::kNotSetUp: return "NOT_SET_UP";
    case SightReason::kTooDark: return "TOO_DARK";
    case SightReason::kTooBright: return "TOO_BRIGHT";
    case SightReason::kCovered: return "COVERED";
    case SightReason::kNoSignal: return "NO_SIGNAL";
    case SightReason::kTooHot: return "TOO_HOT";
    case SightReason::kSelfTest: return "SELF_TEST";
    case SightReason::kLockedAfterCrash: return "LOCKED_AFTER_CRASH";
    case SightReason::kStandby: return "STANDBY";
  }
  return "NO_SIGNAL";
}

namespace {

// The sample of two eyes, each given by the luma at x, y; a single camera gives the same one twice.
template <typename Left, typename Right>
SightSample Measure(const Left& left_at, const Right& right_at, int width, int height, int bright_value) {
  SightSample s;
  if (width < 2 * kStep || height < 2 * kStep) return s;
  double sum_l = 0.0;
  double sum_r = 0.0;
  double sum_low = 0.0;
  double edges_l = 0.0;
  double edges_r = 0.0;
  int all = 0;
  int low = 0;
  int bright_all = 0;
  int bright_low = 0;
  for (int y = 0; y + kStep < height; y += kStep) {
    for (int x = 0; x + kStep < width; x += kStep) {
      const int l = left_at(x, y);
      const int r = right_at(x, y);
      sum_l += l;
      sum_r += r;
      edges_l += std::abs(left_at(x + kStep, y) - l) + std::abs(left_at(x, y + kStep) - l);
      edges_r += std::abs(right_at(x + kStep, y) - r) + std::abs(right_at(x, y + kStep) - r);
      all++;
      const bool bright = l >= bright_value;
      bright_all += bright;
      if (2 * y >= height) {
        sum_low += l;
        low++;
        bright_low += bright;
      }
    }
  }
  s.luma_left = sum_l / all;
  s.luma_right = sum_r / all;
  s.edges_left = edges_l / all;
  s.edges_right = edges_r / all;
  s.bright_all = static_cast<double>(bright_all) / all;
  s.luma_low = low > 0 ? sum_low / low : 0.0;
  s.bright_low = low > 0 ? static_cast<double>(bright_low) / low : 0.0;
  // FNV-1a over the check field.
  uint64_t hash = 1469598103934665603ULL;
  const int x0 = std::max(0, (width - kFieldWidth) / 2);
  const int y0 = std::max(0, (3 * height) / 4 - kFieldHeight / 2);
  for (int y = y0; y < std::min(height, y0 + kFieldHeight); y++) {
    for (int x = x0; x < std::min(width, x0 + kFieldWidth); x++) {
      hash = (hash ^ static_cast<uint64_t>(left_at(x, y))) * 1099511628211ULL;
    }
  }
  s.field = hash;
  return s;
}

}  // namespace

SightSample MeasureSight(const StereoPair& pair, int bright_value) {
  const EyeLuma& left = pair.left;
  const EyeLuma& right = pair.right;
  return Measure([&left](int x, int y) { return left.At(x, y); }, [&right](int x, int y) { return right.At(x, y); },
                 static_cast<int>(left.width), static_cast<int>(left.height), bright_value);
}

SightSample MeasureRgbSight(const uint8_t* rgb, uint32_t width, uint32_t height, int bright_value) {
  // The luma of JPEG (full range BT.601) in 1/256.
  const auto at = [rgb, width](int x, int y) {
    const uint8_t* p = rgb + (static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 3;
    return static_cast<int>((77 * p[0] + 150 * p[1] + 29 * p[2] + 128) >> 8);
  };
  return Measure(at, at, static_cast<int>(width), static_cast<int>(height), bright_value);
}

bool SightCheck::Held(bool holds, double taken, double hold_s, double& since) {
  if (!holds) {
    since = -1.0;
    return false;
  }
  if (since < 0.0) since = taken;
  return taken - since >= hold_s;
}

void SightCheck::Add(const SightSample& s) {
  last_ = s;
  if (have_field_ && s.field == field_) {
    still_++;
  } else {
    still_ = 1;
  }
  have_field_ = true;
  field_ = s.field;

  dark_sample_ = s.luma_low < limits_.dark_luma;
  if (dark_) {
    dark_ = s.luma_low < limits_.dark_back;
    if (!dark_) dark_since_ = -1.0;
  } else {
    dark_ = Held(dark_sample_, s.taken, s.at_max_gain ? limits_.dark_s : limits_.dark_any_s, dark_since_);
  }

  bright_sample_ = s.bright_low >= limits_.bright_low || s.bright_all >= limits_.bright_all;
  if (bright_) {
    bright_ = s.bright_low >= limits_.bright_back || s.bright_all >= limits_.bright_back;
    if (!bright_) bright_since_ = -1.0;
  } else {
    bright_ = Held(bright_sample_, s.taken, limits_.bright_s, bright_since_);
  }

  const double brighter = std::max(s.luma_left, s.luma_right);
  const bool luma_apart = brighter >= 1.0 && std::abs(s.luma_left - s.luma_right) > limits_.covered_luma * brighter;
  const double sharper = std::max(s.edges_left, s.edges_right);
  const bool edges_apart =
      sharper >= 1.0 && Ratio(std::min(s.edges_left, s.edges_right), sharper) < limits_.covered_edges;
  const bool measured = s.matched >= 0.0;
  const bool unmatched = measured && s.matched < limits_.covered_matched;
  const bool flat = limits_.min_edges > 0.0 && sharper < limits_.min_edges;
  covered_sample_ = luma_apart || edges_apart || unmatched || flat;
  if (covered_) {
    covered_ = covered_sample_ || (covered_by_depth_ && !measured);
    if (!covered_) covered_since_ = -1.0;
  } else {
    covered_ = Held(covered_sample_, s.taken, limits_.covered_s, covered_since_);
  }
  covered_by_depth_ = covered_ && (unmatched || (covered_by_depth_ && !measured));

  if (!dark_sample_ && !bright_sample_ && !covered_sample_) starting_ = false;
}

void SightCheck::Reset() {
  SightCheck fresh(limits_);
  fresh.dark_ = dark_;
  fresh.bright_ = bright_;
  fresh.covered_ = covered_;
  fresh.covered_by_depth_ = covered_by_depth_;
  fresh.last_ = last_;
  *this = fresh;
}

SightReason SightCheck::Reason(double now, std::string& detail) const {
  if (last_frame_ < 0.0 || now - last_frame_ > limits_.no_frame_s) {
    detail = last_frame_ < 0.0 ? "no frame yet" : Text("no frame for %.1f s", now - last_frame_);
    return SightReason::kNoSignal;
  }
  if (still_ >= limits_.still_frames) {
    detail = Text("%.0f frames alike", still_);
    return SightReason::kNoSignal;
  }
  if (Shown(dark_, dark_sample_)) {
    detail = Text("luma %.0f below %.0f", last_.luma_low, limits_.dark_luma);
    return SightReason::kTooDark;
  }
  if (Shown(bright_, bright_sample_)) {
    detail = Text("%.0f %% bright below, %.0f %% in all", 100.0 * last_.bright_low, 100.0 * last_.bright_all);
    return SightReason::kTooBright;
  }
  if (Shown(covered_, covered_sample_)) {
    detail = Text("luma %.0f/%.0f", last_.luma_left, last_.luma_right) +
             Text(", edges %.1f/%.1f", last_.edges_left, last_.edges_right) +
             (last_.matched >= 0.0 ? Text(", %.0f %% matched", 100.0 * last_.matched) : std::string());
    return SightReason::kCovered;
  }
  detail.clear();
  return SightReason::kNone;
}

}  // namespace tron_vision
