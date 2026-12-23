#include "tron_vision/shape.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

namespace tron_vision {

namespace {

using mowbite_obstacles::Ray;
using mowbite_obstacles::Vec3;

// Width of the level images; every second column and row of them gets a depth.
constexpr int kWidth = 320;
constexpr int kStep = 2;
constexpr int kColumns = kWidth / kStep;
constexpr double kMiddleColumn = 0.5 * (kWidth - 1);
// Disparities searched, from infinity to about 0.33 m.
constexpr int kDisparities = 42;
// Half the patch compared, and half the one whose mean is taken off first.
constexpr int kPatch = 3;
constexpr int kMean = 4;
constexpr int kMargin = kPatch + kMean;
constexpr int kPatchPixels = (2 * kPatch + 1) * (2 * kPatch + 1);
// A match within this many steps of the best one is no other one.
constexpr int kSame = 2;
constexpr uint16_t kNoCost = 0xFFFF;
// A point keeps its depth with this many of the eight around it at about the same disparity.
constexpr int kNeighbors = 2;
// The ground is laid out in cells of this side (m); cells up to kGap apart belong to one thing.
constexpr double kCell = 0.05;
constexpr int kGap = 2;
// Half the width of the way of the mower, where the ground has to be seen (m), the parts of it side by side that each
// have to show it, and the grid rows judged together.
constexpr double kWay = 0.3;
constexpr int kParts = 3;
constexpr int kStrip = 8;
// Heights within this around a cell are all ground (m).
constexpr float kEven = 0.06F;
// Spread of the disparity in the level images (px).
constexpr double kNoise = 0.15;

// Of an image `rows` high: at each corner of its pixels the sum of value(y, x) of all above and to the left of it.
constexpr size_t kLine = kWidth + 1;
template <typename Value>
void SumUp(int rows, const Value& value, std::vector<uint32_t>& sums) {
  sums.assign(kLine * (static_cast<size_t>(rows) + 1), 0);
  for (int y = 0; y < rows; y++) {
    const uint32_t* above = &sums[static_cast<size_t>(y) * kLine];
    uint32_t* out = &sums[(static_cast<size_t>(y) + 1) * kLine];
    uint32_t line = 0;
    for (int x = 0; x < kWidth; x++) {
      line += value(y, x);
      out[x + 1] = above[x + 1] + line;
    }
  }
}

// The value below which share of the values lie; the order of values changes.
float Quantile(std::vector<float>& values, double share) {
  const auto at = std::min(values.size() - 1, static_cast<size_t>(share * static_cast<double>(values.size())));
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(at);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

}  // namespace

void Halve(const StereoPair& pair, HalfPair& half) {
  half.width = pair.left.width / 2;
  half.height = pair.left.height / 2;
  const size_t count = static_cast<size_t>(half.width) * half.height;
  const auto eye = [&half, count](const EyeLuma& from, std::vector<uint16_t>& to) {
    to.resize(count);
    for (uint32_t y = 0; y < half.height; y++) {
      const uint8_t* a = from.data + static_cast<size_t>(2 * y) * from.stride;
      const uint8_t* b = a + from.stride;
      uint16_t* out = to.data() + static_cast<size_t>(y) * half.width;
      for (size_t x = 0; x < half.width; x++) {
        out[x] = static_cast<uint16_t>(a[4 * x] + a[4 * x + 2] + b[4 * x] + b[4 * x + 2]);
      }
    }
  };
  eye(pair.left, half.left);
  eye(pair.right, half.right);
}

bool ShapeFinder::Prepare(const StereoCalibration& calibration, const mowbite_obstacles::Mount& mount,
                          double wheel_radius, const ShapeParams& params, std::string& error) {
  params_ = params;
  calibration_ = calibration;
  mount_ = mount;
  half_width_ = calibration.width / 2;
  half_height_ = calibration.height / 2;
  if (!(params.min_height > 0.0 && params.min_height < params.max_height)) {
    error = "the least height does not lie between 0 and " + std::to_string(params.max_height) + " m";
    return false;
  }
  focal_ = 0.5 * FocalX(calibration.left);
  const double* r = calibration.rotation;
  const double* t = calibration.translation;
  // The right eye in the frame of the left one: -R^T t. The columns of the level images run along the line between
  // the eyes, their view as near to that of the left eye as this allows.
  const double c[3] = {-(r[0] * t[0] + r[3] * t[1] + r[6] * t[2]), -(r[1] * t[0] + r[4] * t[1] + r[7] * t[2]),
                       -(r[2] * t[0] + r[5] * t[1] + r[8] * t[2])};
  const double base = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
  if (!(base > 0.0) || !(c[0] > 0.0) || half_width_ == 0 || half_height_ == 0) {
    error = "no pair of eyes";
    return false;
  }
  per_meter_ = focal_ * base;
  const double ex[3] = {c[0] / base, c[1] / base, c[2] / base};
  const double flat = std::sqrt(1.0 - ex[2] * ex[2]);
  const double ez[3] = {-ex[2] * ex[0] / flat, -ex[2] * ex[1] / flat, (1.0 - ex[2] * ex[2]) / flat};
  const double ey[3] = {ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]};
  // A direction of the level images in the frame of the left and of the right eye.
  const double left[9] = {ex[0], ey[0], ez[0], ex[1], ey[1], ez[1], ex[2], ey[2], ez[2]};
  double right[9];
  for (size_t i = 0; i < 3; i++) {
    for (size_t k = 0; k < 3; k++) {
      right[3 * i + k] = r[3 * i] * left[k] + r[3 * i + 1] * left[3 + k] + r[3 * i + 2] * left[6 + k];
    }
  }
  // The same in base_link.
  const Vec3 ahead = RayInBase(mount, Ray{0.0, 0.0});
  const Vec3 x1 = RayInBase(mount, Ray{1.0, 0.0});
  const Vec3 y1 = RayInBase(mount, Ray{0.0, 1.0});
  const double camera[9] = {x1.x - ahead.x, y1.x - ahead.x, ahead.x, x1.y - ahead.y, y1.y - ahead.y, ahead.y,
                            x1.z - ahead.z, y1.z - ahead.z, ahead.z};
  for (size_t i = 0; i < 3; i++) {
    for (size_t k = 0; k < 3; k++) {
      turn_[3 * i + k] = camera[3 * i] * left[k] + camera[3 * i + 1] * left[3 + k] + camera[3 * i + 2] * left[6 + k];
    }
  }
  camera_up_ = mount.z + wheel_radius;
  // From where a thing of max_height shows its top half a meter ahead down to the lower edge of the left eye.
  Point2 edge;
  if (!ToRay(calibration.left, {Center(calibration.left).x, calibration.height - 1.0}, edge)) {
    error = "the left eye has no ray at its lower edge";
    return false;
  }
  const double lowest_down = (edge.x * ey[0] + edge.y * ey[1] + ey[2]) / (edge.x * ez[0] + edge.y * ez[1] + ez[2]);
  middle_row_ = kMargin + std::ceil(std::max(0.0, params_.max_height - camera_up_) / 0.5 * focal_);
  rows_ = static_cast<int>(middle_row_ + std::max(0.0, lowest_down) * focal_) + 1;
  MapEye(calibration.left, left, left_taps_, left_spans_);
  MapEye(calibration.right, right, right_taps_, right_spans_);
  // The lowest row of which both eyes see the middle is the nearest ground.
  int lowest = rows_ - 1;
  const auto open = [](const Span& span) { return span.first <= kWidth / 2 && span.last >= kWidth / 2; };
  while (lowest >= 0 && !(open(left_spans_[lowest]) && open(right_spans_[lowest]))) lowest--;
  const double down = lowest < 0 ? 0.0 : (lowest - middle_row_) / focal_;
  const double fall = -(turn_[7] * down + turn_[8]);
  if (lowest < 0 || !(camera_up_ > 0.0) || !(fall > 0.0)) {
    error = "with this mount the eyes do not see the ground ahead";
    return false;
  }
  const double reach = camera_up_ / fall;
  nearest_ = std::hypot(reach * (turn_[1] * down + turn_[2]), reach * (turn_[4] * down + turn_[5]));
  if (!(nearest_ < params_.range_max)) {
    error = "the nearest ground the eyes see lies beyond the range";
    return false;
  }
  cells_ahead_ = static_cast<int>(std::ceil((params_.range_max + params_.reach) / kCell));
  cells_side_ = 2 * static_cast<int>(std::ceil(params_.side_max / kCell));
  return true;
}

void ShapeFinder::MapEye(const EyeLens& lens, const double (&turn)[9], std::vector<Tap>& taps,
                         std::vector<Span>& spans) const {
  taps.assign(static_cast<size_t>(rows_) * kWidth, Tap{});
  std::vector<Span> inside(static_cast<size_t>(rows_));
  for (int y = 0; y < rows_; y++) {
    const double dy = (y - middle_row_) / focal_;
    for (int x = 0; x < kWidth; x++) {
      const double dx = (x - kMiddleColumn) / focal_;
      const double z = turn[6] * dx + turn[7] * dy + turn[8];
      if (!(z > 0.05)) continue;
      const Point2 ray{(turn[0] * dx + turn[1] * dy + turn[2]) / z, (turn[3] * dx + turn[4] * dy + turn[5]) / z};
      const Point2 pixel = ToPixel(lens, ray);
      const double hx = 0.5 * (pixel.x - 0.5);
      const double hy = 0.5 * (pixel.y - 0.5);
      if (!(hx >= 0.0 && hy >= 0.0 && hx < half_width_ - 1.0 && hy < half_height_ - 1.0)) continue;
      const auto ix = static_cast<int32_t>(hx);
      const auto iy = static_cast<int32_t>(hy);
      Tap& tap = taps[static_cast<size_t>(y) * kWidth + x];
      tap.at = iy * static_cast<int32_t>(half_width_) + ix;
      tap.right = static_cast<uint16_t>(std::lround(32.0 * (hx - ix)));
      tap.low = static_cast<uint16_t>(std::lround(32.0 * (hy - iy)));
    }
    // Grown from the middle column.
    const Tap* row = &taps[static_cast<size_t>(y) * kWidth];
    if (row[kWidth / 2].at < 0) continue;
    Span& span = inside[y];
    span = {kWidth / 2, kWidth / 2};
    while (span.first > 0 && row[span.first - 1].at >= 0) span.first--;
    while (span.last < kWidth - 1 && row[span.last + 1].at >= 0) span.last++;
  }
  spans.assign(static_cast<size_t>(rows_), Span{});
  for (int y = kMargin; y < rows_ - kMargin; y++) {
    Span all{0, kWidth - 1};
    for (int k = y - kMargin; k <= y + kMargin; k++) {
      all.first = std::max(all.first, inside[k].first);
      all.last = std::min(all.last, inside[k].last);
    }
    spans[y] = {all.first + kMargin, all.last - kMargin};
  }
}

// The half image as the level lens sees it, less the mean around each pixel, in quarters of a step of luma around 128.
void ShapeFinder::Level(const std::vector<uint16_t>& half, const std::vector<Tap>& taps, std::vector<uint8_t>& level) {
  const size_t count = taps.size();
  const size_t next = half_width_;
  flat_.resize(count);
  for (size_t i = 0; i < count; i++) {
    const Tap& tap = taps[i];
    if (tap.at < 0) {
      flat_[i] = 0;
      continue;
    }
    const uint16_t* p = half.data() + tap.at;
    const uint32_t upper = p[0] * (32U - tap.right) + p[1] * static_cast<uint32_t>(tap.right);
    const uint32_t lower = p[next] * (32U - tap.right) + p[next + 1] * static_cast<uint32_t>(tap.right);
    flat_[i] = static_cast<uint16_t>((upper * (32U - tap.low) + lower * tap.low + 512U) >> 10);
  }
  SumUp(rows_, [this](int y, int x) { return uint32_t{flat_[static_cast<size_t>(y) * kWidth + x]}; }, sums_);
  constexpr int kArea = (2 * kMean + 1) * (2 * kMean + 1);
  level.assign(count, 128);
  for (int y = kMean; y < rows_ - kMean; y++) {
    const uint16_t* in = &flat_[static_cast<size_t>(y) * kWidth];
    const uint32_t* a = &sums_[static_cast<size_t>(y - kMean) * kLine];
    const uint32_t* b = &sums_[static_cast<size_t>(y + kMean + 1) * kLine];
    uint8_t* out = &level[static_cast<size_t>(y) * kWidth];
    for (int x = kMean; x < kWidth - kMean; x++) {
      const uint32_t sum = b[x + kMean + 1] - b[x - kMean] - a[x + kMean + 1] + a[x - kMean];
      const int off = static_cast<int>(in[x]) - static_cast<int>((sum + kArea / 2) / kArea);
      out[x] = static_cast<uint8_t>(std::clamp(off, -127, 127) + 128);
    }
  }
}

// The disparity of every second pixel by the sum of absolute differences of patches along the row, 0 without a clear
// match that also holds the other way round.
void ShapeFinder::Match() {
  disparity_.assign(static_cast<size_t>(kColumns) * (rows_ / kStep), 0.0F);
  columns_.assign(static_cast<size_t>(kDisparities) * kWidth, 0);
  costs_.assign(static_cast<size_t>(kDisparities) * kWidth, 0);
  // Along the row only: what is even there, as the edge of a roof, has no place in the other eye.
  const auto change = [this](int y, int x) {
    const uint8_t* at = &left_[static_cast<size_t>(y) * kWidth + x];
    return x + 1 < kWidth ? static_cast<uint32_t>(std::abs(at[1] - at[0])) : 0U;
  };
  SumUp(rows_, change, texture_);
  const auto least = static_cast<uint32_t>(std::max(0.0, params_.min_contrast) * 4.0 * kPatchPixels);
  // Adds a row to the sums over the rows of the patch, or takes it off with sign 0xFFFF.
  const auto slide = [this](int y, uint16_t sign) {
    const uint8_t* l = &left_[static_cast<size_t>(y) * kWidth];
    const uint8_t* r = &right_[static_cast<size_t>(y) * kWidth];
    for (int d = 0; d < kDisparities; d++) {
      uint16_t* sum = &columns_[static_cast<size_t>(d) * kWidth + d];
      const uint8_t* from = l + d;
      for (int x = 0; x < kWidth - d; x++) {
        const auto apart = static_cast<uint16_t>(from[x] > r[x] ? from[x] - r[x] : r[x] - from[x]);
        sum[x] = static_cast<uint16_t>(sum[x] + sign * apart);
      }
    }
  };
  for (int y = 0; y < 2 * kPatch; y++) slide(y, 1);
  // Of a row: the best disparity of each column with its cost, the best cost apart from it and the sum of all, and the
  // best disparity of each column of the right eye.
  std::vector<uint16_t> best(kWidth), least_cost(kWidth), next_cost(kWidth), back(kWidth), back_cost(kWidth);
  std::vector<uint32_t> all_costs(kWidth);
  for (int y = kPatch; y < rows_ - kPatch; y++) {
    slide(y + kPatch, 1);
    if (y > kPatch) slide(y - kPatch - 1, 0xFFFF);
    const Span l = left_spans_[y];
    const Span r = right_spans_[y];
    if (y % kStep != 0 || l.last < l.first || r.last < r.first) continue;
    for (int d = 0; d < kDisparities; d++) {
      const uint16_t* sum = &columns_[static_cast<size_t>(d) * kWidth];
      uint16_t* cost = &costs_[static_cast<size_t>(d) * kWidth];
      uint32_t line = 0;
      for (int x = d; x < d + 2 * kPatch; x++) line += sum[x];
      for (int x = d + kPatch; x < kWidth - kPatch; x++) {
        line += sum[x + kPatch];
        cost[x] = static_cast<uint16_t>(line);
        line -= sum[x - kPatch];
      }
    }
    // Calls for each disparity with the costs and the columns whose patch lies inside both eyes; without a branch per
    // column, so that several are done at once.
    const auto each = [this, &l, &r](const auto& row) {
      for (int d = 0; d < kDisparities; d++) {
        row(static_cast<uint16_t>(d), &costs_[static_cast<size_t>(d) * kWidth], std::max(l.first, d + r.first),
            std::min(l.last, d + r.last));
      }
    };
    std::fill(least_cost.begin(), least_cost.end(), kNoCost);
    std::fill(next_cost.begin(), next_cost.end(), kNoCost);
    std::fill(back_cost.begin(), back_cost.end(), kNoCost);
    std::fill(all_costs.begin(), all_costs.end(), 0);
    each([&](uint16_t d, const uint16_t* cost, int first, int last) {
      for (int x = first; x <= last; x++) {
        const bool less = cost[x] < least_cost[x];
        least_cost[x] = less ? cost[x] : least_cost[x];
        best[x] = less ? d : best[x];
      }
      for (int x = first; x <= last; x++) all_costs[x] += cost[x];
      for (int x = first; x <= last; x++) {
        const bool less = cost[x] < back_cost[x - d];
        back_cost[x - d] = less ? cost[x] : back_cost[x - d];
        back[x - d] = less ? d : back[x - d];
      }
    });
    each([&](uint16_t d, const uint16_t* cost, int first, int last) {
      for (int x = first; x <= last; x++) {
        const bool less = (d > best[x] + kSame || d + kSame < best[x]) && cost[x] < next_cost[x];
        next_cost[x] = less ? cost[x] : next_cost[x];
      }
    });
    const uint32_t* a = &texture_[static_cast<size_t>(y - kPatch) * kLine];
    const uint32_t* b = &texture_[static_cast<size_t>(y + kPatch + 1) * kLine];
    float* out = &disparity_[static_cast<size_t>(y / kStep) * kColumns];
    for (int x = l.first + l.first % kStep; x <= l.last; x += kStep) {
      if (b[x + kPatch + 1] - b[x - kPatch] - a[x + kPatch + 1] + a[x - kPatch] < least) continue;
      // The disparities searched for this column; at an end of them the match lies beyond it.
      const int low = std::max(0, x - r.last);
      const int high = std::min(kDisparities - 1, x - r.first);
      const int d = best[x];
      if (high < low || d == low || d == high) continue;
      // Where the right eye looks past a near thing the match is another one, which has a better one itself.
      if (std::abs(back[x - d] - d) > 1) continue;
      const double cost = least_cost[x];
      if (next_cost[x] == kNoCost || !(cost < params_.uniqueness * next_cost[x])) continue;
      if (!(cost * (high - low + 1) < params_.chance * all_costs[x])) continue;
      if (Slips(x, y, d)) continue;
      const uint16_t* here = &costs_[static_cast<size_t>(d) * kWidth + x];
      const double before = here[-kWidth];
      const double after = here[kWidth];
      const double curve = before - 2.0 * cost + after;
      const double off = curve > 0.0 ? std::clamp(0.5 * (before - after) / curve, -0.5, 0.5) : 0.0;
      out[x / kStep] = static_cast<float>(d + off);
    }
  }
}

// Whether what the patch around a pixel of the left eye shows leans too far from upright for a match at this disparity.
bool ShapeFinder::Slips(int x, int y, int disparity) const {
  int along = 0;
  int down = 0;
  for (int v = y - kPatch; v <= y + kPatch; v++) {
    const uint8_t* at = &left_[static_cast<size_t>(v) * kWidth + x];
    for (int u = -kPatch; u <= kPatch; u++) {
      const int step = at[u + 1] - at[u - 1];
      const int drop = at[u + kWidth] - at[u - kWidth];
      along += step * step;
      down += drop * drop;
    }
  }
  const double lean = params_.max_slip * disparity;
  return down > lean * lean * along;
}

// Takes off the points that agree with too few of those around them.
void ShapeFinder::DropLonely() {
  const int rows = rows_ / kStep;
  kept_ = disparity_;
  for (int y = 0; y < rows; y++) {
    for (int x = 0; x < kColumns; x++) {
      const size_t at = static_cast<size_t>(y) * kColumns + x;
      const float own = disparity_[at];
      if (own <= 0.0F) continue;
      int near = 0;
      for (int v = std::max(0, y - 1); v <= std::min(rows - 1, y + 1); v++) {
        for (int u = std::max(0, x - 1); u <= std::min(kColumns - 1, x + 1); u++) {
          const float other = disparity_[static_cast<size_t>(v) * kColumns + u];
          if (other > 0.0F && std::abs(other - own) <= 1.0F) near++;
        }
      }
      // It counts itself.
      if (near <= kNeighbors) kept_[at] = 0.0F;
    }
  }
  disparity_.swap(kept_);
}

// The points ahead, sorted by the cell they lie in; starts_ has the first of each cell.
void ShapeFinder::Place() {
  const size_t cells = static_cast<size_t>(cells_ahead_) * cells_side_;
  starts_.assign(cells + 1, 0);
  points_.clear();
  std::vector<std::pair<uint32_t, Point>> placed;
  placed.reserve(disparity_.size() / 4);
  for (int gy = 0; gy < rows_ / kStep; gy++) {
    const double dy = (gy * kStep - middle_row_) / focal_;
    for (int gx = 0; gx < kColumns; gx++) {
      const float disparity = disparity_[static_cast<size_t>(gy) * kColumns + gx];
      if (disparity <= 0.0F) continue;
      const double depth = per_meter_ / disparity;
      const double dx = (gx * kStep - kMiddleColumn) / focal_;
      const double ahead = depth * (turn_[0] * dx + turn_[1] * dy + turn_[2]);
      const double side = depth * (turn_[3] * dx + turn_[4] * dy + turn_[5]);
      const double up = camera_up_ + depth * (turn_[6] * dx + turn_[7] * dy + turn_[8]);
      const int i = static_cast<int>(std::floor(ahead / kCell));
      const int k = static_cast<int>(std::floor(side / kCell)) + cells_side_ / 2;
      if (i < 0 || i >= cells_ahead_ || k < 0 || k >= cells_side_) continue;
      Point point;
      point.ahead = static_cast<float>(ahead);
      point.side = static_cast<float>(side);
      point.up = static_cast<float>(up);
      point.column = static_cast<uint16_t>(gx * kStep);
      point.row = static_cast<uint16_t>(gy * kStep);
      const auto cell = static_cast<uint32_t>(i * cells_side_ + k);
      placed.emplace_back(cell, point);
      starts_[cell + 1]++;
    }
  }
  for (size_t i = 0; i < cells; i++) starts_[i + 1] += starts_[i];
  points_.resize(placed.size());
  std::vector<uint32_t> next(starts_.begin(), starts_.end() - 1);
  for (const auto& [cell, point] : placed) points_[next[cell]++] = point;
}

// The level of the ground cell by cell, from the mower on and from the middle to the sides: what lies lowest around a
// cell, where a slope leads there from the nearest ground seen before it. Elsewhere it goes on level from that ground:
// what hangs or stands above it is no ground.
void ShapeFinder::FollowGround() {
  constexpr float kEmpty = std::numeric_limits<float>::infinity();
  const size_t cells = static_cast<size_t>(cells_ahead_) * cells_side_;
  std::vector<float> lowest(cells, kEmpty);
  std::vector<float> highest(cells, -kEmpty);
  for (size_t cell = 0; cell < cells; cell++) {
    for (uint32_t n = starts_[cell]; n < starts_[cell + 1]; n++) {
      lowest[cell] = std::min(lowest[cell], points_[n].up);
      highest[cell] = std::max(highest[cell], points_[n].up);
    }
  }
  ground_.assign(cells, 0.0F);
  // Cells since the last ground seen. The mower stands on flat ground up to the nearest the eyes see.
  std::vector<int> unseen(cells, 1);
  const int around = static_cast<int>(std::ceil(params_.reach / kCell));
  const auto step = static_cast<float>(params_.max_slope * kCell);
  const int middle = cells_side_ / 2;
  std::vector<float> ups;
  for (int i = std::max(1, static_cast<int>(nearest_ / kCell)); i < cells_ahead_; i++) {
    const int i0 = std::max(0, i - around), i1 = std::min(cells_ahead_ - 1, i + around);
    for (int n = 0; n < cells_side_; n++) {
      const int k = n % 2 == 0 ? middle + n / 2 : middle - 1 - n / 2;
      const size_t cell = static_cast<size_t>(i) * cells_side_ + k;
      // The cell before it with the least way since ground was seen, the lowest of those.
      size_t from = cell - cells_side_;
      const auto better = [this, &unseen, &from](size_t other) {
        if (unseen[other] < unseen[from] || (unseen[other] == unseen[from] && ground_[other] < ground_[from])) {
          from = other;
        }
      };
      if (k > 0) better(cell - cells_side_ - 1);
      if (k < cells_side_ - 1) better(cell - cells_side_ + 1);
      if (n > 0) better(k < middle ? cell + 1 : cell - 1);
      ground_[cell] = ground_[from];
      unseen[cell] = unseen[from] + 1;
      const int k0 = std::max(0, k - around), k1 = std::min(cells_side_ - 1, k + around);
      float low = kEmpty, high = -kEmpty;
      for (int v = i0; v <= i1; v++) {
        const auto at = static_cast<std::ptrdiff_t>(v) * cells_side_;
        low = std::min(low, *std::min_element(lowest.begin() + at + k0, lowest.begin() + at + k1 + 1));
        high = std::max(high, *std::max_element(highest.begin() + at + k0, highest.begin() + at + k1 + 1));
      }
      if (high < low) continue;
      float level = low;
      if (high - low > kEven) {
        ups.clear();
        for (int v = i0; v <= i1; v++) {
          const uint32_t first = starts_[static_cast<size_t>(v) * cells_side_ + k0];
          const uint32_t last = starts_[static_cast<size_t>(v) * cells_side_ + k1 + 1];
          for (uint32_t p = first; p < last; p++) ups.push_back(points_[p].up);
        }
        level = Quantile(ups, params_.ground_share);
      }
      if (std::abs(level - ground_[from]) > step * static_cast<float>(unseen[cell])) continue;
      ground_[cell] = level;
      unseen[cell] = 0;
    }
  }
  // On a slope the lowest around a cell lies down the hill from it; the highest of those levels around it is its own.
  std::vector<float> across(ground_);
  for (int i = 0; i < cells_ahead_; i++) {
    for (int k = 0; k < cells_side_; k++) {
      const size_t cell = static_cast<size_t>(i) * cells_side_ + k;
      for (int u = std::max(0, k - around); u <= std::min(cells_side_ - 1, k + around); u++) {
        const size_t other = static_cast<size_t>(i) * cells_side_ + u;
        if (unseen[other] == 0) across[cell] = std::max(across[cell], ground_[other]);
      }
    }
  }
  for (int i = 0; i < cells_ahead_; i++) {
    for (int k = 0; k < cells_side_; k++) {
      float& level = ground_[static_cast<size_t>(i) * cells_side_ + k];
      for (int v = std::max(0, i - around); v <= std::min(cells_ahead_ - 1, i + around); v++) {
        level = std::max(level, across[static_cast<size_t>(v) * cells_side_ + k]);
      }
    }
  }
}

// Marks the points that lie on the ground; high_ gets those that stand out of it.
void ShapeFinder::Rise() {
  high_.assign(ground_.size(), {});
  on_ground_.assign(disparity_.size(), 0);
  for (size_t cell = 0; cell < ground_.size(); cell++) {
    for (uint32_t n = starts_[cell]; n < starts_[cell + 1]; n++) {
      const float rise = points_[n].up - ground_[cell];
      if (std::abs(rise) <= kEven) {
        on_ground_[static_cast<size_t>(points_[n].row / kStep) * kColumns + points_[n].column / kStep] = 1;
      }
      if (rise < params_.min_height || rise > params_.max_height) continue;
      points_[n].rise = rise;
      high_[cell].push_back(n);
    }
  }
}

// How far ahead the ground in the way of the mower is seen, from the lower edge of the image on.
double ShapeFinder::Seen() const {
  double range = 0.0;
  // Of the rows judged together: the points with a depth, and of each part all points, those on the ground and how far
  // these reach.
  int rows = 0;
  int placed = 0;
  std::array<int, kParts> total{};
  std::array<int, kParts> level{};
  std::array<double, kParts> reach{};
  const auto seen = [this, &placed, &total, &level] {
    int sum = 0;
    for (int part = 0; part < kParts; part++) {
      if (level[part] <= params_.min_seen * total[part]) return false;
      sum += level[part];
    }
    return sum >= params_.min_ground * placed;
  };
  for (int gy = rows_ / kStep - 1; gy >= 0; gy--) {
    const int y = gy * kStep;
    const Span l = left_spans_[y];
    const Span r = right_spans_[y];
    if (l.last < l.first || r.last < r.first) continue;
    const double dy = (y - middle_row_) / focal_;
    const double fall = -(turn_[7] * dy + turn_[8]);
    const double depth = fall > 0.0 ? camera_up_ / fall : std::numeric_limits<double>::infinity();
    const double ahead = depth * (turn_[1] * dy + turn_[2]);
    if (!(ahead < params_.range_max)) break;
    const double away = std::hypot(ahead, depth * (turn_[4] * dy + turn_[5]));
    // The columns of the way where both eyes see the ground.
    const double half = kWay / depth * focal_;
    const double off = per_meter_ / depth;
    const int first = std::max(l.first, static_cast<int>(std::ceil(std::max(r.first + off, kMiddleColumn - half))));
    const int last = std::min(l.last, static_cast<int>(std::floor(std::min(r.last + off, kMiddleColumn + half))));
    for (int gx = (first + kStep - 1) / kStep; gx * kStep <= last; gx++) {
      const size_t at = static_cast<size_t>(gy) * kColumns + gx;
      const int part = (gx * kStep - first) * kParts / (last - first + 1);
      total[part]++;
      if (disparity_[at] > 0.0F) placed++;
      if (on_ground_[at] == 0) continue;
      level[part]++;
      // The foot of a wall counts as ground too, but lies nearer than ground would in this row.
      reach[part] = std::max(reach[part], away * std::min(1.0, per_meter_ / disparity_[at] / depth));
    }
    if (++rows < kStrip) continue;
    if (!seen()) return range;
    range = *std::min_element(reach.begin(), reach.end());
    rows = placed = 0;
    total = level = {};
  }
  return seen() ? *std::min_element(reach.begin(), reach.end()) : range;
}

// Points that stand out in cells near each other are one thing, told whole or in pieces.
void ShapeFinder::Group(ShapeResult& result) {
  const auto enough = [this](const std::vector<uint32_t>& members) {
    const double side = kStep / focal_;
    double area = 0.0;
    for (const uint32_t n : members) area += side * side * points_[n].ahead * points_[n].ahead;
    return static_cast<int>(members.size()) >= params_.min_points && area >= params_.min_area;
  };
  std::vector<size_t> open;
  for (size_t start = 0; start < high_.size(); start++) {
    if (high_[start].empty()) continue;
    std::vector<uint32_t> members = std::exchange(high_[start], {});
    open.assign(1, start);
    while (!open.empty()) {
      const int i = static_cast<int>(open.back() / cells_side_);
      const int k = static_cast<int>(open.back() % cells_side_);
      open.pop_back();
      for (int v = std::max(0, i - kGap); v <= std::min(cells_ahead_ - 1, i + kGap); v++) {
        for (int u = std::max(0, k - kGap); u <= std::min(cells_side_ - 1, k + kGap); u++) {
          const size_t cell = static_cast<size_t>(v) * cells_side_ + u;
          if (high_[cell].empty()) continue;
          members.insert(members.end(), high_[cell].begin(), high_[cell].end());
          high_[cell].clear();
          open.push_back(cell);
        }
      }
    }
    if (!enough(members)) continue;
    float near = std::numeric_limits<float>::infinity(), far = -near, right = near, left = -near;
    for (const uint32_t n : members) {
      near = std::min(near, points_[n].ahead);
      far = std::max(far, points_[n].ahead);
      right = std::min(right, points_[n].side);
      left = std::max(left, points_[n].side);
    }
    const int deep = std::max(1, static_cast<int>(std::ceil((far - near) / params_.piece)));
    const int wide = std::max(1, static_cast<int>(std::ceil((left - right) / params_.piece)));
    std::vector<std::vector<uint32_t>> pieces(static_cast<size_t>(deep) * wide);
    const auto part = [](float at, float from, float to, int parts) {
      return std::min(parts - 1, static_cast<int>(static_cast<float>(parts) * (at - from) / (to - from + 1e-6F)));
    };
    for (const uint32_t n : members) {
      const int v = part(points_[n].ahead, near, far, deep);
      const int u = part(points_[n].side, right, left, wide);
      pieces[static_cast<size_t>(v) * wide + u].push_back(n);
    }
    for (std::vector<uint32_t>& piece : pieces) {
      ShapeFind find;
      if (!enough(piece) || !Describe(piece, find)) continue;
      result.finds.push_back(find);
    }
  }
  std::sort(result.finds.begin(), result.finds.end(),
            [](const ShapeFind& a, const ShapeFind& b) { return a.range < b.range; });
  if (result.finds.size() > params_.max_finds) result.finds.resize(params_.max_finds);
}

bool ShapeFinder::Describe(std::vector<uint32_t>& members, ShapeFind& find) const {
  std::vector<float> aheads, sides, ups, levels;
  float top = 0.0F;
  double x1 = std::numeric_limits<double>::infinity(), x2 = -x1, y1 = x1;
  const auto width = static_cast<int32_t>(half_width_);
  for (const uint32_t n : members) {
    const Point& p = points_[n];
    aheads.push_back(p.ahead);
    sides.push_back(p.side);
    ups.push_back(p.up);
    levels.push_back(p.up - p.rise);
    top = std::max(top, p.rise);
    const Tap& tap = left_taps_[static_cast<size_t>(p.row) * kWidth + p.column];
    const int32_t column = tap.at % width;
    const int32_t row = tap.at / width;
    const double x = 2.0 * (column + tap.right / 32.0) + 0.5;
    const double y = 2.0 * (row + tap.low / 32.0) + 0.5;
    x1 = std::min(x1, x - kStep);
    x2 = std::max(x2, x + kStep);
    y1 = std::min(y1, y - kStep);
  }
  const double front = Quantile(aheads, 0.2);
  // Noise alone spreads 5 to 95 % of the points over 3.3 sigma.
  const double noise = 3.3 * front * front / per_meter_ * kNoise;
  const double deep = std::max(0.0, Quantile(aheads, 0.95) - Quantile(aheads, 0.05) - noise);
  const double right = Quantile(sides, 0.05);
  const double left = Quantile(sides, 0.95);
  const double side = 0.5 * (right + left);
  find.radius = std::clamp(0.5 * std::max(left - right, deep), 0.02, params_.piece);
  find.height = top > params_.max_height - 0.03 ? std::numeric_limits<double>::quiet_NaN() : top;
  find.range = std::hypot(front, side);
  if (!(find.range > 0.0)) return false;
  const double up = Quantile(ups, 0.5);
  const double level = Quantile(levels, 0.5);
  // The height of base_link above the ground is camera_up_ less the height of the camera in base_link.
  const double zero = mount_.z - camera_up_;
  const Vec3 at{mount_.x + front, mount_.y + side, zero + up};
  Ray ray;
  if (!RayOf(mount_, at, &ray)) return false;
  const double depth = std::sqrt((front * front + side * side + (up - camera_up_) * (up - camera_up_)) /
                                 (1.0 + ray.x * ray.x + ray.y * ray.y));
  const double sigma = depth * depth / DisparityAtOneMeter(calibration_) * params_.disparity_error_px;
  find.spot = StereoSpot(mount_, ray, depth, sigma, params_.ray_error);
  find.spot.x += find.radius * front / find.range;
  find.spot.y += find.radius * side / find.range;
  const double bottom = calibration_.height - 1.0;
  double foot = bottom;
  if (RayOf(mount_, {at.x, at.y, zero + level}, &ray)) {
    foot = std::min(bottom, ToPixel(calibration_.left, {ray.x, ray.y}).y);
  }
  find.cut_bottom = find.range < nearest_ + kCell || foot >= bottom;
  find.box = {std::max(0.0, x1), std::max(0.0, y1), std::min(calibration_.width - 1.0, x2), std::max(foot, y1 + 1.0)};
  return true;
}

ShapeResult ShapeFinder::Find(const HalfPair& half) {
  ShapeResult result;
  if (rows_ == 0 || half.width != half_width_ || half.height != half_height_) return result;
  const auto start = std::chrono::steady_clock::now();
  Level(half.left, left_taps_, left_);
  Level(half.right, right_taps_, right_);
  Match();
  DropLonely();
  Place();
  FollowGround();
  Rise();
  result.range = Seen();
  Group(result);
  result.run_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return result;
}

}  // namespace tron_vision
