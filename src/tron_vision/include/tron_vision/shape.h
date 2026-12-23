#ifndef TRON_VISION_SHAPE_H
#define TRON_VISION_SHAPE_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "mowbite_obstacles/ground.h"
#include "tron_vision/stereo_depth.h"
#include "tron_vision/stereo_lens.h"

namespace tron_vision {

// Both eyes at half their size, each pixel the sum of 2 x 2 pixels of luma (0 to 1020).
struct HalfPair {
  uint32_t width = 0;
  uint32_t height = 0;
  std::vector<uint16_t> left;
  std::vector<uint16_t> right;
};
void Halve(const StereoPair& pair, HalfPair& half);

struct ShapeParams {
  // A thing stands out from this height above the ground around it on; what lies higher than max_height above it does
  // not count, the mower passes below (m).
  double min_height = 0.15;
  double max_height = 0.45;
  // The ground around a point is what the eyes see within this distance of it (m); its level is the height below which
  // ground_share of those points lie, where a slope of at most max_slope leads there from the ground before it.
  double reach = 0.2;
  double ground_share = 0.15;
  double max_slope = 0.35;
  // The part seen above min_height covers at least this (m^2), with at least so many points.
  double min_area = 0.001;
  int min_points = 10;
  // A larger thing is told in pieces of at most this (m), the nearest max_finds of them.
  double piece = 0.4;
  size_t max_finds = 16;
  // Looks this far ahead of the camera and to each side (m).
  double range_max = 2.5;
  double side_max = 1.2;
  // A patch whose luma changes less than min_contrast from pixel to pixel along the row (mean, grey steps) has too
  // little texture. The best match costs less than uniqueness times the best one elsewhere, and less than chance times
  // the mean of all: noise matches somewhere too, but not that much better.
  double min_contrast = 0.7;
  double uniqueness = 0.85;
  double chance = 0.6;
  // The rows of the eyes fit to about a tenth. What leans so far that a whole row between them would move its match by
  // more than this share of it, as a wire or the top of a wall far away, has no depth; nearby it may lean farther.
  double max_slip = 0.5;
  // The ground counts as seen up to where in each third of the way of the mower more than min_seen of the points lie on
  // it, and min_ground of all there with a depth. Farther on something hides it, it has no texture or the matches are
  // wrong.
  double min_seen = 0.03;
  double min_ground = 0.7;
  // Error of the disparity (px of the whole image) and of a ray (rad), for the spread of a place.
  double disparity_error_px = 0.35;
  double ray_error = 0.0045;
};

// A thing that stands out of the ground, or a piece of a larger one.
struct ShapeFind {
  // The middle of its footprint in base_link, one radius behind its front, and the radius (m).
  mowbite_obstacles::Spot spot;
  double radius = 0.0;
  // Above the ground around it (m), NaN for one that reaches max_height.
  double height = 0.0;
  // From the camera along the ground to its front (m).
  double range = 0.0;
  // It begins nearer than the eyes see.
  bool cut_bottom = false;
  // In pixels of the left eye.
  PixelBox box;
};

struct ShapeResult {
  // How far ahead the eyes saw the ground in the way of the mower (m from the camera along it); 0 when not at all.
  double range = 0.0;
  // The nearest first.
  std::vector<ShapeFind> finds;
  // How long it took (s).
  double run_s = 0.0;
};

// Finds what stands out of the ground from the depth of both eyes alone: without a model, and without saying what it
// is. Each point is compared with the ground right around it, so neither a slope nor a nodding mower stands out.
class ShapeFinder {
 public:
  // The ground lies flat, wheel_radius below base_link. False with the reason when the eyes do not see it ahead.
  bool Prepare(const StereoCalibration& calibration, const mowbite_obstacles::Mount& mount, double wheel_radius,
               const ShapeParams& params, std::string& error);
  // An empty result for a pair of another size than the calibration.
  ShapeResult Find(const HalfPair& half);

 private:
  // Where a pixel of the level image comes from in the half image: the upper left of four pixels and the weights of
  // the right and the lower ones in 32nds; at < 0 outside.
  struct Tap {
    int32_t at = -1;
    uint16_t right = 0;
    uint16_t low = 0;
  };
  // The columns of a row whose whole patch lies inside the image; none with last < first.
  struct Span {
    int first = 0;
    int last = -1;
  };
  // A point in the frame of base_link moved below the camera onto the ground: ahead, to the left and up (m).
  struct Point {
    float ahead = 0.0F;
    float side = 0.0F;
    float up = 0.0F;
    // Above the ground around it, set for a point that stands out.
    float rise = 0.0F;
    uint16_t column = 0;
    uint16_t row = 0;
  };

  void MapEye(const EyeLens& lens, const double (&turn)[9], std::vector<Tap>& taps, std::vector<Span>& spans) const;
  void Level(const std::vector<uint16_t>& half, const std::vector<Tap>& taps, std::vector<uint8_t>& level);
  void Match();
  bool Slips(int x, int y, int disparity) const;
  void DropLonely();
  void Place();
  void FollowGround();
  void Rise();
  double Seen() const;
  void Group(ShapeResult& result);
  bool Describe(std::vector<uint32_t>& members, ShapeFind& find) const;

  ShapeParams params_;
  StereoCalibration calibration_;
  mowbite_obstacles::Mount mount_;
  // Of the half images, and of the level ones: both eyes seen by one lens without distortion, a point in the same row.
  uint32_t half_width_ = 0;
  uint32_t half_height_ = 0;
  int rows_ = 0;
  double focal_ = 0.0;
  double middle_row_ = 0.0;
  // Focal length times baseline of the level images (px m).
  double per_meter_ = 0.0;
  // A direction (x right, y down, 1 ahead) of the level images in base_link, by columns, and the height of the camera
  // above the ground.
  double turn_[9] = {};
  double camera_up_ = 0.0;
  // The nearest ground the level images show (m from the camera).
  double nearest_ = 0.0;
  std::vector<Tap> left_taps_;
  std::vector<Tap> right_taps_;
  std::vector<Span> left_spans_;
  std::vector<Span> right_spans_;
  int cells_ahead_ = 0;
  int cells_side_ = 0;

  // Work space of Find().
  std::vector<uint16_t> flat_;
  std::vector<uint32_t> sums_;
  std::vector<uint8_t> left_;
  std::vector<uint8_t> right_;
  std::vector<uint32_t> texture_;
  std::vector<uint16_t> columns_;
  std::vector<uint16_t> costs_;
  std::vector<float> disparity_;
  std::vector<float> kept_;
  std::vector<Point> points_;
  std::vector<uint32_t> starts_;
  // Level of the ground in each cell (m above the ground under the mower), and 1 for each point that lies on it.
  std::vector<float> ground_;
  std::vector<uint8_t> on_ground_;
  // By cell, the points in it that stand out.
  std::vector<std::vector<uint32_t>> high_;
};

}  // namespace tron_vision

#endif  // TRON_VISION_SHAPE_H
