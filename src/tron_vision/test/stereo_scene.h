// Computed pictures of the stereo camera: textured ground, flat or rising from somewhere on, with or without grass,
// and upright textured boxes in base_link, seen by both eyes of a calibration, as one YUYV frame with the eyes side by
// side.
#ifndef TRON_VISION_TEST_STEREO_SCENE_H
#define TRON_VISION_TEST_STEREO_SCENE_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "mowbite_obstacles/ground.h"
#include "tron_vision/stereo_lens.h"

namespace tron_vision::test {

// The calibration of the Tron (fisheye, 16.11.), rounded.
inline StereoCalibration TronCalibration() {
  StereoCalibration c;
  c.width = 640;
  c.height = 480;
  c.left = FisheyeLens{446.43, 447.85, 318.99, 232.69, -0.0336, -0.3081, 0.6034, -0.3920};
  c.right = FisheyeLens{445.88, 448.23, 314.35, 231.34, -0.0666, -0.1297, 0.2200, -0.1225};
  const double r[9] = {0.99996, 0.00309, 0.00856, -0.00312, 0.99999, 0.00287, -0.00855, -0.00290, 0.99996};
  for (int i = 0; i < 9; i++) c.rotation[i] = r[i];
  c.translation[0] = -0.06033;
  c.translation[1] = 0.00015;
  c.translation[2] = 0.00325;
  return c;
}

// A block as tron-hwinit copies it from the EEPROM of the stereo module (ReadFactoryCalibration), with numbers like
// those of the first Tron, rounded: each eye fx fy cx cy k1 k2 k3 p1 p2, then rotation vector (rad) and translation
// (mm).
inline std::string FactoryBlock(uint32_t marker = 0x56781234) {
  std::string b(256, '\0');
  const auto put = [&b](size_t at, const std::vector<float>& values) {
    for (size_t i = 0; i < values.size(); i++) std::memcpy(&b[at + 4 * i], &values[i], 4);
  };
  std::memcpy(&b[0], &marker, 4);
  // A pair for another image size before the 640 x 480 one.
  put(0x04, {757.6f, 757.0f, 541.6f, 399.5f, -0.41f, 0.205f, -0.056f, 0.00015f, -0.00038f});
  put(0x28, {751.2f, 750.8f, 538.2f, 397.8f, -0.41f, 0.21f, -0.059f, 0.00009f, -0.00019f});
  put(0x4c, {449.03f, 448.66f, 322.0f, 237.28f, -0.4111f, 0.2053f, -0.05597f, 0.000114f, -0.000392f});
  put(0x70, {445.20f, 444.99f, 320.0f, 236.23f, -0.4134f, 0.2099f, -0.05898f, 0.000061f, -0.000194f});
  put(0x94, {-0.001237f, 0.002635f, -0.002346f, -60.075f, 0.323f, 0.287f});
  return b;
}

struct V3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Rz(yaw) Ry(pitch) Rx(roll) of a vector, as mowbite_obstacles::Mount means it.
inline V3 Turn(const mowbite_obstacles::Mount& m, const V3& v) {
  const double cr = std::cos(m.roll), sr = std::sin(m.roll), cp = std::cos(m.pitch), sp = std::sin(m.pitch);
  const double cy = std::cos(m.yaw), sy = std::sin(m.yaw);
  const V3 a{v.x, cr * v.y - sr * v.z, sr * v.y + cr * v.z};
  const V3 b{cp * a.x + sp * a.z, a.y, -sp * a.x + cp * a.z};
  return {cy * b.x - sy * b.y, sy * b.x + cy * b.y, b.z};
}

// A vector of the frame of the left eye (x right, y down, z ahead) in base_link.
inline V3 CameraToBase(const mowbite_obstacles::Mount& m, const V3& v) {
  return Turn(m, {v.z, -v.x, -v.y});
}

// An upright box standing on the ground: x from near to far, y from right to left, from bottom up to height, both
// higher by rise per meter to the left; a plain one is of one dark luma.
struct Block {
  double near = 0.0;
  double far = 0.0;
  double right = 0.0;
  double left = 0.0;
  double height = 0.0;
  double bottom = 0.0;
  bool plain = false;
  double rise = 0.0;
};

// Rows of blades across the view, 5 cm apart and 1 cm wide, each of a height between low and high.
struct Grass {
  double low = 0.0;
  double high = 0.0;
};

struct Scene {
  StereoCalibration calibration = TronCalibration();
  mowbite_obstacles::Mount mount{0.62, 0.03, 0.19, 0.0, 0.26, 0.0};
  double ground_z = -0.1125;
  std::vector<Block> blocks;
  // The ground rises by slope from slope_from on (x of base_link).
  double slope = 0.0;
  double slope_from = 0.0;
  Grass grass;
  // Size of a cell of the texture (m); with `scales` also of a quarter and of four times that size.
  double cell = 0.01;
  bool scales = false;
  uint8_t sky = 120;

  static uint64_t Hash(double a, double b, double side) {
    const auto i = static_cast<int64_t>(std::floor(a / side));
    const auto j = static_cast<int64_t>(std::floor(b / side));
    uint64_t h = static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ULL ^ static_cast<uint64_t>(j) * 0xC2B2AE3D27D4EB4FULL;
    h ^= h >> 29;
    h *= 0xBF58476D1CE4E5B9ULL;
    return h ^ h >> 32;
  }

  // Luma of a point from a hash of its cell.
  uint8_t Texture(double a, double b) const {
    if (!scales) return static_cast<uint8_t>(40 + Hash(a, b, cell) % 160);
    return static_cast<uint8_t>(40 + (Hash(a, b, 0.25 * cell) % 160 + 2 * (Hash(a, b, cell) % 160) +
                                      Hash(a, b, 4.0 * cell) % 160) / 4);
  }

  double GroundAt(double x) const {
    return ground_z + slope * std::max(0.0, x - slope_from);
  }

  // Where along the ray it meets the ground; infinite for none.
  double MeetsGround(const V3& origin, const V3& dir) const {
    double t = (ground_z - origin.z) / dir.z;
    if (dir.z < -1e-9 && t > 0.0 && (slope == 0.0 || origin.x + t * dir.x <= slope_from)) return t;
    t = (ground_z + slope * (origin.x - slope_from) - origin.z) / (dir.z - slope * dir.x);
    if (slope != 0.0 && t > 0.0 && origin.x + t * dir.x >= slope_from) return t;
    return std::numeric_limits<double>::infinity();
  }

  // The first blade a ray meets nearer than `until`.
  bool MeetsGrass(const V3& origin, const V3& dir, double until, uint8_t* value) const {
    if (grass.high <= 0.0 || dir.x < 1e-9) return false;
    for (double x = std::ceil((origin.x + 0.1) / 0.05) * 0.05; x < origin.x + std::min(until * dir.x, 6.0); x += 0.05) {
      const double t = (x - origin.x) / dir.x;
      const double y = origin.y + t * dir.y;
      const double z = origin.z + t * dir.z - GroundAt(x);
      if (z > grass.high) continue;
      const double share = static_cast<double>(Hash(x + 0.01, y, 0.01) % 100) / 100.0;
      if (z > grass.low + (grass.high - grass.low) * share) continue;
      *value = Texture(y + 31.0 * x, z);
      return true;
    }
    return false;
  }

  // What a ray from `origin` along `dir` (base_link) meets first.
  uint8_t Trace(const V3& origin, const V3& dir) const {
    double best = MeetsGround(origin, dir);
    uint8_t value = std::isfinite(best) ? Texture(origin.x + best * dir.x, origin.y + best * dir.y) : sky;
    for (const Block& b : blocks) {
      // The face towards the camera.
      if (std::abs(dir.x) < 1e-9) continue;
      const double t = (b.near - origin.x) / dir.x;
      const double y = origin.y + t * dir.y;
      const double z = origin.z + t * dir.z - GroundAt(b.near) - b.rise * (y - b.right);
      if (t > 0.0 && t < best && y >= b.right && y <= b.left && z >= b.bottom && z <= b.height) {
        best = t;
        value = b.plain ? 45 : Texture(y + 7.0, z);
      }
    }
    MeetsGrass(origin, dir, best, &value);
    return value;
  }

  // Where an eye stands in base_link.
  V3 Origin(bool right) const {
    if (!right) return {mount.x, mount.y, mount.z};
    // Center of the right eye in the left frame: -R^T T.
    const double* r = calibration.rotation;
    const double* t = calibration.translation;
    const V3 center{-(r[0] * t[0] + r[3] * t[1] + r[6] * t[2]), -(r[1] * t[0] + r[4] * t[1] + r[7] * t[2]),
                    -(r[2] * t[0] + r[5] * t[1] + r[8] * t[2])};
    const V3 c = CameraToBase(mount, center);
    return {mount.x + c.x, mount.y + c.y, mount.z + c.z};
  }

  // What an eye sees along the ray of a place in its image.
  uint8_t Sample(double x, double y, const V3& origin, bool right) const {
    Point2 ray;
    if (!ToRay(right ? calibration.right : calibration.left, {x, y}, ray)) return sky;
    // A ray of the right eye turned into the frame of the left one: R^T d.
    const double* r = calibration.rotation;
    const V3 d = right ? V3{r[0] * ray.x + r[3] * ray.y + r[6], r[1] * ray.x + r[4] * ray.y + r[7],
                            r[2] * ray.x + r[5] * ray.y + r[8]}
                       : V3{ray.x, ray.y, 1.0};
    return Trace(origin, CameraToBase(mount, d));
  }

  // Mean of 2 x 2 rays across a pixel, like the blur of a lens.
  uint8_t Pixel(double x, double y, const V3& origin, bool right) const {
    int sum = 0;
    for (const double dy : {-0.25, 0.25}) {
      for (const double dx : {-0.25, 0.25}) sum += Sample(x + dx, y + dy, origin, right);
    }
    return static_cast<uint8_t>((sum + 2) / 4);
  }

  // Both eyes as YUYV, 4 * width bytes per line, chroma 128.
  std::vector<uint8_t> Render() const {
    const uint32_t w = calibration.width;
    const uint32_t h = calibration.height;
    std::vector<uint8_t> frame(static_cast<size_t>(4) * w * h, 128);
    const V3 left_origin = Origin(false);
    const V3 right_origin = Origin(true);
    for (uint32_t y = 0; y < h; y++) {
      for (uint32_t x = 0; x < w; x++) {
        frame[static_cast<size_t>(y) * 4 * w + 2 * x] = Pixel(x, y, left_origin, false);
        frame[static_cast<size_t>(y) * 4 * w + 2 * w + 2 * x] = Pixel(x, y, right_origin, true);
      }
    }
    return frame;
  }

  // Where a point of base_link lands in the left image; false behind the camera.
  bool Project(const V3& p, Point2& pixel) const {
    mowbite_obstacles::Ray ray;
    if (!mowbite_obstacles::RayOf(mount, {p.x, p.y, p.z}, &ray)) return false;
    pixel = ToPixel(calibration.left, {ray.x, ray.y});
    return true;
  }
};

}  // namespace tron_vision::test

#endif  // TRON_VISION_TEST_STEREO_SCENE_H
