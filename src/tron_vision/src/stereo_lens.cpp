#include "tron_vision/stereo_lens.h"

#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <vector>

namespace tron_vision {

namespace {

constexpr double kMaxTheta = 89.0 * M_PI / 180.0;
constexpr int kNewtonSteps = 30;
constexpr double kTolerance = 1e-10;

double Distorted(const FisheyeLens& l, double theta) {
  const double t2 = theta * theta;
  return theta * (1.0 + t2 * (l.k1 + t2 * (l.k2 + t2 * (l.k3 + t2 * l.k4))));
}

double Slope(const FisheyeLens& l, double theta) {
  const double t2 = theta * theta;
  return 1.0 + t2 * (3.0 * l.k1 + t2 * (5.0 * l.k2 + t2 * (7.0 * l.k3 + t2 * 9.0 * l.k4)));
}

bool CheckLens(const char* name, const EyeLens& l, uint32_t width, uint32_t height, std::string& error) {
  const Point2 c = Center(l);
  if (!(FocalX(l) > 0.0 && FocalY(l) > 0.0) || !(c.x > 0.0 && c.x < width) || !(c.y > 0.0 && c.y < height)) {
    error = std::string(name) + ": focal length or center outside the image";
    return false;
  }
  // The middles of the edges must map back to rays; the corners may lie beyond what the model holds.
  const double w = width - 1.0;
  const double h = height - 1.0;
  for (const Point2& p : {Point2{0.0, c.y}, Point2{w, c.y}, Point2{c.x, 0.0}, Point2{c.x, h}}) {
    Point2 ray;
    if (!ToRay(l, p, ray)) {
      error = std::string(name) + ": the distortion folds back inside the image";
      return false;
    }
  }
  return true;
}

}  // namespace

Point2 ToPixel(const FisheyeLens& lens, const Point2& ray) {
  const double r = std::hypot(ray.x, ray.y);
  const double scale = r > 1e-12 ? Distorted(lens, std::atan(r)) / r : 1.0;
  return {lens.fx * ray.x * scale + lens.cx, lens.fy * ray.y * scale + lens.cy};
}

bool ToRay(const FisheyeLens& lens, const Point2& pixel, Point2& ray) {
  if (!(lens.fx > 0.0 && lens.fy > 0.0)) return false;
  const double xd = (pixel.x - lens.cx) / lens.fx;
  const double yd = (pixel.y - lens.cy) / lens.fy;
  const double rd = std::hypot(xd, yd);
  if (rd < 1e-12) {
    ray = {xd, yd};
    return true;
  }
  double theta = std::min(rd, kMaxTheta);
  bool converged = false;
  for (int i = 0; i < kNewtonSteps; i++) {
    const double slope = Slope(lens, theta);
    if (slope <= 0.0) return false;
    const double step = (Distorted(lens, theta) - rd) / slope;
    theta -= step;
    if (!(theta > 0.0 && theta < kMaxTheta)) return false;
    if (std::abs(step) < kTolerance) {
      converged = true;
      break;
    }
  }
  if (!converged || Slope(lens, theta) <= 0.0) return false;
  const double scale = std::tan(theta) / rd;
  ray = {xd * scale, yd * scale};
  return true;
}

Point2 ToPixel(const EyeLens& lens, const Point2& ray) {
  return std::visit([&ray](const auto& l) { return ToPixel(l, ray); }, lens);
}

bool ToRay(const EyeLens& lens, const Point2& pixel, Point2& ray) {
  return std::visit([&](const auto& l) { return ToRay(l, pixel, ray); }, lens);
}

Point2 Center(const EyeLens& lens) {
  return std::visit([](const auto& l) { return Point2{l.cx, l.cy}; }, lens);
}

double FocalX(const EyeLens& lens) {
  return std::visit([](const auto& l) { return l.fx; }, lens);
}

double FocalY(const EyeLens& lens) {
  return std::visit([](const auto& l) { return l.fy; }, lens);
}

bool CheckStereoCalibration(const StereoCalibration& c, std::string& error) {
  if (c.width == 0 || c.height == 0) {
    error = "no image size";
    return false;
  }
  if (!CheckLens("left", c.left, c.width, c.height, error) || !CheckLens("right", c.right, c.width, c.height, error)) {
    return false;
  }
  const double* r = c.rotation;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      const double dot = r[3 * i] * r[3 * j] + r[3 * i + 1] * r[3 * j + 1] + r[3 * i + 2] * r[3 * j + 2];
      if (std::abs(dot - (i == j ? 1.0 : 0.0)) > 1e-3) {
        error = "rotation is not a rotation";
        return false;
      }
    }
  }
  const double baseline = std::sqrt(c.translation[0] * c.translation[0] + c.translation[1] * c.translation[1] +
                                    c.translation[2] * c.translation[2]);
  // The right eye lies to the right of the left one, a few cm away.
  if (!(baseline > 0.02 && baseline < 0.2) || !(c.translation[0] < 0.0)) {
    error = "translation does not put the right eye 2 to 20 cm to the right";
    return false;
  }
  return true;
}

bool ReadStereoCalibration(const std::string& path, StereoCalibration& calibration, std::string& error) {
  std::ifstream in(path);
  if (!in) {
    error = path + " missing";
    return false;
  }
  // The lens lines are checked once the model is known, which may come after them.
  std::map<std::string, size_t> counts = {{"size", 2}, {"left", 0}, {"right", 0}, {"rotation", 9},
                                          {"translation", 3}};
  std::map<std::string, std::vector<double>> values;
  std::map<std::string, int> numbers_at;
  std::string model;
  std::string line;
  int number = 0;
  while (std::getline(in, line)) {
    number++;
    line = line.substr(0, line.find('#'));
    std::istringstream words(line);
    std::string name;
    if (!(words >> name)) continue;
    if (name == "model") {
      std::string rest;
      if (!model.empty() || !(words >> model) || (words >> rest) || (model != "fisheye" && model != "plumb_bob")) {
        error = path + ":" + std::to_string(number) + ": model is fisheye or plumb_bob, once";
        return false;
      }
      continue;
    }
    const auto expected = counts.find(name);
    if (expected == counts.end() || values.count(name) > 0) {
      error = path + ":" + std::to_string(number) + ": unknown or repeated " + name;
      return false;
    }
    std::vector<double> numbers;
    double v = 0.0;
    while (words >> v) numbers.push_back(v);
    if (!words.eof() || (expected->second > 0 && numbers.size() != expected->second)) {
      error = path + ":" + std::to_string(number) + ": " + name + " needs " + std::to_string(expected->second) +
              " numbers";
      return false;
    }
    values[name] = numbers;
    numbers_at[name] = number;
  }
  const bool fisheye = model != "plumb_bob";
  counts["left"] = counts["right"] = fisheye ? 8 : 9;
  for (const auto& [name, count] : counts) {
    if (values.count(name) == 0) {
      error = path + ": no " + name;
      return false;
    }
    if (values[name].size() != count) {
      error = path + ":" + std::to_string(numbers_at[name]) + ": " + name + " needs " + std::to_string(count) +
              " numbers";
      return false;
    }
  }
  StereoCalibration c;
  const auto& size = values["size"];
  if (!(size[0] >= 1.0 && size[0] <= 8192.0 && size[1] >= 1.0 && size[1] <= 8192.0)) {
    error = path + ": size out of range";
    return false;
  }
  c.width = static_cast<uint32_t>(size[0]);
  c.height = static_cast<uint32_t>(size[1]);
  const auto lens = [fisheye](const std::vector<double>& v) -> EyeLens {
    if (fisheye) return FisheyeLens{v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]};
    return LensModel{v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]};
  };
  c.left = lens(values["left"]);
  c.right = lens(values["right"]);
  for (int i = 0; i < 9; i++) c.rotation[i] = values["rotation"][i];
  for (int i = 0; i < 3; i++) c.translation[i] = values["translation"][i];
  if (!CheckStereoCalibration(c, error)) {
    error = path + ": " + error;
    return false;
  }
  calibration = c;
  return true;
}

namespace {

constexpr uint32_t kFactoryMarker = 0x56781234;
constexpr size_t kFactoryLeft = 0x4c;
constexpr size_t kFactoryRight = 0x70;
constexpr size_t kFactoryPose = 0x94;
constexpr uint32_t kFactoryWidth = 640;
constexpr uint32_t kFactoryHeight = 480;
// How far the center of a factory eye may lie from the middle of the image, and the range of its focal length, as a
// share of the width: a block of another layout gives numbers far outside.
constexpr double kFactoryCenterShare = 0.1;
constexpr double kFactoryFocalMin = 0.4;
constexpr double kFactoryFocalMax = 1.5;
// The eyes are built parallel; a turn between them above this (rad) is no calibration either.
constexpr double kFactoryMaxTurn = 0.1;

uint32_t U32At(const std::vector<uint8_t>& b, size_t at) {
  return static_cast<uint32_t>(b[at]) | static_cast<uint32_t>(b[at + 1]) << 8 | static_cast<uint32_t>(b[at + 2]) << 16 |
         static_cast<uint32_t>(b[at + 3]) << 24;
}

double F32At(const std::vector<uint8_t>& b, size_t at) {
  const uint32_t bits = U32At(b, at);
  float v = 0.0f;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

LensModel FactoryEye(const std::vector<uint8_t>& b, size_t at) {
  double v[9];
  for (int i = 0; i < 9; i++) v[i] = F32At(b, at + 4 * i);
  // The block holds k3 before p1 and p2.
  return LensModel{v[0], v[1], v[2], v[3], v[4], v[5], v[7], v[8], v[6]};
}

// Rotation matrix of a rotation vector (axis times angle), row by row.
void RotationOf(const double r[3], double m[9]) {
  const double angle = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
  const double k[3] = {angle > 0.0 ? r[0] / angle : 0.0, angle > 0.0 ? r[1] / angle : 0.0,
                       angle > 0.0 ? r[2] / angle : 0.0};
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const double skew[9] = {0.0, -k[2], k[1], k[2], 0.0, -k[0], -k[1], k[0], 0.0};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) m[3 * i + j] = (i == j ? c : 0.0) + (1.0 - c) * k[i] * k[j] + s * skew[3 * i + j];
  }
}

bool CheckFactoryEye(const char* name, const LensModel& l, std::string& error) {
  const double w = kFactoryWidth;
  const bool centered = std::abs(l.cx - 0.5 * w) < kFactoryCenterShare * w &&
                        std::abs(l.cy - 0.5 * kFactoryHeight) < kFactoryCenterShare * w;
  const bool focal = l.fx > kFactoryFocalMin * w && l.fx < kFactoryFocalMax * w && l.fy > kFactoryFocalMin * w &&
                     l.fy < kFactoryFocalMax * w;
  if (!centered || !focal) {
    error = std::string(name) + ": center or focal length unlike a stereo eye of 640 x 480";
    return false;
  }
  return true;
}

}  // namespace

bool ReadFactoryCalibration(const std::string& path, StereoCalibration& calibration, std::string& error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    error = path + " missing";
    return false;
  }
  const std::vector<uint8_t> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (b.size() < kFactoryBlockBytes || U32At(b, 0) != kFactoryMarker) {
    error = path + ": no calibration block";
    return false;
  }
  StereoCalibration c;
  c.width = kFactoryWidth;
  c.height = kFactoryHeight;
  const LensModel left = FactoryEye(b, kFactoryLeft);
  const LensModel right = FactoryEye(b, kFactoryRight);
  if (!CheckFactoryEye("left", left, error) || !CheckFactoryEye("right", right, error)) {
    error = path + ": " + error;
    return false;
  }
  c.left = left;
  c.right = right;
  double r[3];
  for (int i = 0; i < 3; i++) {
    r[i] = F32At(b, kFactoryPose + 4 * i);
    c.translation[i] = F32At(b, kFactoryPose + 12 + 4 * i) / 1000.0;
  }
  RotationOf(r, c.rotation);
  if (!(std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) < kFactoryMaxTurn)) {
    error = path + ": the eyes are turned against each other";
    return false;
  }
  if (!CheckStereoCalibration(c, error)) {
    error = path + ": " + error;
    return false;
  }
  calibration = c;
  return true;
}

bool ToRightPixel(const StereoCalibration& c, const Point2& left_ray, double depth, Point2& pixel) {
  const double p[3] = {left_ray.x * depth, left_ray.y * depth, depth};
  const double* r = c.rotation;
  const double x = r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + c.translation[0];
  const double y = r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + c.translation[1];
  const double z = r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + c.translation[2];
  if (z <= 1e-6) return false;
  pixel = ToPixel(c.right, {x / z, y / z});
  return true;
}

double DisparityAtOneMeter(const StereoCalibration& c) {
  return FocalX(c.left) * std::sqrt(c.translation[0] * c.translation[0] + c.translation[1] * c.translation[1] +
                               c.translation[2] * c.translation[2]);
}

}  // namespace tron_vision
