#include "tron_vision/lens_model.h"

#include <cmath>

namespace tron_vision {

namespace {

constexpr int kMaxIterations = 40;
// In units of the focal length; a millionth of a pixel at 1000 px.
constexpr double kSettled = 1e-9;

Point2 Distort(const LensModel& lens, const Point2& ray) {
  const double r2 = ray.x * ray.x + ray.y * ray.y;
  const double radial = 1.0 + r2 * (lens.k1 + r2 * (lens.k2 + r2 * lens.k3));
  Point2 d;
  d.x = ray.x * radial + 2.0 * lens.p1 * ray.x * ray.y + lens.p2 * (r2 + 2.0 * ray.x * ray.x);
  d.y = ray.y * radial + lens.p1 * (r2 + 2.0 * ray.y * ray.y) + 2.0 * lens.p2 * ray.x * ray.y;
  return d;
}

}  // namespace

Point2 ToPixel(const LensModel& lens, const Point2& ray) {
  const Point2 d = Distort(lens, ray);
  return {lens.fx * d.x + lens.cx, lens.fy * d.y + lens.cy};
}

bool ToRay(const LensModel& lens, const Point2& pixel, Point2& ray) {
  if (!(lens.fx > 0.0) || !(lens.fy > 0.0)) return false;
  const Point2 target{(pixel.x - lens.cx) / lens.fx, (pixel.y - lens.cy) / lens.fy};
  // Newton from the undistorted guess. Only a direction where the model still grows outward counts: where its
  // Jacobian turns over, the image folds back and the pixel has no single ray.
  Point2 guess = target;
  for (int i = 0; i < kMaxIterations; i++) {
    const double x = guess.x;
    const double y = guess.y;
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (lens.k1 + r2 * (lens.k2 + r2 * lens.k3));
    const double slope = lens.k1 + r2 * (2.0 * lens.k2 + r2 * 3.0 * lens.k3);
    const double cross = 2.0 * x * y * slope + 2.0 * lens.p1 * x + 2.0 * lens.p2 * y;
    const double jxx = radial + 2.0 * x * x * slope + 2.0 * lens.p1 * y + 6.0 * lens.p2 * x;
    const double jyy = radial + 2.0 * y * y * slope + 6.0 * lens.p1 * y + 2.0 * lens.p2 * x;
    const double det = jxx * jyy - cross * cross;
    if (!(radial > 0.0) || !(det > 0.0)) return false;
    const Point2 d = Distort(lens, guess);
    const double ex = target.x - d.x;
    const double ey = target.y - d.y;
    const double sx = (jyy * ex - cross * ey) / det;
    const double sy = (jxx * ey - cross * ex) / det;
    guess.x += sx;
    guess.y += sy;
    if (std::fabs(sx) < kSettled && std::fabs(sy) < kSettled) {
      ray = guess;
      return true;
    }
  }
  return false;
}

}  // namespace tron_vision
