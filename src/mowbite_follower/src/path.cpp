#include "mowbite_follower/path.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mowbite_follower {

namespace {

// Poses closer than this (m) are merged, at the same position they are refused.
constexpr double kMerge = 1e-3;
constexpr double kSamePosition = 1e-9;
// A bend is measured over at least this much path (m), so that how densely the planner set its poses does not count.
constexpr double kBendSpan = 0.1;
// A bend tighter than min_radius is driven over fewer corners, the path cut by at most this much (m).
constexpr double kBendCut = 0.01;

double DistanceToSegment(const Pose2& p, const Pose2& a, const Pose2& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

}  // namespace

double NormalizeAngle(double angle) {
  angle = std::fmod(angle, 2.0 * M_PI);
  if (angle > M_PI) angle -= 2.0 * M_PI;
  if (angle <= -M_PI) angle += 2.0 * M_PI;
  return angle;
}

std::string Path::Build(const std::vector<Pose2>& poses, const std::vector<Kind>& kinds, double corner_angle,
                        double min_radius) {
  *this = Path();
  if (poses.size() < 3) return "a path needs at least 3 poses";
  if (!kinds.empty() && kinds.size() != poses.size()) return "kinds must be empty or one per pose";
  for (size_t i = 0; i < poses.size(); i++) {
    const Pose2& p = poses[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {
      return "pose " + std::to_string(i) + " is not finite";
    }
    if (i > 0 && std::hypot(p.x - poses[i - 1].x, p.y - poses[i - 1].y) < kSamePosition) {
      return "pose " + std::to_string(i) + " lies on the one before";
    }
  }
  for (size_t i = 0; i < poses.size(); i++) {
    const Kind kind = kinds.empty() ? Kind::kTransit : kinds[i];
    if (i > 0 && std::hypot(poses[i].x - poses_.back().x, poses[i].y - poses_.back().y) < kMerge) {
      // The end stays where the path ends, with the heading of its last pose.
      if (i + 1 == poses.size() && poses_.size() > 1) {
        poses_.back() = poses[i];
        source_.back() = i;
      }
      continue;
    }
    poses_.push_back(poses[i]);
    kinds_.push_back(kind);
    source_.push_back(i);
  }
  if (poses_.size() < 2) {
    *this = Path();
    return "the poses of the path lie on one point";
  }
  Measure();
  std::vector<bool> sharp;
  std::vector<double> bend = FindCorners(corner_angle, min_radius, &sharp);
  if (Thin(sharp)) {
    Measure();
    bend = FindCorners(corner_angle, min_radius, &sharp);
  }
  const size_t n = poses_.size();
  heading_in_.assign(n, 0.0);
  heading_out_.assign(n, 0.0);
  heading_out_[0] = direction_[0];
  heading_in_[n - 1] = direction_[n - 2];
  for (size_t i = 1; i + 1 < n; i++) {
    if (corner_[i]) {
      heading_in_[i] = direction_[i - 1];
      heading_out_[i] = direction_[i];
    } else {
      // Halfway between the two segments: on an arc of evenly spaced poses that is its tangent.
      const double turn = NormalizeAngle(direction_[i] - direction_[i - 1]);
      heading_in_[i] = heading_out_[i] = NormalizeAngle(direction_[i - 1] + 0.5 * turn);
    }
  }
  // From the bends at both ends, so that a short segment between two small turns does not curve sharply.
  curvature_.assign(n - 1, 0.0);
  for (size_t i = 0; i + 1 < n; i++) curvature_[i] = 0.5 * (bend[i] + bend[i + 1]);
  return "";
}

void Path::Measure() {
  const size_t n = poses_.size();
  s_.assign(n, 0.0);
  length_.assign(n - 1, 0.0);
  direction_.assign(n - 1, 0.0);
  for (size_t i = 0; i + 1 < n; i++) {
    const double dx = poses_[i + 1].x - poses_[i].x;
    const double dy = poses_[i + 1].y - poses_[i].y;
    length_[i] = std::hypot(dx, dy);
    direction_[i] = std::atan2(dy, dx);
    s_[i + 1] = s_[i] + length_[i];
  }
}

std::vector<double> Path::FindCorners(double corner_angle, double min_radius, std::vector<bool>* sharp) {
  const size_t n = poses_.size();
  std::vector<double> turn(n, 0.0);
  sharp->assign(n, false);
  for (size_t i = 1; i + 1 < n; i++) {
    turn[i] = NormalizeAngle(direction_[i] - direction_[i - 1]);
    (*sharp)[i] = std::abs(turn[i]) > corner_angle;
  }
  corner_ = *sharp;
  std::vector<double> bend(n, 0.0);
  for (size_t i = 1; i + 1 < n; i++) {
    if ((*sharp)[i]) continue;
    // Poses a..b around i, widened on the side of the shorter outer segment until the middles of the outer segments
    // lie kBendSpan apart along the path, never across a sharp corner or an end.
    size_t a = i - 1;
    size_t b = i + 1;
    double bent = turn[i];
    auto span = [&] { return 0.5 * (s_[b - 1] + s_[b] - s_[a] - s_[a + 1]); };
    while (span() < kBendSpan) {
      const bool back = a > 0 && !(*sharp)[a];
      const bool ahead = b + 1 < n && !(*sharp)[b];
      if (!back && !ahead) break;
      if (back && (!ahead || length_[a] <= length_[b - 1])) {
        bent += turn[a--];
      } else {
        bent += turn[b++];
      }
    }
    corner_[i] = span() < min_radius * std::abs(bent);
    if (!corner_[i]) bend[i] = bent / span();
  }
  return bend;
}

bool Path::Thin(const std::vector<bool>& sharp) {
  const size_t n = poses_.size();
  auto droppable = [&](size_t i) {
    return corner_[i] && !sharp[i] && kinds_[i] == kinds_[i - 1] && kinds_[i] == kinds_[i + 1];
  };
  std::vector<bool> keep(n, true);
  bool thinned = false;
  for (size_t k = 0; k + 1 < n;) {
    // From pose k on: the furthest pose m that a straight line from k reaches with all droppable poses between
    // within kBendCut.
    size_t m = k + 1;
    while (m + 1 < n && droppable(m)) {
      bool near = true;
      for (size_t q = k + 1; q <= m && near; q++) {
        near = DistanceToSegment(poses_[q], poses_[k], poses_[m + 1]) <= kBendCut;
      }
      if (!near) break;
      m++;
    }
    for (size_t q = k + 1; q < m; q++) keep[q] = false;
    thinned = thinned || m > k + 1;
    k = m;
  }
  if (!thinned) return false;
  size_t to = 0;
  for (size_t i = 0; i < n; i++) {
    if (!keep[i]) continue;
    poses_[to] = poses_[i];
    kinds_[to] = kinds_[i];
    source_[to] = source_[i];
    to++;
  }
  poses_.resize(to);
  kinds_.resize(to);
  source_.resize(to);
  return true;
}

size_t Path::Merged(size_t given) const {
  size_t i = 0;
  while (i + 1 < source_.size() && source_[i + 1] <= given) i++;
  return i;
}

size_t Path::NextStop(size_t i) const {
  for (size_t k = i + 1; k + 1 < poses_.size(); k++) {
    if (corner_[k]) return k;
  }
  return poses_.size() - 1;
}

bool Path::StraightAhead(size_t segment, double length, double angle) const {
  const double from = s_[segment];
  for (size_t i = segment; i < length_.size() && s_[i] < from + length; i++) {
    if (std::abs(NormalizeAngle(direction_[i] - direction_[segment])) > angle) return false;
  }
  return true;
}

Projection Path::Project(double x, double y, size_t first, size_t last) const {
  last = std::min(last, length_.size() - 1);
  first = std::min(first, last);
  Projection best;
  double best_distance = std::numeric_limits<double>::infinity();
  for (size_t i = first; i <= last; i++) {
    const double c = std::cos(direction_[i]);
    const double sn = std::sin(direction_[i]);
    const double rx = x - poses_[i].x;
    const double ry = y - poses_[i].y;
    const double along = rx * c + ry * sn;
    const double t = std::clamp(along / length_[i], 0.0, 1.0);
    const double fx = poses_[i].x + t * length_[i] * c;
    const double fy = poses_[i].y + t * length_[i] * sn;
    const double distance = std::hypot(x - fx, y - fy);
    if (distance > best_distance + 1e-9) continue;
    best_distance = distance;
    best.segment = i;
    best.s = s_[i] + t * length_[i];
    const bool open_end = (i == first && along < 0) || (i == last && along > length_[i]);
    best.along = open_end ? s_[i] + along : best.s;
    const double side = c * ry - sn * rx;
    // Before or past an open end the distance to the line counts, so that it does not grow along the path.
    best.cross = open_end ? side : std::copysign(distance, side);
    best.distance = distance;
    best.heading = NormalizeAngle(heading_out_[i] + t * NormalizeAngle(heading_in_[i + 1] - heading_out_[i]));
    best.curvature = curvature_[i];
  }
  return best;
}

}  // namespace mowbite_follower
