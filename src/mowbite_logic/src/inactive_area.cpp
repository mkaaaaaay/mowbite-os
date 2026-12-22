#include "mowbite_logic/inactive_area.h"

#include <algorithm>
#include <cmath>

namespace mowbite_logic {

namespace {

// m between the points looked at along an edge, whether an area covers another one and where to leave one.
constexpr double kCoverStep = 0.05;
constexpr double kExitStep = 0.2;
// m two edges the user drew as one may lie apart.
constexpr double kSame = 1e-3;
// m between two exits, and how many are worth asking the planner for.
constexpr double kExitApart = 1.0;
constexpr size_t kExitsMax = 6;
// m an exit with full clearance may be farther than one with the least.
constexpr double kExitDetour = 1.0;

// Points along the edges of the ring at most step apart, (dx, dy) along the edge with length 1.
struct EdgePoint {
  Point2 at;
  double dx;
  double dy;
};
std::vector<EdgePoint> AlongRing(const Ring& ring, double step) {
  std::vector<EdgePoint> points;
  for (size_t i = 0; i < ring.size(); ++i) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % ring.size()];
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (!(length > 0)) continue;
    const double dx = (b.x - a.x) / length;
    const double dy = (b.y - a.y) / length;
    const int steps = static_cast<int>(std::ceil(length / step));
    for (int k = 0; k < steps; ++k) {
      points.push_back({{a.x + dx * length * k / steps, a.y + dy * length * k / steps}, dx, dy});
    }
  }
  return points;
}

}  // namespace

bool DeepInside(const std::vector<Ring>& rings, double x, double y, double depth) {
  return std::any_of(rings.begin(), rings.end(), [&](const Ring& ring) {
    return InsideRing(ring, x, y) && DistanceToRing(ring, x, y) > depth;
  });
}

bool Covers(const Ring& outer, const Ring& inner) {
  if (outer.size() < 3 || inner.size() < 3) return false;
  const std::vector<EdgePoint> points = AlongRing(inner, kCoverStep);
  return std::all_of(points.begin(), points.end(), [&](const EdgePoint& p) {
    return InsideRing(outer, p.at.x, p.at.y) || DistanceToRing(outer, p.at.x, p.at.y) <= kSame;
  });
}

std::vector<Point2> ExitPoints(double x, double y, const std::vector<Ring>& inactive, const std::vector<Ring>& drivable,
                               const std::vector<Ring>& keep_out, double clear) {
  struct Exit {
    Point2 at;
    double room;
    double cost;
  };
  std::vector<Exit> exits;
  for (const Ring& ring : inactive) {
    if (!InsideRing(ring, x, y)) continue;
    for (const EdgePoint& p : AlongRing(ring, kExitStep)) {
      for (const double room : {std::max(clear, kExitLeast), kExitLeast}) {
        // To both sides of the edge: which one lies outside depends on the way round the ring goes.
        for (const double side : {room, -room}) {
          const Point2 at{p.at.x - p.dy * side, p.at.y + p.dx * side};
          exits.push_back({at, room, std::hypot(at.x - x, at.y - y) + (room > kExitLeast ? 0.0 : kExitDetour)});
        }
      }
    }
  }
  std::stable_sort(exits.begin(), exits.end(), [](const Exit& a, const Exit& b) { return a.cost < b.cost; });
  const auto off = [](const std::vector<Ring>& rings, const Exit& exit) {
    return std::none_of(rings.begin(), rings.end(), [&](const Ring& ring) {
      return InsideRing(ring, exit.at.x, exit.at.y) || DistanceToRing(ring, exit.at.x, exit.at.y) < exit.room - 1e-6;
    });
  };
  std::vector<Point2> found;
  for (const Exit& exit : exits) {
    if (found.size() >= kExitsMax) break;
    const bool near = std::any_of(found.begin(), found.end(), [&](const Point2& p) {
      return std::hypot(p.x - exit.at.x, p.y - exit.at.y) < kExitApart;
    });
    if (!near && Reachable(drivable, {}, exit.at.x, exit.at.y) && off(inactive, exit) && off(keep_out, exit)) {
      found.push_back(exit.at);
    }
  }
  return found;
}

}  // namespace mowbite_logic
