#include "mowbite_logic/station_keep_out.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

namespace {

// m between the points of an outline that are checked, and rad between the headings of a turn on the spot.
constexpr double kEdgeStep = 0.05;
constexpr double kTurnStep = 3.0 * M_PI / 180.0;
// rad from which a turn may go either way round: every heading is checked.
constexpr double kEitherWay = 165.0 * M_PI / 180.0;
// m a way that begins with the body in the keep-out may get deeper into it than it stands, for the steps of the check.
constexpr double kStartSlack = 0.02;

double Cross(const Point2& o, const Point2& a, const Point2& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

// Counterclockwise, without points on its edges.
Ring Hull(Ring points) {
  std::sort(points.begin(), points.end(),
            [](const Point2& a, const Point2& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  Ring hull(2 * points.size());
  size_t k = 0;
  for (size_t i = 0; i < points.size(); i++) {
    while (k >= 2 && Cross(hull[k - 2], hull[k - 1], points[i]) <= 0) k--;
    hull[k++] = points[i];
  }
  for (size_t i = points.size() - 1, lower = k + 1; i-- > 0;) {
    while (k >= lower && Cross(hull[k - 2], hull[k - 1], points[i]) <= 0) k--;
    hull[k++] = points[i];
  }
  hull.resize(k > 1 ? k - 1 : k);
  return hull;
}

// A counterclockwise convex ring with every edge moved d m outwards. A corner sharper than a right angle is cut
// square, so nothing of the true outline lies outside.
Ring Grown(const Ring& ring, double d) {
  Ring out;
  const size_t n = ring.size();
  for (size_t i = 0; i < n; i++) {
    const Point2& before = ring[(i + n - 1) % n];
    const Point2& at = ring[i];
    const Point2& after = ring[(i + 1) % n];
    const double l1 = std::hypot(at.x - before.x, at.y - before.y);
    const double l2 = std::hypot(after.x - at.x, after.y - at.y);
    const Point2 e1{(at.x - before.x) / l1, (at.y - before.y) / l1};
    const Point2 e2{(after.x - at.x) / l2, (after.y - at.y) / l2};
    const Point2 n1{e1.y, -e1.x};
    const Point2 n2{e2.y, -e2.x};
    const double dot = n1.x * n2.x + n1.y * n2.y;
    if (dot >= 0) {
      out.push_back({at.x + d * (n1.x + n2.x) / (1 + dot), at.y + d * (n1.y + n2.y) / (1 + dot)});
    } else {
      out.push_back({at.x + d * (n1.x + e1.x), at.y + d * (n1.y + e1.y)});
      out.push_back({at.x + d * (n2.x - e2.x), at.y + d * (n2.y - e2.y)});
    }
  }
  return out;
}

double PointToSegment(const Point2& p, const Point2& a, const Point2& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  const double t = len2 > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0.0, 1.0) : 0.0;
  return std::hypot(a.x + t * dx - p.x, a.y + t * dy - p.y);
}

// m p lies inside the ring, 0 outside of it.
double Depth(const Ring& ring, const Point2& p) {
  if (!InsideRing(ring, p.x, p.y)) return 0.0;
  double least = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < ring.size(); i++) {
    least = std::min(least, PointToSegment(p, ring[i], ring[(i + 1) % ring.size()]));
  }
  return least;
}

// The corners of the ring and points at most kEdgeStep apart along its edges.
Ring Sampled(const Ring& ring) {
  Ring out;
  for (size_t i = 0; i < ring.size(); i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % ring.size()];
    const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / kEdgeStep)));
    for (int s = 0; s < steps; s++) out.push_back({a.x + (b.x - a.x) * s / steps, a.y + (b.y - a.y) * s / steps});
  }
  return out;
}

Point2 ToMap(const Point2& p, double x, double y, double heading) {
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
}

Point2 ToBody(const Point2& p, double x, double y, double heading) {
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  return {c * (p.x - x) + s * (p.y - y), -s * (p.x - x) + c * (p.y - y)};
}

double Reach(const Ring& ring, const Point2& from) {
  double reach = 0;
  for (const Point2& p : ring) reach = std::max(reach, std::hypot(p.x - from.x, p.y - from.y));
  return reach;
}

}  // namespace

Ring StationKeepOut(const DockPose& station, bool contacts_back, const Ring& footprint, double contact_x,
                    double clearance) {
  Ring docked = footprint;
  if (docked.size() < 3) {
    if (contact_x == 0) return {};
    const double far = contact_x + (contact_x < 0 ? -kStationDepth : kStationDepth);
    docked = {{contact_x, -kStationHalfWidth},
              {contact_x, kStationHalfWidth},
              {far, kStationHalfWidth},
              {far, -kStationHalfWidth}};
  }
  const Ring hull = Hull(std::move(docked));
  if (hull.size() < 3) return {};
  const double facing = contacts_back ? station.heading + M_PI : station.heading;
  Ring out;
  for (const Point2& p : clearance > 0 ? Grown(hull, clearance) : hull) {
    out.push_back(ToMap(p, station.x, station.y, facing));
  }
  return out;
}

std::string StationOnWay(const Ring& keep_out, const Ring& body, double start_heading, const std::vector<DockPose>& way,
                         double tolerance) {
  if (keep_out.size() < 3 || body.size() < 3) return "";
  const Ring body_points = Sampled(body);
  const Ring station_points = Sampled(keep_out);
  const Point2& corner = keep_out.front();
  const double near = Reach(body, {0.0, 0.0}) + Reach(keep_out, corner);
  // m the body reaches into the keep-out with base_link at (x, y) facing heading.
  const auto depth_at = [&](double x, double y, double heading) {
    double deepest = 0;
    for (const Point2& p : body_points) deepest = std::max(deepest, Depth(keep_out, ToMap(p, x, y, heading)));
    for (const Point2& p : station_points) deepest = std::max(deepest, Depth(body, ToBody(p, x, y, heading)));
    return deepest;
  };
  // A mower that stands in the clearance around the station may leave it, never get deeper into it. Further in it
  // stands in the station itself: no planned way from there.
  double allowed = tolerance;
  if (!way.empty()) {
    const double start = depth_at(way.front().x, way.front().y, start_heading);
    if (start > kStationClearance) {
      char text[120];
      std::snprintf(text, sizeof(text), "the body stands %.2f m in the docking station", start - kStationClearance);
      return text;
    }
    if (start > 0) allowed = std::max(allowed, start + kStartSlack);
  }
  double before = start_heading;
  for (size_t i = 0; i < way.size(); i++) {
    const DockPose& pose = way[i];
    const double turn = std::remainder(pose.heading - before, 2 * M_PI);
    const double from = before;
    before = pose.heading;
    if (std::hypot(pose.x - corner.x, pose.y - corner.y) > near) {
      allowed = tolerance;
      continue;
    }
    const double sweep = std::abs(turn) > kEitherWay ? 2 * M_PI : turn;
    const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(sweep) / kTurnStep)));
    double deepest = 0;
    for (int s = 0; s <= steps; s++) {
      deepest = std::max(deepest, depth_at(pose.x, pose.y, from + sweep * s / steps));
    }
    if (deepest > allowed) {
      char text[160];
      std::snprintf(text, sizeof(text), "at pose %zu of %zu the body would reach %.2f m into the docking station", i,
                    way.size(), deepest);
      return text;
    }
    // Out of the clearance it keeps out of it like any other way.
    if (deepest <= tolerance) allowed = tolerance;
  }
  return "";
}

}  // namespace mowbite_logic
