#include "mowbite_follower/guard.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <vector>

namespace mowbite_follower {

namespace {

// A closed ring repeats its first point; the checks below work on the open one.
size_t OpenSize(const Ring& ring) {
  size_t n = ring.size();
  if (n > 1 && ring.front().x == ring.back().x && ring.front().y == ring.back().y) n--;
  return n;
}

std::string Format(const char* format, double a, double b) {
  char text[160];
  std::snprintf(text, sizeof(text), format, a, b);
  return text;
}

// rad between the checked positions of a turning body, and m between the checked points of its edge; far below the
// tolerance of such a check (5 degrees at 0.7 m: 1 mm between the arcs).
constexpr double kTurnStep = 5.0 * M_PI / 180.0;
constexpr double kEdgeStep = 0.03;

// The points along the edges of a ring, at most kEdgeStep apart, its corners among them.
std::vector<Point2> EdgePoints(const Ring& ring) {
  const size_t n = OpenSize(ring);
  std::vector<Point2> points;
  for (size_t i = 0; i < n; i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % n];
    const int parts = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / kEdgeStep)));
    for (int k = 0; k < parts; k++) {
      const double t = static_cast<double>(k) / parts;
      points.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
  }
  return points;
}

// Whether any point of the ring may be within reach m of (x, y), by its bounding box.
bool InReach(const Ring& ring, double x, double y, double reach) {
  double x_min = std::numeric_limits<double>::infinity();
  double y_min = x_min;
  double x_max = -x_min;
  double y_max = -x_min;
  for (const Point2& p : ring) {
    x_min = std::min(x_min, p.x);
    x_max = std::max(x_max, p.x);
    y_min = std::min(y_min, p.y);
    y_max = std::max(y_max, p.y);
  }
  return std::hypot(std::max({x_min - x, x - x_max, 0.0}), std::max({y_min - y, y - y_max, 0.0})) <= reach;
}

}  // namespace

bool InsideRing(const Ring& ring, double x, double y) {
  const size_t n = OpenSize(ring);
  bool inside = false;
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

double DistanceToRing(const Ring& ring, double x, double y) {
  const size_t n = OpenSize(ring);
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < n; i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % n];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    const double t = len2 > 0 ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(a.x + t * dx - x, a.y + t * dy - y));
  }
  return best;
}

Geofence::Geofence(std::vector<Ring> allowed, std::vector<Ring> obstacles, double margin, std::vector<Ring> lines,
                   double line_allowance)
    : allowed_(std::move(allowed)),
      obstacles_(std::move(obstacles)),
      margin_(margin),
      lines_(std::move(lines)),
      line_allowance_(line_allowance) {}

void Geofence::SetHard(std::vector<Ring> obstacles, std::vector<bool> area_edges) {
  hard_ = std::move(obstacles);
  hard_edges_ = std::move(area_edges);
}

double Geofence::LineDepth(double x, double y) const {
  double depth = 0;
  for (const auto& ring : lines_) {
    if (InsideRing(ring, x, y)) depth = std::max(depth, DistanceToRing(ring, x, y));
  }
  return depth;
}

std::string Geofence::Problem() const {
  if (allowed_.empty()) return "no allowed area";
  const auto finite = [](const Ring& ring) {
    return std::all_of(ring.begin(), ring.end(),
                       [](const Point2& p) { return std::isfinite(p.x) && std::isfinite(p.y); });
  };
  for (const auto& ring : allowed_) {
    if (!finite(ring)) return "a point of an allowed area is no number";
  }
  for (const auto* list : {&obstacles_, &lines_, &hard_}) {
    for (const auto& ring : *list) {
      if (!finite(ring)) return "a point of an obstacle is no number";
    }
  }
  for (const auto& ring : allowed_) {
    if (OpenSize(ring) < 3) return "an allowed area has fewer than 3 points";
  }
  for (const auto* list : {&obstacles_, &lines_, &hard_}) {
    for (const auto& ring : *list) {
      if (OpenSize(ring) < 3) return "an obstacle has fewer than 3 points";
    }
  }
  if (hard_edges_.size() > allowed_.size()) return "more hard area edges than allowed areas";
  if (!(line_allowance_ >= 0) || !std::isfinite(line_allowance_)) return "the line allowance is no number from 0";
  return "";
}

std::string Geofence::Check(double x, double y) const {
  for (const auto* list : {&obstacles_, &hard_}) {
    for (const auto& ring : *list) {
      if (InsideRing(ring, x, y)) return Format("the mower is in an obstacle at (%.2f, %.2f)", x, y);
    }
  }
  if (const double depth = LineDepth(x, y); depth > line_allowance_) {
    char text[160];
    std::snprintf(text, sizeof(text), "the mower is %.2f m in an obstacle of the map at (%.2f, %.2f), at most %.2f m",
                  depth, x, y, line_allowance_);
    return text;
  }
  double closest = std::numeric_limits<double>::infinity();
  for (const auto& ring : allowed_) {
    if (InsideRing(ring, x, y)) return "";
    closest = std::min(closest, DistanceToRing(ring, x, y));
  }
  if (closest <= margin_) return "";
  char text[160];
  std::snprintf(text, sizeof(text), "the mower is %.2f m outside of the allowed areas at (%.2f, %.2f)", closest, x, y);
  return text;
}

namespace {

// rad between the headings of the body turning at a corner of a line (the planner's footprint.TURN_STEP).
constexpr double kCornerStep = 10.0 * M_PI / 180.0;
// m between the points of an obstacle of the map looked at for what is left beyond its band, and between the points
// of the body and the cells of the bands around a turn.
constexpr double kRestStep = 0.01;
constexpr double kRoomStep = 0.02;

double Radius(const Ring& body) {
  double radius = 0;
  for (const Point2& p : body) radius = std::max(radius, std::hypot(p.x, p.y));
  return radius;
}

bool Crosses(const Point2& a, const Point2& b, const Point2& c, const Point2& d) {
  const auto side = [](const Point2& p, const Point2& q, const Point2& r) {
    return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x) > 0;
  };
  return side(a, b, c) != side(a, b, d) && side(c, d, a) != side(c, d, b);
}

// How far a body reaches over the edges of an obstacle, into it or right through one narrower than that: for each edge
// that meets the body the least way that takes the whole body off it, the most of them.
class EdgeReach {
 public:
  // The body where it is, round centre within radius.
  EdgeReach(const Ring& body, const Pose2& centre, double radius) : body_(body), centre_(centre), radius_(radius) {
    for (size_t i = 0; i < body_.size(); i++) {
      const Point2& a = body_[i];
      const Point2& b = body_[(i + 1) % body_.size()];
      AddNormals(a, b, &normals_);
    }
  }

  double Over(const Ring& ring) const {
    const size_t n = OpenSize(ring);
    double most = 0;
    for (size_t i = 0; i < n; i++) most = std::max(most, OverEdge(ring[i], ring[(i + 1) % n]));
    return most;
  }

 private:
  // A direction and how far the body reaches along it.
  struct Normal {
    double x, y, reach;
  };

  void AddNormals(const Point2& a, const Point2& b, std::vector<Normal>* normals) const {
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (!(length > 0)) return;
    for (const double sign : {1.0, -1.0}) {
      Normal normal{sign * (b.y - a.y) / length, sign * (a.x - b.x) / length, -std::numeric_limits<double>::infinity()};
      for (const Point2& p : body_) normal.reach = std::max(normal.reach, normal.x * p.x + normal.y * p.y);
      normals->push_back(normal);
    }
  }

  double OverEdge(const Point2& a, const Point2& b) const {
    if (DistanceToRing({a, b}, centre_.x, centre_.y) > radius_) return 0;
    // Body and edge apart along any normal of either do not meet; else the least overlap is the way off.
    double least = std::numeric_limits<double>::infinity();
    const auto overlap = [&](const Normal& u) {
      least = std::min(least, u.reach - std::min(u.x * a.x + u.y * a.y, u.x * b.x + u.y * b.y));
    };
    for (const Normal& normal : normals_) overlap(normal);
    std::vector<Normal> own;
    AddNormals(a, b, &own);
    for (const Normal& normal : own) overlap(normal);
    return least > 0 && std::isfinite(least) && Meets(a, b) ? least : 0;
  }

  // In a notch of the body an edge meets nothing.
  bool Meets(const Point2& a, const Point2& b) const {
    if (InsideRing(body_, a.x, a.y) || InsideRing(body_, b.x, b.y)) return true;
    for (size_t i = 0; i < body_.size(); i++) {
      if (Crosses(a, b, body_[i], body_[(i + 1) % body_.size()])) return true;
    }
    return false;
  }

  Ring body_;
  Pose2 centre_;
  double radius_;
  std::vector<Normal> normals_;
};

// The straight way from a to b against the areas: where it leaves the last of them it was in, how far from that one it
// gets before the next or b; 0 where that one has no hard edge.
double PastTheAreaLeft(const Point2& a, const Point2& b, const std::vector<Ring>& areas,
                       const std::vector<size_t>& near, const std::function<bool(size_t)>& hard) {
  const auto at = [&](double t) { return Point2{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}; };
  std::vector<double> crossings{0.0, 1.0};
  for (const size_t k : near) {
    const Ring& ring = areas[k];
    const size_t n = OpenSize(ring);
    for (size_t i = 0; i < n; i++) {
      const Point2& c = ring[i];
      const Point2& d = ring[(i + 1) % n];
      const double across = (b.x - a.x) * (d.y - c.y) - (b.y - a.y) * (d.x - c.x);
      if (across == 0) continue;
      const double t = ((c.x - a.x) * (d.y - c.y) - (c.y - a.y) * (d.x - c.x)) / across;
      const double u = ((c.x - a.x) * (b.y - a.y) - (c.y - a.y) * (b.x - a.x)) / across;
      if (t > 0 && t < 1 && u >= 0 && u <= 1) crossings.push_back(t);
    }
  }
  std::sort(crossings.begin(), crossings.end());
  double most = 0;
  std::vector<size_t> left;
  for (size_t i = 0; i + 1 < crossings.size(); i++) {
    if (crossings[i + 1] - crossings[i] < 1e-9) continue;
    const Point2 middle = at(0.5 * (crossings[i] + crossings[i + 1]));
    std::vector<size_t> in;
    for (const size_t k : near) {
      if (InsideRing(areas[k], middle.x, middle.y)) in.push_back(k);
    }
    if (!in.empty()) {
      left = std::move(in);
      continue;
    }
    const Point2 end = at(crossings[i + 1]);
    double nearest = std::numeric_limits<double>::infinity();
    bool counts = false;
    for (const size_t k : left) {
      const double d = DistanceToRing(areas[k], end.x, end.y);
      if (d < nearest) {
        nearest = d;
        counts = hard(k);
      }
    }
    if (counts) most = std::max(most, nearest);
  }
  return most;
}

// The ring with each edge moved out by d, its corners mitred, at most 2 d out.
Ring Grown(const Ring& ring, double d) {
  const size_t n = OpenSize(ring);
  double twice_area = 0;
  for (size_t i = 0; i < n; i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % n];
    twice_area += a.x * b.y - b.x * a.y;
  }
  const double side = twice_area >= 0 ? 1.0 : -1.0;
  const auto normal = [&](const Point2& a, const Point2& b) {
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    return len > 0 ? Point2{side * (b.y - a.y) / len, -side * (b.x - a.x) / len} : Point2{};
  };
  Ring out;
  for (size_t i = 0; i < n; i++) {
    const Point2 n1 = normal(ring[(i + n - 1) % n], ring[i]);
    const Point2 n2 = normal(ring[i], ring[(i + 1) % n]);
    const double scale = d / std::max(0.5, 1.0 + n1.x * n2.x + n1.y * n2.y);
    out.push_back({ring[i].x + scale * (n1.x + n2.x), ring[i].y + scale * (n1.y + n2.y)});
  }
  return out;
}

double DistanceToSegment(const Point2& a, const Point2& b, const Point2& q) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  const double t = len2 > 0 ? std::clamp(((q.x - a.x) * dx + (q.y - a.y) * dy) / len2, 0.0, 1.0) : 0.0;
  return std::hypot(a.x + t * dx - q.x, a.y + t * dy - q.y);
}

// Whether the body, base_link anywhere from 0 to length m behind (s, l) of base_link's frame, covers that point: the
// body's cut along its heading at l reaches from s - length to s.
bool SweptOver(const Ring& body, double s, double l, double length) {
  const size_t n = OpenSize(body);
  double cuts[64];
  size_t count = 0;
  for (size_t i = 0, j = n - 1; i < n && count < 64; j = i++) {
    const Point2& a = body[i];
    const Point2& b = body[j];
    if ((a.y > l) != (b.y > l)) cuts[count++] = a.x + (l - a.y) * (b.x - a.x) / (b.y - a.y);
  }
  std::sort(cuts, cuts + count);
  for (size_t k = 0; k + 1 < count; k += 2) {
    if (s - length <= cuts[k + 1] && s >= cuts[k]) return true;
  }
  return false;
}

// Whether the band of the body (radius m) takes all but less than kRestArea of the obstacle of the map.
bool BandTakesAll(const Ring& ring, const Ring& body, double radius) {
  double x_min = std::numeric_limits<double>::infinity();
  double y_min = x_min;
  double x_max = -x_min;
  double y_max = -x_min;
  for (const Point2& p : ring) {
    x_min = std::min(x_min, p.x);
    x_max = std::max(x_max, p.x);
    y_min = std::min(y_min, p.y);
    y_max = std::max(y_max, p.y);
  }
  // A point deeper than the body reaches with a circle of kRestStep round it: more than kRestArea left.
  for (double y = y_min; y <= y_max; y += 5 * kRestStep) {
    for (double x = x_min; x <= x_max; x += 5 * kRestStep) {
      if (InsideRing(ring, x, y) && DistanceToRing(ring, x, y) > radius + kRestStep) return false;
    }
  }
  // Two cells left count as more, so that the follower takes it as an edge rather than the planner alone.
  const LineBand band(ring, radius);
  const size_t n = OpenSize(ring);
  int left = 0;
  std::vector<double> cuts;
  for (double y = y_min + kRestStep / 2; y < y_max; y += kRestStep) {
    // Inside along the row: between the 1st and 2nd cut of the ring, the 3rd and 4th, ... (as InsideRing).
    cuts.clear();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
      const Point2& a = ring[i];
      const Point2& b = ring[j];
      if ((a.y > y) != (b.y > y)) cuts.push_back((b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x);
    }
    std::sort(cuts.begin(), cuts.end());
    for (size_t k = 0; k + 1 < cuts.size(); k += 2) {
      for (double x = x_min + kRestStep * (std::ceil((cuts[k] - x_min) / kRestStep - 0.5) + 0.5); x < cuts[k + 1];
           x += kRestStep) {
        if (band.Covers(body, {x, y})) continue;
        if (++left * kRestStep * kRestStep >= 2 * kRestArea) return false;
      }
    }
  }
  return true;
}

// The cells of kRoomStep round (x, y), reach m each way: m the middle of each is beyond the bands of these obstacles
// of the map (its distance from their lines), 0 within or outside of them.
struct BandCells {
  BandCells(double x, double y, double reach, const std::vector<std::pair<const Ring*, const LineBand*>>& lines,
            const Ring& body)
      : x0(x - reach), y0(y - reach), size(static_cast<int>(std::ceil(2 * reach / kRoomStep))) {
    beyond.assign(static_cast<size_t>(size) * size, 0.0);
    for (int j = 0; j < size && !lines.empty(); j++) {
      for (int i = 0; i < size; i++) {
        const Point2 c{x0 + (i + 0.5) * kRoomStep, y0 + (j + 0.5) * kRoomStep};
        double& cell = beyond[static_cast<size_t>(j) * size + i];
        for (const auto& [ring, band] : lines) {
          if (!InsideRing(*ring, c.x, c.y)) continue;
          const double depth = DistanceToRing(*ring, c.x, c.y);
          if (depth > cell && (depth > band->reach || !band->Covers(body, c))) cell = depth;
        }
      }
    }
  }
  double At(const Point2& p) const {
    const int i = static_cast<int>(std::floor((p.x - x0) / kRoomStep));
    const int j = static_cast<int>(std::floor((p.y - y0) / kRoomStep));
    if (i < 0 || j < 0 || i >= size || j >= size) return 0;
    return beyond[static_cast<size_t>(j) * size + i];
  }
  double x0, y0;
  int size;
  std::vector<double> beyond;
};

}  // namespace

LineBand::LineBand(const Ring& line, double reach_m) : reach(reach_m) {
  const size_t n = OpenSize(line);
  double x_min = std::numeric_limits<double>::infinity();
  double y_min = x_min;
  double x_max = -x_min;
  double y_max = -x_min;
  for (size_t i = 0; i < n; i++) {
    const Point2& a = line[i];
    const Point2& b = line[(i + 1) % n];
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length > 1e-9) edges.push_back({a, b, std::atan2(b.y - a.y, b.x - a.x), length});
    x_min = std::min(x_min, a.x);
    x_max = std::max(x_max, a.x);
    y_min = std::min(y_min, a.y);
    y_max = std::max(y_max, a.y);
  }
  if (edges.empty() || !(reach > 0)) return;
  x0 = x_min - reach;
  y0 = y_min - reach;
  columns = static_cast<int>(std::floor((x_max + reach - x0) / reach)) + 1;
  rows = static_cast<int>(std::floor((y_max + reach - y0) / reach)) + 1;
  near.resize(static_cast<size_t>(columns) * rows);
  for (size_t k = 0; k < edges.size(); k++) {
    const Edge& e = edges[k];
    const int i0 = static_cast<int>(std::floor((std::min(e.a.x, e.b.x) - reach - x0) / reach));
    const int i1 = static_cast<int>(std::floor((std::max(e.a.x, e.b.x) + reach - x0) / reach));
    const int j0 = static_cast<int>(std::floor((std::min(e.a.y, e.b.y) - reach - y0) / reach));
    const int j1 = static_cast<int>(std::floor((std::max(e.a.y, e.b.y) + reach - y0) / reach));
    for (int j = std::max(0, j0); j <= std::min(rows - 1, j1); j++) {
      for (int i = std::max(0, i0); i <= std::min(columns - 1, i1); i++) {
        near[static_cast<size_t>(j) * columns + i].push_back(static_cast<int>(k));
      }
    }
  }
}

bool LineBand::Covers(const Ring& body, const Point2& q) const {
  const int i = static_cast<int>(std::floor((q.x - x0) / reach));
  const int j = static_cast<int>(std::floor((q.y - y0) / reach));
  if (near.empty() || i < 0 || j < 0 || i >= columns || j >= rows) return false;
  const auto covers = [&](const Point2& at, double heading) {
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double dx = q.x - at.x;
    const double dy = q.y - at.y;
    return InsideRing(body, c * dx + s * dy, c * dy - s * dx);
  };
  for (const int k : near[static_cast<size_t>(j) * columns + i]) {
    const Edge& e = edges[k];
    if (DistanceToSegment(e.a, e.b, q) > reach) continue;
    const double ux = (e.b.x - e.a.x) / e.length;
    const double uy = (e.b.y - e.a.y) / e.length;
    const double ax = q.x - e.a.x;
    const double ay = q.y - e.a.y;
    if (SweptOver(body, ax * ux + ay * uy, ay * ux - ax * uy, e.length)) return true;
    const double bx = q.x - e.b.x;
    const double by = q.y - e.b.y;
    if (SweptOver(body, -(bx * ux + by * uy), -(by * ux - bx * uy), e.length)) return true;
    // The corner at its end.
    if (std::hypot(bx, by) > reach) continue;
    const Edge& out = edges[(k + 1) % edges.size()];
    const double turn = NormalizeAngle(out.heading - e.heading);
    const int steps = static_cast<int>(std::ceil(std::abs(turn) / kCornerStep));
    for (int step = 1; step < steps; step++) {
      if (covers(e.b, e.heading + turn * step / steps)) return true;
      if (covers(e.b, out.heading + M_PI - turn * step / steps)) return true;
    }
  }
  return false;
}

BodyRoom::BodyRoom(Geofence fence, Ring body, double tolerance)
    : fence_(std::move(fence)),
      body_(std::move(body)),
      grown_(Grown(body_, tolerance)),
      tolerance_(tolerance),
      radius_(Radius(body_)),
      grown_radius_(Radius(grown_)),
      whole_(fence_.lines().size(), -1),
      bands_(fence_.lines().size()),
      area_bands_(fence_.allowed().size()) {
  edge_ = EdgePoints(body_);
  samples_ = edge_;
  double x_min = 0, x_max = 0, y_min = 0, y_max = 0;
  for (const Point2& p : body_) {
    x_min = std::min(x_min, p.x);
    x_max = std::max(x_max, p.x);
    y_min = std::min(y_min, p.y);
    y_max = std::max(y_max, p.y);
  }
  for (double y = y_min + kRoomStep / 2; y < y_max; y += kRoomStep) {
    for (double x = x_min + kRoomStep / 2; x < x_max; x += kRoomStep) {
      if (InsideRing(body_, x, y)) samples_.push_back({x, y});
    }
  }
}

void BodyRoom::LinesInReach(double x, double y, std::vector<std::pair<const Ring*, const LineBand*>>* banded,
                            std::vector<const Ring*>* edges) const {
  const auto& lines = fence_.lines();
  for (size_t i = 0; i < lines.size(); i++) {
    if (!InReach(lines[i], x, y, grown_radius_)) continue;
    if (whole_[i] < 0) whole_[i] = BandTakesAll(lines[i], body_, radius_) ? 1 : 0;
    if (whole_[i]) {
      edges->push_back(&lines[i]);
      continue;
    }
    if (!bands_[i]) bands_[i] = std::make_shared<const LineBand>(lines[i], grown_radius_);
    banded->push_back({&lines[i], bands_[i].get()});
  }
}

bool BodyRoom::InAreaBand(const Point2& q) const {
  const auto& allowed = fence_.allowed();
  for (size_t i = 0; i < allowed.size(); i++) {
    if (fence_.HardEdge(i) || !InReach(allowed[i], q.x, q.y, grown_radius_)) continue;
    if (!area_bands_[i]) area_bands_[i] = std::make_shared<const LineBand>(allowed[i], grown_radius_);
    if (area_bands_[i]->Covers(grown_, q)) return true;
  }
  return false;
}

double BodyRoom::BeyondBand(const Pose2& pose) const {
  std::vector<std::pair<const Ring*, const LineBand*>> banded;
  std::vector<const Ring*> edges;
  LinesInReach(pose.x, pose.y, &banded, &edges);
  const BandCells cells(pose.x, pose.y, radius_ + kRoomStep, banded, grown_);
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  double beyond = 0;
  for (const Point2& p : samples_) {
    const Point2 q{pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
    beyond = std::max(beyond, cells.At(q));
    for (const Ring* ring : edges) {
      if (InsideRing(*ring, q.x, q.y)) beyond = std::max(beyond, DistanceToRing(*ring, q.x, q.y));
    }
  }
  return beyond;
}

BodyRoom::Depth BodyRoom::Measure(const Pose2& at, double delta, Depth* at_start) const {
  const double reach = radius_ + tolerance_;
  std::vector<const Ring*> allowed;
  std::vector<const Ring*> obstacles;
  for (const auto& ring : fence_.allowed()) {
    if (InReach(ring, at.x, at.y, reach)) allowed.push_back(&ring);
  }
  for (const auto* list : {&fence_.obstacles(), &fence_.hard()}) {
    for (const auto& ring : *list) {
      if (InReach(ring, at.x, at.y, reach)) obstacles.push_back(&ring);
    }
  }
  std::vector<const Ring*> hard;
  for (const auto& ring : fence_.hard()) {
    if (InReach(ring, at.x, at.y, radius_)) hard.push_back(&ring);
  }
  std::vector<std::pair<const Ring*, const LineBand*>> banded;
  LinesInReach(at.x, at.y, &banded, &obstacles);
  const BandCells cells(at.x, at.y, radius_ + kRoomStep, banded, grown_);
  const std::vector<Point2>& edge = edge_;
  Depth most;
  const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(delta) / kTurnStep)));
  for (int k = 0; k <= steps; k++) {
    const double yaw = at.yaw + delta * k / steps;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const auto place = [&](const Point2& p) { return Point2{at.x + c * p.x - s * p.y, at.y + s * p.x + c * p.y}; };
    for (const Point2& local : edge) {
      const Point2 p = place(local);
      for (const Ring* ring : obstacles) {
        if (InsideRing(*ring, p.x, p.y)) most.into = std::max(most.into, DistanceToRing(*ring, p.x, p.y));
      }
      double outside = reach;
      for (const Ring* ring : allowed) {
        outside = InsideRing(*ring, p.x, p.y) ? 0.0 : std::min(outside, DistanceToRing(*ring, p.x, p.y));
        if (outside == 0.0) break;
      }
      most.out = std::max(most.out, outside);
      if (outside > most.past && !InAreaBand(p)) most.past = outside;
    }
    // An obstacle smaller than the body: its corners inside the body.
    Ring placed;
    for (const Point2& p : body_) placed.push_back(place(p));
    for (const Ring* ring : obstacles) {
      for (const Point2& p : *ring) {
        if (InsideRing(placed, p.x, p.y)) most.into = std::max(most.into, DistanceToRing(placed, p.x, p.y));
      }
    }
    if (!hard.empty()) {
      const EdgeReach over(placed, {at.x, at.y, yaw}, radius_);
      for (const Ring* ring : hard) most.into = std::max(most.into, over.Over(*ring));
    }
    // Inside the body too: what is left of an obstacle of the map beyond its band may be smaller than the body.
    for (const Point2& local : samples_) most.beyond = std::max(most.beyond, cells.At(place(local)));
    if (k == 0) *at_start = most;
  }
  return most;
}

std::string BodyRoom::Check(const Pose2& at, double delta) const {
  Depth start;
  const Depth most = Measure(at, delta, &start);
  const double degrees = std::abs(delta) * 180.0 / M_PI;
  // Lines are the centre of the mower, the planner lets the body reach over the edges of obstacles and areas: only
  // what the turn adds counts.
  if (most.into - start.into > tolerance_) {
    return Format("turning on the spot by %.0f deg, the body would reach %.2f m further into an obstacle", degrees,
                  most.into - start.into);
  }
  if (most.beyond - start.beyond > tolerance_) {
    return Format("turning on the spot by %.0f deg, the body would reach %.2f m further beyond the band of an obstacle of "
                  "the map", degrees, most.beyond - start.beyond);
  }
  // The edge of an area is a line of the mower's middle as well: what its band covers is no further out.
  if (most.past - start.past > tolerance_) {
    return Format("turning on the spot by %.0f deg, the body would get %.2f m further out of the allowed areas",
                  degrees, most.past - start.past);
  }
  return "";
}

Pose2 AlongWay(const Pose2& at, const EscapeWay& way) {
  if (way.curve == 0) {
    return {at.x + way.metres * std::cos(at.yaw), at.y + way.metres * std::sin(at.yaw), at.yaw};
  }
  const double yaw = at.yaw + way.metres * way.curve;
  return {at.x + (std::sin(yaw) - std::sin(at.yaw)) / way.curve, at.y - (std::cos(yaw) - std::cos(at.yaw)) / way.curve,
          yaw};
}

bool BodyRoom::OverHard(const Pose2& from, const Pose2& to) const {
  const auto& hard = fence_.hard();
  return std::any_of(hard.begin(), hard.end(), [&](const Ring& ring) {
    const size_t n = OpenSize(ring);
    for (size_t i = 0; i < n; i++) {
      if (Crosses({from.x, from.y}, {to.x, to.y}, ring[i], ring[(i + 1) % n])) return true;
    }
    return false;
  });
}

Geofence BodyRoom::BaseLinkFence() const {
  // base_link stays in the allowed areas and out of hard obstacles on the way, and no deeper in an obstacle of the map.
  Geofence areas = fence_;
  areas.SetLineAllowance(std::numeric_limits<double>::infinity());
  return areas;
}

double BodyRoom::Walk(const Geofence& areas, const Pose2& at, const EscapeWay& way, double max_m,
                      const std::function<bool(const Pose2&)>& there, bool* found) const {
  Depth last;
  Measure(at, 0, &last);
  double line = fence_.LineDepth(at.x, at.y);
  double walked = 0;
  Pose2 before = at;
  for (int n = 1; n * kEscapeStep <= max_m + 1e-9; n++) {
    const double metres = n * kEscapeStep;
    const Pose2 p = AlongWay(at, {way.metres < 0 ? -metres : metres, way.curve});
    const double line_here = fence_.LineDepth(p.x, p.y);
    if (!areas.Check(p.x, p.y).empty() || line_here > line + kDepthNoise) break;
    // A hard obstacle narrower than a step has base_link in it at none.
    if (OverHard(before, p)) break;
    before = p;
    Depth here;
    Measure(p, 0, &here);
    // Never deeper out of the room on the way, at no step.
    if (here.out > last.out + kDepthNoise || here.into > last.into + kDepthNoise ||
        here.beyond > last.beyond + kDepthNoise) {
      break;
    }
    last = here;
    line = line_here;
    walked = metres;
    if (there && there(p)) {
      *found = true;
      break;
    }
  }
  return walked;
}

std::vector<EscapeWay> BodyRoom::Ways(const Pose2& at, double max_m,
                                      const std::function<bool(const Pose2&)>& there) const {
  const Geofence areas = BaseLinkFence();
  std::vector<EscapeWay> found;
  for (const EscapeWay way : {EscapeWay{1, 0}, EscapeWay{1, 1 / kEscapeRadius}, EscapeWay{1, -1 / kEscapeRadius},
                              EscapeWay{-1, 0}}) {
    bool reached = false;
    const double metres = Walk(areas, at, way, max_m, there, &reached);
    if (reached) found.push_back({way.metres * metres, way.curve});
  }
  std::stable_sort(found.begin(), found.end(), [](const EscapeWay& a, const EscapeWay& b) {
    return std::abs(a.metres) < std::abs(b.metres) - 1e-9;
  });
  return found;
}

double BodyRoom::FreeLength(const Pose2& at, const EscapeWay& way, double max_m) const {
  bool unused = false;
  return Walk(BaseLinkFence(), at, way, max_m, nullptr, &unused);
}

std::vector<FreeWay> BodyRoom::StuckWays(const Pose2& at, double stuck_m) const {
  const double needed = stuck_m + kStuckClearance;
  const double look = std::max(kStuckLook, needed);
  const Geofence areas = BaseLinkFence();
  bool unused = false;
  std::vector<FreeWay> back;
  std::vector<FreeWay> arcs;
  for (const EscapeWay way : {EscapeWay{-1, 0}, EscapeWay{1, 1 / kEscapeRadius}, EscapeWay{1, -1 / kEscapeRadius}}) {
    const double free = Walk(areas, at, way, look, nullptr, &unused);
    if (free < needed - 1e-9) continue;
    (way.metres < 0 ? back : arcs).push_back({{way.metres * stuck_m, way.curve}, free});
  }
  std::stable_sort(arcs.begin(), arcs.end(), [](const FreeWay& a, const FreeWay& b) { return a.free > b.free + 1e-9; });
  back.insert(back.end(), arcs.begin(), arcs.end());
  return back;
}

std::vector<EscapeWay> BodyRoom::Escapes(const Pose2& at, double delta, double max_m) const {
  return Ways(at, max_m, [&](const Pose2& p) {
    // On an arc the heading changed: what is left of the turn onto the heading it was to reach.
    return Check(p, p.yaw == at.yaw ? delta : NormalizeAngle(delta - (p.yaw - at.yaw))).empty();
  });
}

bool BodyRoom::InRoom(const Pose2& pose) const {
  std::vector<std::pair<const Ring*, const LineBand*>> banded;
  std::vector<const Ring*> edges;
  LinesInReach(pose.x, pose.y, &banded, &edges);
  for (const auto& ring : fence_.hard()) {
    if (InReach(ring, pose.x, pose.y, radius_)) edges.push_back(&ring);
  }
  const BandCells cells(pose.x, pose.y, radius_ + kRoomStep, banded, grown_);
  const auto in_areas = [&](const Point2& q) {
    for (const Ring& ring : fence_.allowed()) {
      if (InReach(ring, q.x, q.y, 0) && InsideRing(ring, q.x, q.y)) return true;
    }
    return InAreaBand(q);
  };
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (const Point2& p : samples_) {
    const Point2 q{pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
    if (cells.At(q) > 0) return false;
    for (const Ring* ring : edges) {
      if (InsideRing(*ring, q.x, q.y) && DistanceToRing(*ring, q.x, q.y) > tolerance_) return false;
    }
    if (!in_areas(q)) return false;
  }
  Ring placed;
  for (const Point2& p : body_) placed.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  const EdgeReach over(placed, pose, radius_);
  for (const Ring& ring : fence_.hard()) {
    if (InReach(ring, pose.x, pose.y, radius_) && over.Over(ring) > tolerance_) return false;
  }
  return true;
}

std::vector<EscapeWay> BodyRoom::WaysIn(const Pose2& at, double max_m) const {
  if (InRoom(at)) return {};
  return Ways(at, max_m, [this](const Pose2& p) { return InRoom(p); });
}

double BodyRoom::HardDepth(const Pose2& pose, double grow) const {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  Ring grown_body;
  std::vector<Point2> grown_edge;
  if (grow > 0) {
    grown_body = Grown(body_, grow);
    grown_edge = EdgePoints(grown_body);
  }
  const Ring& body = grow > 0 ? grown_body : body_;
  const std::vector<Point2>& edge = grow > 0 ? grown_edge : edge_;
  const double radius = grow > 0 ? Radius(grown_body) : radius_;
  Ring placed;
  for (const Point2& p : body) placed.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  std::vector<Point2> outline;
  for (const Point2& p : edge) outline.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  double depth = 0;
  const EdgeReach over(placed, pose, radius);
  for (const Ring& ring : fence_.hard()) {
    if (!InReach(ring, pose.x, pose.y, radius)) continue;
    depth = std::max(depth, over.Over(ring));
    for (const Point2& q : outline) {
      if (InsideRing(ring, q.x, q.y)) depth = std::max(depth, DistanceToRing(ring, q.x, q.y));
    }
    for (const Point2& q : ring) {
      if (InsideRing(placed, q.x, q.y)) depth = std::max(depth, DistanceToRing(placed, q.x, q.y));
    }
  }
  // Out of the allowed areas only near an edge: not where one holds the whole body, its middle further in than reach.
  // base_link is at most the margin of the fence out of an area, so none farther than twice the reach and that margin
  // is the nearest to a point of the body.
  const auto& allowed = fence_.allowed();
  std::vector<size_t> near;
  bool any_hard = false;
  for (size_t i = 0; i < allowed.size(); i++) {
    if (!InReach(allowed[i], pose.x, pose.y, 2 * radius + fence_.margin())) continue;
    if (InsideRing(allowed[i], pose.x, pose.y) && DistanceToRing(allowed[i], pose.x, pose.y) > radius) return depth;
    near.push_back(i);
    any_hard = any_hard || fence_.HardEdge(i);
  }
  if (!any_hard) return depth;
  // A strip between two areas: the next one is always near, so how far over it the body is counts from the one it left.
  if (near.size() > 1) {
    const auto hard = [this](size_t k) { return fence_.HardEdge(k); };
    for (const Point2& q : outline) {
      depth = std::max(depth, PastTheAreaLeft({pose.x, pose.y}, q, allowed, near, hard));
    }
  }
  for (const Point2& q : outline) {
    double nearest = std::numeric_limits<double>::infinity();
    bool hard = false;
    bool inside = false;
    for (size_t k = 0; k < near.size() && !inside; k++) {
      const Ring& ring = allowed[near[k]];
      if (InsideRing(ring, q.x, q.y)) {
        inside = true;
      } else if (const double d = DistanceToRing(ring, q.x, q.y); d < nearest) {
        nearest = d;
        hard = fence_.HardEdge(near[k]);
      }
    }
    if (!inside && hard) depth = std::max(depth, nearest);
  }
  return depth;
}

bool HardEdgeWatch::Step(double depth, double planned, double now) {
  if (std::isfinite(depth)) recent_.emplace_back(now, depth);
  while (recent_.size() > 1 && recent_[1].first <= now - kHardEdgeHold) recent_.pop_front();
  if (!recent_.empty() && recent_.front().first <= now - kHardEdgeHold) {
    double deepest = 0;
    for (const auto& entry : recent_) deepest = std::max(deepest, entry.second);
    least_ = std::min(least_, deepest);
  }
  limit_ = std::max(least_, std::isfinite(planned) ? planned : 0.0) + tolerance_;
  if (!(depth <= limit_)) {
    if (!since_) since_ = now;
    return now - *since_ >= kHardEdgeHold;
  }
  since_.reset();
  return false;
}

double LineEscape::Step(double depth) {
  if (first_) {
    first_ = false;
    if (way_out_ && depth > tolerance_ && depth <= max_escape_) escape_ = depth + noise_;
  } else if (escape_ > 0) {
    escape_ = depth <= tolerance_ ? 0.0 : std::min(escape_, depth + noise_);
  }
  return std::max(tolerance_, escape_);
}

GuardResult CheckGuard(const GuardConfig& config, const GuardInput& in, const Geofence& fence) {
  if (!in.safety_measured) {
    return {StopReason::kNotAllowed,
            "no safety measurement of this platform (hw/capabilities): mowing and driving are blocked"};
  }
  if (!in.driver_moves) {
    return {StopReason::kNotAllowed, "the driver allows no speed (hw/capabilities): driving is blocked"};
  }
  if (in.hw_age > config.hw_timeout) return {StopReason::kEmergency, "no hw/status from the driver"};
  if (in.emergency) return {StopReason::kEmergency, "emergency"};
  if (!std::isfinite(in.pose.x) || !std::isfinite(in.pose.y) || !std::isfinite(in.pose.yaw)) {
    return {StopReason::kPoseLost, "the pose has a value that is no number"};
  }
  if (in.pose_age > config.pose_timeout) {
    return {StopReason::kPoseLost, Format("no pose for %.1f s (limit %.1f s)", in.pose_age, config.pose_timeout)};
  }
  if (!(in.position_accuracy <= config.max_position_accuracy)) {
    return {StopReason::kPositionAccuracy, Format("position accuracy %.2f m worse than %.2f m", in.position_accuracy,
                                                  config.max_position_accuracy)};
  }
  if (!in.heading_valid) return {StopReason::kHeading, "the heading is not aligned"};
  std::string outside = fence.Check(in.pose.x, in.pose.y);
  if (!outside.empty()) return {StopReason::kOutside, outside};
  const double slide_limit = config.max_turn_slide + (in.turn_slide_returns ? kTurnSlideAllowance : 0.0);
  if (config.max_turn_slide > 0 && !(in.turn_slide <= slide_limit)) {
    return {StopReason::kTurnSlide, Format("slid %.2f m from the place of the turn on the spot (limit %.2f m)",
                                           in.turn_slide, slide_limit)};
  }
  if (in.max_off_path > 0 && !(in.off_path <= in.max_off_path)) {
    return {StopReason::kCrossTrack, Format("%.2f m off the path (limit of this path %.2f m)", in.off_path,
                                            in.max_off_path)};
  }
  if (std::abs(in.cross_track) > config.max_cross_track) {
    return {StopReason::kCrossTrack, Format("%.2f m off the path (limit %.2f m)", std::abs(in.cross_track),
                                            config.max_cross_track)};
  }
  return {};
}

bool TurnFixFresh(double fix_age, double pose_age, double limit) {
  return !(limit > 0) || fix_age + pose_age <= limit;
}

bool GateOpen(bool gate, double age, bool go, double timeout) {
  return !gate || (go && age >= 0 && age <= timeout);
}

bool GateLost(bool gate, double age, double waiting, double lost) {
  return gate && (age >= 0 ? age > lost : waiting > lost);
}

bool BackGate::Open(bool goes_back, bool fresh, bool back, bool on) {
  if (goes_back) {
    asked_ = true;
    return fresh && back;
  }
  if (asked_ && fresh && on) asked_ = false;
  return !asked_;
}

void CapAngular(double max_angular, double* linear, double* angular) {
  if (!(std::abs(*angular) > max_angular) || !(max_angular >= 0)) return;
  const double scale = max_angular / std::abs(*angular);
  *linear *= scale;
  *angular *= scale;
}

void CapLinear(double max_linear, double* linear, double* angular) {
  if (!(std::abs(*linear) > max_linear) || !(max_linear >= 0)) return;
  const double scale = max_linear / std::abs(*linear);
  *linear *= scale;
  *angular *= scale;
}

}  // namespace mowbite_follower
