#include "mowbite_safety/region.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace mowbite_safety {

namespace {

using json = nlohmann::json;

// A closed ring repeats its first point; the checks work on the open one.
size_t OpenSize(const Ring& ring) {
  size_t n = ring.size();
  if (n > 1 && ring.front().x == ring.back().x && ring.front().y == ring.back().y) n--;
  return n;
}

struct BadMap : std::runtime_error {
  using std::runtime_error::runtime_error;
};

Point2 ToPoint(const json& p, const std::string& where) {
  const bool numeric = p.is_object() && p.contains("x") && p.contains("y") && p["x"].is_number() && p["y"].is_number();
  if (!numeric) throw BadMap(where + ": a point without numeric x and y");
  const Point2 point{p["x"].get<double>(), p["y"].get<double>()};
  if (!std::isfinite(point.x) || !std::isfinite(point.y)) throw BadMap(where + ": a point out of range");
  return point;
}

Ring ToRing(const json& entry, const std::string& where) {
  if (!entry.contains("outline") || !entry["outline"].is_array()) throw BadMap(where + ": no outline");
  Ring ring;
  for (const auto& p : entry["outline"]) ring.push_back(ToPoint(p, where));
  if (OpenSize(ring) < 3) throw BadMap(where + ": fewer than 3 points");
  return ring;
}

const json& Properties(const json& entry, const std::string& where) {
  static const json kNone = json::object();
  if (!entry.contains("properties")) return kNone;
  if (!entry["properties"].is_object()) throw BadMap(where + ": properties are not an object");
  return entry["properties"];
}

bool Active(const json& properties, const std::string& where) {
  if (!properties.contains("active")) return true;
  if (!properties["active"].is_boolean()) throw BadMap(where + ": active is not true or false");
  return properties["active"].get<bool>();
}

// A number or a flag; anything else becomes null, which is as wrong in their place.
json Bare(const json& value) {
  return value.is_number() || value.is_boolean() ? value : json();
}

// The types ParseRegion tells apart, any other is empty.
json BareType(const json& type) {
  if (!type.is_string()) return json();
  return type == "mow" || type == "nav" || type == "obstacle" ? type : json("");
}

json BarePoint(const json& p) {
  if (!p.is_object()) return json();
  json out = json::object();
  for (const char* key : {"x", "y"}) {
    if (p.contains(key)) out[key] = Bare(p[key]);
  }
  return out;
}

// An area or a station with the keys ParseRegion reads.
json BareEntry(const json& entry) {
  if (!entry.is_object()) return json();
  json out = json::object();
  if (entry.contains("properties")) {
    const json& properties = entry["properties"];
    json& bare = out["properties"];
    if (properties.is_object()) {
      bare = json::object();
      if (properties.contains("type")) bare["type"] = BareType(properties["type"]);
      if (properties.contains("active")) bare["active"] = Bare(properties["active"]);
    }
  }
  if (entry.contains("outline")) {
    json& outline = out["outline"];
    if (entry["outline"].is_array()) {
      outline = json::array();
      for (const json& p : entry["outline"]) outline.push_back(BarePoint(p));
    }
  }
  if (entry.contains("position")) out["position"] = BarePoint(entry["position"]);
  if (entry.contains("heading")) out["heading"] = Bare(entry["heading"]);
  return out;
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
  double closest = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < n; i++) {
    const Point2& a = ring[i];
    const Point2& b = ring[(i + 1) % n];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length2 = dx * dx + dy * dy;
    const double t = length2 > 0 ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
    closest = std::min(closest, std::hypot(a.x + t * dx - x, a.y + t * dy - y));
  }
  return closest;
}

std::optional<Region> ParseRegion(const std::string& map_json, std::string* error) {
  const json j = json::parse(map_json, nullptr, false);
  if (j.is_discarded() || !j.is_object() || !j.contains("areas") || !j["areas"].is_array()) {
    if (error) *error = "map/json is not a map";
    return std::nullopt;
  }
  Region region;
  try {
    for (size_t i = 0; i < j["areas"].size(); i++) {
      const json& entry = j["areas"][i];
      const std::string where = "area " + std::to_string(i);
      if (!entry.is_object()) throw BadMap(where + ": not an object");
      const json& properties = Properties(entry, where);
      if (properties.contains("type") && !properties["type"].is_string()) throw BadMap(where + ": type is not a text");
      const std::string type = properties.value("type", "");
      // decor and draft areas are neither allowed nor obstacles.
      const bool active = Active(properties, where);
      const bool drivable = type == "mow" || type == "nav";
      if (!drivable && (type != "obstacle" || !active)) continue;
      if (!active) {
        // Left out, a malformed one only keeps the mower from leaving it.
        try {
          region.inactive.push_back(ToRing(entry, where));
        } catch (const BadMap&) {
        }
        continue;
      }
      (drivable ? region.allowed : region.obstacles).push_back(ToRing(entry, where));
    }
    if (j.contains("docking_stations")) {
      if (!j["docking_stations"].is_array()) throw BadMap("docking_stations is not a list");
      for (size_t i = 0; i < j["docking_stations"].size(); i++) {
        const json& entry = j["docking_stations"][i];
        const std::string where = "docking station " + std::to_string(i);
        if (!entry.is_object() || !entry.contains("position") || !entry.contains("heading") ||
            !entry["heading"].is_number()) {
          throw BadMap(where + ": no position and heading");
        }
        if (!Active(Properties(entry, where), where)) continue;
        const Point2 position = ToPoint(entry["position"], where);
        const double heading = entry["heading"].get<double>();
        if (!std::isfinite(heading)) throw BadMap(where + ": heading out of range");
        // Like the logic, the first active station counts.
        if (!region.station) region.station = Station{position.x, position.y, heading};
      }
    }
  } catch (const BadMap& e) {
    if (error) *error = std::string("map/json: ") + e.what();
    return std::nullopt;
  } catch (const json::exception& e) {
    if (error) *error = std::string("map/json: ") + e.what();
    return std::nullopt;
  }
  if (error) error->clear();
  return region;
}

std::string BareMap(const std::string& map_json) {
  const json j = json::parse(map_json, nullptr, false);
  json bare = json::object();
  if (!j.is_object()) return bare.dump();
  for (const char* list : {"areas", "docking_stations"}) {
    const auto entries = j.find(list);
    if (entries == j.end()) continue;
    json& out = bare[list];
    if (!entries->is_array()) continue;
    out = json::array();
    for (const json& entry : *entries) out.push_back(BareEntry(entry));
  }
  return bare.dump();
}

double BodyRadius(double front, double rear, double width, const std::vector<Point2>& outline) {
  double radius = 0;
  if (outline.size() >= 3) {
    for (const Point2& p : outline) radius = std::max(radius, std::hypot(p.x, p.y));
    return radius;
  }
  return std::max(std::hypot(front, width / 2.0), std::hypot(rear, width / 2.0));
}

std::string CircleProblem(const Region& region, double x, double y, double radius) {
  char text[160];
  for (const Ring& ring : region.obstacles) {
    const double distance = DistanceToRing(ring, x, y);
    if (InsideRing(ring, x, y) || distance < radius) {
      std::snprintf(text, sizeof(text), "an obstacle within %.2f m of (%.2f, %.2f), %.2f m needed", distance, x, y,
                    radius);
      return text;
    }
  }
  double room = 0;
  for (const Ring& ring : region.allowed) {
    if (!InsideRing(ring, x, y)) continue;
    const double distance = DistanceToRing(ring, x, y);
    if (distance >= radius) return "";
    room = std::max(room, distance);
  }
  std::snprintf(text, sizeof(text), "%.2f m to the edge of the allowed areas from (%.2f, %.2f), %.2f m needed", room,
                x, y, radius);
  return text;
}

Ring StationZone(const Station& station, double behind, double ahead, double half_width) {
  // The mower backs in along the heading and leaves against it, so the line runs from the station against the heading.
  const double c = std::cos(station.heading);
  const double s = std::sin(station.heading);
  const double near_x = station.x + behind * c;
  const double near_y = station.y + behind * s;
  const double far_x = station.x - ahead * c;
  const double far_y = station.y - ahead * s;
  const double side_x = -s * half_width;
  const double side_y = c * half_width;
  return {{near_x + side_x, near_y + side_y},
          {near_x - side_x, near_y - side_y},
          {far_x - side_x, far_y - side_y},
          {far_x + side_x, far_y + side_y}};
}

}  // namespace mowbite_safety
