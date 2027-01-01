// The dimensions of the mower (robot.geometry): the values of the platform's file, the entries of the user on top of
// them, the rules the entries keep, and the JSON of robot.geometry.get, of bridge/params and of the file of the
// entries. x points forward and y to the left of base_link, lengths in m; ticks_per_m in 1/m and the mounting of the
// IMU (imu_roll, imu_pitch) in rad.
#ifndef MOWBITE_LOGIC_GEOMETRY_H
#define MOWBITE_LOGIC_GEOMETRY_H

#include <array>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace mowbite_logic {

using json = nlohmann::ordered_json;

// The entry of bridge/params the planner and the other nodes read the dimensions from.
constexpr const char* kGeometryNode = "/mowbite_geometry";

enum class GeometryType { kNumber, kPoints, kShape };

struct GeometryKey {
  std::string name;
  GeometryType type;
  // The user can set it on every platform; else, with by_platform, where the platform lists it (kSettable).
  bool settable;
  // The range of a number in its unit; with relative, around the platform's value.
  double min;
  double max;
  const char* unit = "m";
  bool relative = false;
  bool by_platform = false;
};

// All keys in the order of the answers; robot_outline and dock_footprint are lists, robot_shape is a list of parts.
const std::vector<GeometryKey>& GeometryKeys();

using Point = std::array<double, 2>;

// The list of robot.geometry next to the keys: the calibrated keys the calibration drive leaves as they are.
constexpr const char* kCalibrationFixed = "calibration_fixed";
// The set of wheels the user says is on the mower, next to the keys too, and the sets of the platform's file.
constexpr const char* kWheelSet = "wheel_set";
constexpr const char* kWheelSets = "wheel_sets";
// The list of the platform's file: the keys with by_platform the user can set on it.
constexpr const char* kSettable = "settable";

// Why a request or a file was refused. reason: INVALID_REQUEST, VERSION, UNKNOWN_KEY, NOT_SETTABLE, INVALID_VALUE,
// OUT_OF_RANGE, OUTSIDE_BODY, WHEELS_OUTSIDE (the body does not cover the drive wheels from above) or STATION_RECORDED
// (StationKeepsSide); key: what it is about, if one; data: more fields for the answer (min, max, version).
struct GeometryProblem {
  std::string reason;
  std::string key;
  std::string message;
  json data = json::object();
};

// A part of robot_shape: how the mower looks from above, for the app to draw. Never used to drive or to plan.
struct ShapePart {
  std::string id;
  // body, wheel, caster, bumper, button, sensor or handle.
  std::string kind;
  // A line of points, or one point for a button or a sensor.
  std::vector<Point> points;
  bool closed = true;
};

// A part of robot_shape that reaches out of the body, and by how much (m).
struct ShapeOver {
  std::string part;
  double by = 0;
};

struct GeometryChange {
  bool ok = false;
  // Why not, if !ok.
  GeometryProblem problem;
  // The entries are other now: save Text() and tell the others.
  bool stored = false;
  // Keys whose value is another now.
  std::vector<std::string> changed;
  // Keys of the body below the platform's value after the change (robot_width, robot_front, robot_rear, robot_outline).
  std::vector<std::string> below_default;
  // Parts of robot_shape the body leaves out after the change; a warning, the change counts.
  std::vector<ShapeOver> outside_shape;
};

class Geometry {
 public:
  // The platform's values: {"robot_width": 0.47, ...} with every number key of GeometryKeys(), and optionally
  // "robot_outline" and "dock_footprint": [[x, y], ...], and "robot_shape": [{"id", "kind", "points": [[x, y], ...],
  // "closed"}] within the limits of the interface, "calibration_fixed": [key] of calibrated keys, and "settable": [key]
  // of keys with by_platform, "blade_sizes": {id: m} with ids of BladeSizeIds() (mowbite_api), "wheel_sets": [id]
  // with ids of WheelSetIds(). Throws std::invalid_argument naming the problem if a number is missing, is none or
  // the values break a rule.
  Geometry(std::string platform, const json& factory);

  // The file written from Text(): {"version": N, "entries": {key: value}, "confirmed": {key: unix s},
  // "calibration_applied": {...}, "calibration_fixed": [key], "wheel_set": id}. False with the reason in why if it is
  // no JSON object, has a key that is unknown or not settable, or its values break a rule; then nothing changes. A
  // wheel_set the platform does not name counts as none.
  // "by_platform": {"entries", "confirmed"} holds the same of the keys this platform lets the user set, apart from the
  // others so that an older version reads the file. They are left out, with the reason in why, where the platform does
  // not let the user set one any more or the file breaks a rule only with them. A calibration_applied that is no object
  // with a result_id counts as none. A file whose blade reaches out of the body
  // is taken as long as the cut is not wider than the body (BladeOutside): refusing it would drop every saved value,
  // the calibrated ones with it.
  bool Load(const std::string& text, std::string* why);
  std::string Text() const;

  // Counts up with every change of a value; entering or resetting a value that equals the platform's keeps it.
  int version() const {
    return version_;
  }
  const std::string& platform() const {
    return platform_;
  }
  // The user can set the key on this platform.
  bool Settable(const GeometryKey& key) const {
    return key.settable || by_platform_.count(key.name) != 0;
  }
  // A number key, as it counts now.
  double Value(const std::string& key) const;
  // The range of a number key: min and max, around the platform's value for a relative key.
  std::pair<double, double> Range(const GeometryKey& key) const;

  // robot.geometry.get: {"settings": {key: {value, default, stored, type, unit, min, max, settable, confirmed}},
  // "version", "platform", "calibration_fixed": {value, default, stored}, "blade_sizes": [{id, value}],
  // "wheel_sets": [{id}], "wheel_set": id or null}. confirmed: unix s the user confirmed the value of a settable key,
  // null before.
  json Get() const;
  // The "params" of the bridge/params entry: every key as it counts now (a list [] without one), version, and
  // stored: the keys the user entered, confirmed: those the user confirmed, calibration_applied (null without one),
  // calibration_fixed, wheel_set (null without one), at_platform: the settable number keys that have the value
  // of the platform, and "limits": {key: [min, max]} of the keys whose range lies around the value of the platform.
  // Without robot_shape, which is for the app alone.
  json Params() const;

  // robot.geometry.set: {"version": N, "settings": {key: value}, "reset": [key], "confirm": [key],
  // "calibration_fixed": [key], "wheel_set": id}. All or nothing: a version that is not the current one, a key that is
  // unknown or not settable, a value of the wrong kind or one that breaks a rule changes nothing. Out-of-range values
  // are refused, not cut to the bound. A key set or named in confirm counts as confirmed by the user at now (unix s),
  // a key reset no longer. calibration_fixed takes the place of the list before, calibrated keys only; reset may name
  // it for the platform's list. Another list counts as a change of a value. So does another wheel_set, one of the
  // platform's; reset may name it for none.
  GeometryChange Set(const json& request, double now = 0.0);
  // calibration.apply: settings {key: value} of the result result_id as Set at the current version, then
  // calibration_applied {result_id, t, keys, geometry_version (after it), values of the calibrated keys}; settings {}
  // takes none on purpose. stored is true whenever it is ok.
  GeometryChange ApplyCalibration(const std::string& result_id, const json& settings, double now);
  // The last calibration.apply, null before one.
  const json& calibration_applied() const {
    return calibration_applied_;
  }

  // properties.recorded_body of an area recorded with the body as it is now, without by: robot_width, robot_front,
  // robot_rear (m) and robot_outline ([] for the rectangle).
  json RecordedBody() const;
  // The parts of robot_shape the body of now leaves out by more than a millimetre.
  std::vector<ShapeOver> OutsideShape() const;
  // OUTSIDE_BODY for mower_width when the circle the blade cuts reaches out of the body now, as only a loaded file
  // can have it. Set then refuses every request that names a key of the blade or the body (settings, reset or
  // confirm) and leaves the circle so; requests for other keys count as before.
  std::optional<GeometryProblem> BladeOutside() const;
  // Keys of the body below the platform's value now.
  std::vector<std::string> BelowDefault() const;
  // The body seen from above in base_link: robot_outline, without one the box of robot_width, robot_front and
  // robot_rear.
  std::vector<Point> BodyOutline() const;
  // m from base_link to the farthest point of BodyOutline. The body stays within this circle when the mower turns on
  // the spot.
  double TurningRadius() const;
  // The station seen from above in base_link of the docked mower (dock_footprint), empty where the platform has none.
  const std::vector<Point>& DockFootprint() const {
    return now_.dock_footprint;
  }

 private:
  struct Values {
    std::map<std::string, double> numbers;
    // Empty: the rectangle of robot_width, robot_front and robot_rear.
    std::vector<Point> outline;
    // The platform's alone; empty: a box behind the charging contacts (StationKeepOut).
    std::vector<Point> dock_footprint;
    // calibration_fixed, in the order of the keys.
    std::vector<std::string> fixed;
  };
  struct Entries {
    std::map<std::string, double> numbers;
    std::optional<std::vector<Point>> outline;
    std::optional<std::vector<std::string>> fixed;
    // Empty: the user did not say.
    std::string wheel_set;
    bool operator==(const Entries& other) const;
  };

  Values Effective(const Entries& entries) const;
  // The list of a points key.
  static const std::vector<Point>& PointsOf(const Values& values, const std::string& key);
  // kKeptBlade: for a file and for a request that names no key of the blade or the body, the circle the blade cuts
  // is not judged.
  enum class Rules { kAll, kKeptBlade };
  std::optional<GeometryProblem> Check(const Values& values, Rules rules = Rules::kAll) const;
  // The width of the widest circle around the blade's centre that stays on the body.
  static double WidestCut(const Values& values);
  static std::vector<std::string> Below(const Values& factory, const Values& now);
  static json PointsJson(const std::vector<Point>& points);
  static std::vector<ShapeOver> Outside(const std::vector<ShapePart>& shape, const Values& values);
  json ShapeJson() const;
  json WheelSetJson() const;
  // id is one of the platform's sets of wheels.
  bool HasWheelSet(const json& id) const;

  std::string platform_;
  Values factory_;
  // Keys with by_platform this platform lets the user set.
  std::set<std::string> by_platform_;
  // The platform's alone.
  std::vector<ShapePart> shape_;
  // The platform's alone: the cutting width by id, in the order of BladeSizeIds().
  std::vector<std::pair<std::string, double>> blade_sizes_;
  // The platform's alone, in the order of WheelSetIds().
  std::vector<std::string> wheel_sets_;
  Entries entries_;
  // unix s by settable key the user confirmed.
  std::map<std::string, double> confirmed_;
  json calibration_applied_;
  Values now_;
  int version_ = 0;
};

// The side of the charging contacts says which way the mower drives onto its docking station: STATION_RECORDED where a
// change puts them on another side, or takes them away, unless the map is known to have no station.
std::optional<GeometryProblem> StationKeepsSide(const Geometry& before, const Geometry& after, bool without_station);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_GEOMETRY_H
