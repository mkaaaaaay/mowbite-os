#include "mowbite_logic/logic_params.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <string>

#include "mowbite_api/catalog.h"
#include "mowbite_logic/logic_types.h"

namespace mowbite_logic {

std::string ConfigRangeProblem(const LogicConfig& config) {
  const ObstacleConfig& o = config.obstacle;
  const auto finite = [](std::initializer_list<double> values) {
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
  };
  if (!finite({o.free_wait, o.near_wait, o.near_ahead, o.stale, o.avoid_wait, o.avoid_still, o.avoid_sigma,
               o.avoid_clearance, o.avoid_pass_clearance, o.avoid_keep, o.avoid_speed, o.watch_wait})) {
    return "the obstacle_* values need to be numbers";
  }
  if (!(o.free_wait > 0) || !(o.near_wait >= o.free_wait) || !(o.near_ahead >= 0) || !(o.stale > 0) ||
      !(o.watch_wait >= 0)) {
    return "obstacle_free_wait and obstacle_stale need to be above 0, obstacle_near_wait at least obstacle_free_wait, "
           "obstacle_near_ahead and obstacle_watch_wait 0 or more";
  }
  if (!(o.avoid_clearance >= 0.30) || !(o.avoid_sigma >= 2.0) || !(o.avoid_pass_clearance >= 0.10) ||
      !(o.avoid_pass_clearance <= o.avoid_clearance) || !(o.avoid_speed > 0 && o.avoid_speed <= 0.3) ||
      !(o.avoid_wait >= 0) || !(o.avoid_still > 0) || !(o.avoid_keep > 0)) {
    return "obstacle_avoid_clearance needs to be at least 0.30, obstacle_avoid_sigma at least 2, "
           "obstacle_avoid_pass_clearance at least 0.10 and at most obstacle_avoid_clearance, obstacle_avoid_speed "
           "above 0 and at most 0.3, obstacle_avoid_still and obstacle_avoid_keep above 0, obstacle_avoid_wait 0 or more";
  }
  const UndockConfig& u = config.undock;
  const DockConfig& d = config.dock;
  if (!finite({u.speed, u.stall_time, d.speed, d.contact_speed, d.contact_timeout, config.gps_wait_time}) ||
      !(u.speed > 0) || !(u.stall_time > 0) || !(d.speed > 0) || !(d.contact_speed > 0) ||
      !(d.contact_timeout > 0) || !(config.gps_wait_time >= 0)) {
    return "undock_speed, undock_stall_time, docking_speed, contact_speed and contact_timeout need to be above 0, "
           "gps_wait_time 0 or more";
  }
  if (!finite({config.unattended_wait, config.unattended_last}) || !(config.unattended_wait >= 0) ||
      !(config.unattended_last >= config.unattended_wait)) {
    return "unattended_wait needs to be 0 or more, unattended_last at least unattended_wait";
  }
  if (!finite({config.standby_wait}) || !(config.standby_wait >= 10)) return "standby_wait needs to be at least 10";
  // G41: backwards straight and at most at the docking speed.
  const StuckConfig& s = config.stuck;
  if (!(s.back_distance > 0 && s.back_distance <= 0.5) ||
      !(s.back_speed > 0 && s.back_speed <= d.speed && s.back_speed <= kStuckMaxSpeed) || s.tries < 0 || s.tries > 5) {
    return "stuck_back_distance needs to be above 0 and at most 0.5, stuck_back_speed above 0 and at most "
           "docking_speed and 0.2, stuck_tries 0 to 5";
  }
  const CalibrationConfig& c = config.calibration;
  if (!finite({c.status_timeout, c.timeout, c.max_position_accuracy}) || !(c.status_timeout > 0) ||
      !(c.timeout > 0) || !(c.max_position_accuracy > 0)) {
    return "calibration_status_timeout, calibration_timeout and calibration_max_position_accuracy need to be above 0";
  }
  return "";
}

const std::vector<ParamSpec>& LogicParamSpecs() {
  // The ranges are the interface's (x-settings).
  static const std::vector<ParamSpec> specs = [] {
    std::vector<ParamSpec> out;
    for (const auto& setting : mowbite_api::LogicSettings()) {
      out.push_back({setting.name, setting.integer ? ParamType::kInt : ParamType::kDouble, setting.min, setting.max,
                     setting.def});
    }
    return out;
  }();
  return specs;
}

namespace {

const ParamSpec* FindSpec(const std::string& name) {
  for (const auto& spec : LogicParamSpecs()) {
    if (spec.name == name) return &spec;
  }
  return nullptr;
}

json ValueJson(const ParamSpec& spec, double value) {
  return spec.type == ParamType::kInt ? json(static_cast<int64_t>(value)) : json(value);
}

}  // namespace

LogicParams::LogicParams(const json& base) {
  for (const auto& spec : LogicParamSpecs()) {
    double value = spec.def;
    if (base.is_object() && base.contains(spec.name) && base[spec.name].is_number()) {
      value = base[spec.name].get<double>();
    }
    values_[spec.name] = Fit(spec, value);
  }
}

double LogicParams::Fit(const ParamSpec& spec, double value) {
  return mowbite_api::FitSetting(spec.name, value).value_or(spec.def);
}

std::string LogicParams::Check(const std::map<std::string, double>& values) {
  if (!(values.at("motor_cold_temperature") < values.at("motor_hot_temperature"))) {
    return "motor_cold_temperature must be below motor_hot_temperature";
  }
  return "";
}

bool LogicParams::Load(const std::string& text) {
  const json parsed = json::parse(text, nullptr, false);
  if (!parsed.is_object()) return false;
  auto values = values_;
  for (const auto& spec : LogicParamSpecs()) {
    if (parsed.contains(spec.name) && parsed[spec.name].is_number()) {
      values[spec.name] = Fit(spec, parsed[spec.name].get<double>());
    }
  }
  if (!Check(values).empty()) return false;
  values_ = std::move(values);
  return true;
}

json LogicParams::Values() const {
  json out = json::object();
  for (const auto& spec : LogicParamSpecs()) out[spec.name] = ValueJson(spec, values_.at(spec.name));
  return out;
}

std::string LogicParams::Text() const {
  return Values().dump(2) + "\n";
}

double LogicParams::Get(const std::string& name) const {
  return values_.at(name);
}

bool LogicParams::OnlyAnyTime(const json& request) {
  if (!request.is_object() || !request.contains("params") || !request["params"].is_object()) return false;
  const std::string height = std::string(kLogicParamsNode) + "/mow_height_mm";
  const json& params = request["params"];
  return !params.empty() && std::all_of(params.items().begin(), params.items().end(),
                                        [&height](const auto& item) { return item.key() == height; });
}

ParamsResult LogicParams::Set(const json& request) {
  ParamsResult result;
  if (!request.is_object() || !request.contains("params") || !request["params"].is_object() ||
      request["params"].empty()) {
    result.message = "Expected {\"params\": {name: value, ...}}";
    return result;
  }
  const std::string prefix = std::string(kLogicParamsNode) + "/";
  auto values = values_;
  json applied = json::object();
  for (const auto& item : request["params"].items()) {
    const std::string& full = item.key();
    const ParamSpec* spec = full.rfind(prefix, 0) == 0 ? FindSpec(full.substr(prefix.size())) : nullptr;
    if (!spec) {
      result.message = full + " is not a setting of MowBite OS";
      return result;
    }
    if (!item.value().is_number()) {
      result.message = full + " must be a number";
      return result;
    }
    const double value = Fit(*spec, item.value().get<double>());
    values[spec->name] = value;
    applied[full] = ValueJson(*spec, value);
  }
  result.message = Check(values);
  if (!result.message.empty()) return result;
  values_ = std::move(values);
  result.ok = true;
  result.applied = std::move(applied);
  return result;
}

double BladeRenew(bool reported_on, double renew_s, double setup_lease_s) {
  if (!reported_on) return 0.0;
  return setup_lease_s > 0 ? std::min(renew_s, setup_lease_s / 2) : renew_s;
}

uint16_t BladeHeightMm(double setting, bool control, uint16_t min_mm, uint16_t max_mm) {
  if (!control || !(setting >= 1) || min_mm == 0 || min_mm > max_mm) return 0;
  return static_cast<uint16_t>(std::clamp(std::round(setting), static_cast<double>(min_mm), static_cast<double>(max_mm)));
}

}  // namespace mowbite_logic
