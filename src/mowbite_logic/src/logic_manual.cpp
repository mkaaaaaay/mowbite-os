#include <string>

#include "mowbite_logic/manual_part.h"

namespace mowbite_logic {

namespace {

Reason NotAllowed(const char* cause, const std::string& message) {
  return Reason("BLADE_NOT_ALLOWED", "The blade may not turn: " + message).With("cause", cause);
}

// The reason of MANUAL_BLADE_OFF for a gate that closed: telemetry and the station by their own, else the gate.
Reason OffReason(const Reason& gate) {
  const std::string cause = gate.fields.value("cause", "");
  if (cause == "telemetry") return Reason("TELEMETRY", "Blade off: " + gate.message);
  if (cause == "dock_contact") return Reason("DOCK_CONTACT", "Blade off: " + gate.message);
  return gate;
}

}  // namespace

Reason ManualPart::BladeGate(CoreFacts core, bool safety_measured, bool blade_allowed) {
  if (core.emergency()) return Reason("EMERGENCY", "Emergency: reset it first");
  if (!core.hw().telemetry_ok) return NotAllowed("telemetry", "no telemetry from the driver");
  if (core.hw().dock_contact || core.DockContact()) return NotAllowed("dock_contact", "on the docking station");
  if (!safety_measured) return NotAllowed("safety_measurement", "no safety measurement of this platform");
  if (!core.config().mow_with_blade) return NotAllowed("mow_with_blade", "mow_with_blade is off");
  if (!blade_allowed) return NotAllowed("not_released", "the setup has not released the blade on this mower");
  return {};
}

double ManualPart::MotorLimit(CoreFacts core) {
  const auto& blade = core.hw().blade;
  if (blade.ok && blade.temperature < core.config().motor_cold_temperature) motor_cools_ = false;
  return motor_cools_ ? core.config().motor_cold_temperature : core.config().motor_hot_temperature;
}

Reason ManualPart::BladeOn(CoreAccess core, const Reason& gate, json* result) {
  if (core.state() != State::kManualMowing) return Reason("NOT_MANUAL", "Not in manual mowing");
  if (Held()) return Reason("BLADE_HELD", "The blade is on already, kept alive by the one who switched it on");
  if (!gate.empty()) return gate;
  token_ = core.NewId();
  alive_s_ = clock_s_;
  moved_s_ = clock_s_;
  (*result)["token"] = token_;
  (*result)["lease_s"] = kAliveS;
  (*result)["idle_s"] = kIdleS;
  core.AddEvent("MANUAL_BLADE_ON", json::object());
  core.effects().SetDue<ActionsChanged>(true);
  return {};
}

Reason ManualPart::Alive(CoreFacts core, const json& params) {
  if (core.state() != State::kManualMowing) return Reason("NOT_MANUAL", "Not in manual mowing");
  if (!Held() || params.value("token", "") != token_) {
    return Reason("BLADE_TOKEN_EXPIRED", "The blade is off: switch it on again");
  }
  alive_s_ = clock_s_;
  return {};
}

bool ManualPart::BladeOff(CoreAccess core, const Reason& why) {
  if (!Held()) return false;
  token_.clear();
  alive_s_.reset();
  moved_s_.reset();
  if (why.code == "MOTOR_HOT") motor_cools_ = true;
  json details = json::object();
  PutReason(&details, "MANUAL_BLADE_OFF", why);
  core.AddEvent("MANUAL_BLADE_OFF", std::move(details));
  core.effects().SetDue<ActionsChanged>(true);
  return true;
}

void ManualPart::OnTeleop(double vx, double vz, double now_s) {
  clock_s_ = now_s;
  if (Held() && (vx != 0.0 || vz != 0.0)) moved_s_ = now_s;
}

bool ManualPart::Tick(CoreAccess core, const Reason& gate, double now_s) {
  clock_s_ = now_s;
  if (!Held()) return false;
  if (!alive_s_) alive_s_ = now_s;
  if (!moved_s_) moved_s_ = now_s;
  if (Watch(core, gate)) return true;
  if (now_s - *alive_s_ > kAliveS) {
    return BladeOff(core, Reason("ALIVE_TIMEOUT", "Blade off: no sign of the app for 2 s"));
  }
  if (now_s - *moved_s_ > kIdleS) {
    return BladeOff(core, Reason("IDLE_TIMEOUT", "Blade off: no drive command for 30 s"));
  }
  return false;
}

bool ManualPart::Watch(CoreAccess core, const Reason& gate) {
  if (!Held() || gate.empty()) return false;
  return BladeOff(core, OffReason(gate));
}

}  // namespace mowbite_logic
