#ifndef MOWBITE_LOGIC_MANUAL_PART_H
#define MOWBITE_LOGIC_MANUAL_PART_H

#include <optional>
#include <string>

#include "mowbite_logic/core_access.h"

namespace mowbite_logic {

// MANUAL_MOWING (manual_mowing.*, where the platform offers it): the user drives by teleop and switches the blade on
// with blade_on. The blade turns only on the token of that answer, while alive with it comes within kAliveS, teleop
// other than zero within kIdleS, and every gate of BladeGate holds; else the token ends for good with the event
// MANUAL_BLADE_OFF and its reason, and only a new blade_on starts the blade again. Nothing is kept over a restart.
class ManualPart {
 public:
  // s without alive (H5) and without a drive command other than zero (H4) until the blade goes off.
  static constexpr double kAliveS = 2.0;
  static constexpr double kIdleS = 30.0;

  // Why the blade may not turn now, empty when it may: EMERGENCY, else BLADE_NOT_ALLOWED with cause.
  static Reason BladeGate(CoreFacts core, bool safety_measured, bool blade_allowed);
  // The blade motor was too hot (HomeWatch), here or in mowing before.
  void MotorHot() {
    motor_cools_ = true;
  }
  // The temperature (°C) of the blade motor from which on the blade does not start: motor_hot_temperature, once it
  // was too hot motor_cold_temperature until the motor was colder.
  double MotorLimit(CoreFacts core);
  // manual_mowing.blade_on: the token with lease_s and idle_s in result, else why not (NOT_MANUAL, BLADE_HELD, the
  // gate).
  Reason BladeOn(CoreAccess core, const Reason& gate, json* result);
  // manual_mowing.alive: NOT_MANUAL, or BLADE_TOKEN_EXPIRED for a token that is not the one turning the blade.
  Reason Alive(CoreFacts core, const json& params);
  // The blade goes off with this reason (MANUAL_BLADE_OFF); whether a token was held.
  bool BladeOff(CoreAccess core, const Reason& why);
  // Every remote control command while MANUAL_MOWING; one other than zero counts for kIdleS.
  void OnTeleop(double vx, double vz, double now_s);
  // The deadlines and the gate; true when the blade went off now.
  bool Tick(CoreAccess core, const Reason& gate, double now_s);
  // The gate after a change of the hardware or the emergency; true when the blade went off now.
  bool Watch(CoreAccess core, const Reason& gate);
  bool Held() const {
    return !token_.empty();
  }

 private:
  std::string token_;
  // Monotonic s of the last alive and teleop other than zero; none until the next tick after blade_on.
  std::optional<double> alive_s_;
  std::optional<double> moved_s_;
  // The last time a tick or teleop told: alive takes it, which errs to the strict side by a tick at most.
  std::optional<double> clock_s_;
  bool motor_cools_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_MANUAL_PART_H
