#ifndef MOWBITE_LOGIC_BLADE_LOAD_H
#define MOWBITE_LOGIC_BLADE_LOAD_H

#include <optional>

namespace mowbite_logic {

// s after the blade went on until its speed counts.
constexpr double kBladeLoadSettle = 5.0;
// Shares of its usual speed (rpm) the blade labours below, and runs freely above again, each for so many s. Chosen, not
// measured on a mower yet.
constexpr double kBladeLabours = 0.85;
constexpr double kBladeFree = 0.93;
constexpr double kBladeLaboursFor = 1.0;
constexpr double kBladeFreeFor = 3.0;
// s the usual speed takes to follow a higher and a lower one: a sinking battery is no dense grass.
constexpr double kBladeUsualUp = 2.0;
constexpr double kBladeUsualDown = 120.0;

// Whether the blade labours in dense grass: its speed fell well below what it usually has. The usual speed is learned
// from the blade itself since it went on, so it holds for every motor and every battery level.
class BladeLoad {
 public:
  // The speed of the blade while it is to run; the sign does not count.
  void OnSpeed(double rpm, double now_s);
  // The blade is off, or tells no speed.
  void Off();
  bool Labours() const { return labours_; }
  // rpm, 0 before it is known.
  double Usual() const { return usual_; }

 private:
  std::optional<double> on_since_;
  double last_ = 0;
  double usual_ = 0;
  // Since when the speed speaks against labours_.
  std::optional<double> changes_since_;
  bool labours_ = false;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_BLADE_LOAD_H
