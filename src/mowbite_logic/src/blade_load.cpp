#include "mowbite_logic/blade_load.h"

#include <algorithm>
#include <cmath>

namespace mowbite_logic {

void BladeLoad::OnSpeed(double rpm, double now_s) {
  if (!std::isfinite(rpm)) return Off();
  const double speed = std::abs(rpm);
  if (!on_since_) {
    on_since_ = last_ = now_s;
    return;
  }
  const double dt = now_s - last_;
  last_ = now_s;
  if (dt <= 0 || now_s - *on_since_ < kBladeLoadSettle) return;
  if (usual_ <= 0) usual_ = speed;
  usual_ += (speed - usual_) * std::min(1.0, dt / (speed > usual_ ? kBladeUsualUp : kBladeUsualDown));
  const bool against = labours_ ? speed > kBladeFree * usual_ : speed < kBladeLabours * usual_;
  if (!against) {
    changes_since_.reset();
    return;
  }
  if (!changes_since_) changes_since_ = now_s;
  if (now_s - *changes_since_ < (labours_ ? kBladeFreeFor : kBladeLaboursFor)) return;
  labours_ = !labours_;
  changes_since_.reset();
}

void BladeLoad::Off() {
  *this = BladeLoad();
}

}  // namespace mowbite_logic
