// The standby of a mower that only stands: when the platform may rest and when it is awake again.
#include "mowbite_logic/standby_part.h"

namespace mowbite_logic {

void StandbyPart::OnPlatform(bool resting) {
  // It rests without being asked, as after a restart of the logic: awake again before it drives.
  if (resting && !resting_ && !asked_ && !woken_) woken_ = now_;
  resting_ = resting;
}

void StandbyPart::Use() {
  used_ = now_;
  if (!asked_) return;
  asked_ = false;
  woken_ = now_;
}

void StandbyPart::Watch(const StandFacts& facts, double now_s) {
  now_ = now_s;
  const bool changed = last_ && (last_->emergency != facts.emergency || last_->docked != facts.docked);
  last_ = facts;
  if (!used_ || changed || !facts.quiet || watched_ || !on_ || !offered_) Use();
  if (woken_) {
    const double since = now_ - *woken_;
    if (!resting_ && since >= kWakeLeast && (facts.sees || since >= kWakeMost)) woken_.reset();
  } else if (now_ - *used_ >= wait_) {
    asked_ = true;
  }
}

Reason StandbyPart::Problem() const {
  if (!Failed()) return {};
  return Reason("STANDBY", "The mower did not wake from standby: restart it");
}

}  // namespace mowbite_logic
