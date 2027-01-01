#include "mowbite_logic/alarm_code.h"

#include <algorithm>

#include "mowbite_api/catalog.h"

namespace mowbite_logic {

namespace {

// The buttons in the order of AlarmCodeButtons().
constexpr Button kButtons[] = {Button::kHome, Button::kStart, Button::kPower};

}  // namespace

bool AlarmCode::Set(const std::vector<std::string>& names) {
  const auto& known = mowbite_api::AlarmCodeButtons();
  const auto size = static_cast<int>(names.size());
  if (size != 0 && (size < mowbite_api::kAlarmCodeMin || size > mowbite_api::kAlarmCodeMax)) return false;
  std::vector<Button> code;
  for (const auto& name : names) {
    const auto at = std::find(known.begin(), known.end(), name);
    if (at == known.end()) return false;
    code.push_back(kButtons[at - known.begin()]);
  }
  if (std::count(code.begin(), code.end(), Button::kPower) > mowbite_api::kAlarmCodePowerMax) return false;
  *this = AlarmCode();
  code_ = std::move(code);
  return true;
}

std::vector<std::string> AlarmCode::names() const {
  std::vector<std::string> out;
  for (const Button button : code_) {
    const auto at = std::find(std::begin(kButtons), std::end(kButtons), button) - std::begin(kButtons);
    out.push_back(mowbite_api::AlarmCodeButtons()[at]);
  }
  return out;
}

CodePress AlarmCode::Press(Button button, mowbite_logic::Press press, bool rests, double now) {
  if (code_.empty() || button == Button::kStop) return CodePress::kNone;
  Tick(now);
  const bool is_short = press == mowbite_logic::Press::kShort;
  if (shown_ != kEntering) {
    if (!rests || !is_short || button != Button::kPower) return CodePress::kNone;
    if (locked_until_ && now < *locked_until_) return Show("locked", CodePress::kTaken, now);
    typed_.clear();
    shown_ = kEntering;
    until_ = now + kStepS;
    return CodePress::kTaken;
  }
  if (!rests || !is_short) {
    shown_.clear();
    // Power held, and any press once the mower works, does what it always does.
    return !rests || button == Button::kPower ? CodePress::kNone : CodePress::kTaken;
  }
  typed_.push_back(button);
  until_ = now + kStepS;
  if (typed_.size() < code_.size()) return CodePress::kTaken;
  if (typed_ == code_) {
    wrong_ = 0;
    lock_s_ = 0;
    return Show("right", CodePress::kRight, now);
  }
  if (++wrong_ < kTries) return Show("wrong", CodePress::kWrong, now);
  wrong_ = 0;
  lock_s_ = lock_s_ > 0 ? std::min(2 * lock_s_, kLockMaxS) : kLockS;
  locked_until_ = now + lock_s_;
  return Show("locked", CodePress::kLocked, now);
}

CodePress AlarmCode::Show(const char* what, CodePress result, double now) {
  shown_ = what;
  until_ = now + kShownS;
  return result;
}

bool AlarmCode::Tick(double now) {
  if (shown_.empty() || now < until_) return false;
  shown_.clear();
  return true;
}

}  // namespace mowbite_logic
