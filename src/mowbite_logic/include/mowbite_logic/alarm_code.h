#ifndef MOWBITE_LOGIC_ALARM_CODE_H
#define MOWBITE_LOGIC_ALARM_CODE_H

#include <optional>
#include <string>
#include <vector>

#include "mowbite_logic/logic_types.h"

namespace mowbite_logic {

// What a press did to the entry of the code.
enum class CodePress { kNone, kTaken, kRight, kWrong, kLocked };

// The code of alarm.code.set at the buttons of the mower: a short press of power begins an entry, the code follows by
// short presses, each within kStepS of the one before. kTries wrong codes lock it for kLockS, twice as long after each
// kTries more, up to kLockMaxS; the right one starts that anew. The node holds it beside the core: no press and no
// code gets into the journal.
class AlarmCode {
 public:
  static constexpr double kStepS = 10;
  static constexpr double kShownS = 3;
  static constexpr int kTries = 5;
  static constexpr double kLockS = 300;
  static constexpr double kLockMaxS = 3600;
  static constexpr char kFile[] = "alarm_code.json";

  // Names of AlarmCodeButtons() (mowbite_api), 4 to 10 with power at most kAlarmCodePowerMax times, none removes the
  // code. False for anything else, then the code stays.
  bool Set(const std::vector<std::string>& names);
  bool set() const { return !code_.empty(); }
  std::vector<std::string> names() const;

  // A press that is not STOP at now (monotonic s); rests: the mower stands and an entry may begin. kNone: the press is
  // none of the code.
  CodePress Press(Button button, mowbite_logic::Press press, bool rests, double now);
  // Ends an entry without a press for kStepS and what shows for kShownS; true when that changed something.
  bool Tick(double now);
  // entering, right, wrong, locked or nothing, as alarm.get tells it.
  const std::string& shown() const { return shown_; }
  int presses() const { return shown_ == kEntering ? static_cast<int>(typed_.size()) : 0; }
  // s the last lock takes.
  double lock_s() const { return lock_s_; }

 private:
  static constexpr char kEntering[] = "entering";

  CodePress Show(const char* what, CodePress result, double now);

  std::vector<Button> code_;
  std::vector<Button> typed_;
  std::string shown_;
  double until_ = 0;
  int wrong_ = 0;
  double lock_s_ = 0;
  std::optional<double> locked_until_;
};

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_ALARM_CODE_H
