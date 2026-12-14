#ifndef TRON_BUTTONS_BUTTONS_H
#define TRON_BUTTONS_BUTTONS_H

#include <array>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace tron {

// The three buttons on top of the Tron beside STOP: start, home and on.
enum class Key : uint8_t { kStart = 0, kHome = 1, kPower = 2 };
constexpr std::size_t kKeyCount = 3;

// A level counts once it held for this long; at a sample every 20 ms that is two samples alike.
constexpr double kKeyDebounceS = 0.04;
// Samples further apart than this lose the press under way: its length is unknown.
constexpr double kKeyMaxGapS = 0.25;

// The hold time has to lie within these: below, a short press could not be told from a held one.
constexpr double kKeyHoldMinS = 0.5;
constexpr double kKeyHoldMaxS = 10.0;
// A button down this long is stuck: while it is, no press of another counts.
constexpr double kKeyStuckS = 30.0;

// Finite and within kKeyHoldMinS and kKeyHoldMaxS.
bool HoldTimeValid(double hold_s);

enum class KeyPress : uint8_t { kNone = 0, kShort, kHeld };

struct KeyEvent {
  Key key;
  KeyPress press;
};

// Level of one GPIO line in the text of /sys/kernel/debug/gpio: true for lo (the buttons pull their line low), none
// when the line is missing or its level is unreadable.
std::optional<bool> GpioLow(const std::string& debugfs, int gpio);

// The buttons without ROS, time passed in (monotonic seconds). A press counts only after the button was seen up, so a
// button held or stuck at the start, or after a lost sample, gives nothing until it was let go. kHeld comes once the
// press lasted hold_s, while it is still down (not while its release is debounced); kShort when it is let go before. A
// press during which another button was down gives nothing, nor does one with a gap in the samples or an unreadable
// line. Without a valid hold time (HoldTimeValid) there are no events at all.
class Keys {
 public:
  explicit Keys(double hold_s);

  // One sample of all three lines (none: unreadable). Returns the events of this sample.
  std::vector<KeyEvent> Sample(const std::array<std::optional<bool>, kKeyCount>& low, double now);
  // True once per press when a press of the key began (debounced), also one that will give nothing.
  bool Began(Key key);
  // How many samples came later than kKeyMaxGapS after the one before.
  uint64_t gaps() const {
    return gaps_;
  }
  // How long the key has been down (debounced); none while it is up.
  std::optional<double> DownFor(Key key, double now) const;

 private:
  struct State {
    // raw is known since raw_since_s; false after a lost sample.
    bool valid = false;
    bool raw = false;
    double raw_since_s = 0;
    bool down = false;
    bool armed = false;
    bool spoiled = false;
    bool held = false;
    bool began = false;
    double press_start_s = 0;
  };

  void Lose(State& s);

  double hold_s_;
  bool hold_valid_;
  uint64_t gaps_ = 0;
  std::optional<double> last_s_;
  std::array<State, kKeyCount> keys_{};
};

// Runs `work` on a thread of its own, one run at a time (the sync before the power goes, which can take seconds).
// Every Ask is followed by a whole run that begins after it: one asked for during a run is caught up when that run
// ends. The destructor waits for the runs still owed.
class Worker {
 public:
  explicit Worker(std::function<void()> work);
  ~Worker();
  Worker(const Worker&) = delete;
  Worker& operator=(const Worker&) = delete;

  void Ask();

 private:
  void Loop();

  const std::function<void()> work_;
  std::mutex mutex_;
  std::condition_variable changed_;
  bool asked_ = false;
  bool stop_ = false;
  std::thread thread_;
};

}  // namespace tron

#endif  // TRON_BUTTONS_BUTTONS_H
